"""
Unreal Engine Remote Control over WebSocket (default port 30020), for asyncio.

Why this exists next to the HTTP client (``ramms_tools.unreal_remote.UnrealRemote``):
UE services its Remote Control servers once per engine frame, on the game
thread. Its WebSocket server writes at most ONE queued message per client per
frame, and that queue has no limit. At 24 FPS (the RAMMP Jetson) a client gets
24 messages a second from UE, all told -- and every request through the WS
``"http"`` tunnel costs one of them as its reply. A client that asks for
replies faster than that falls behind without ever seeing an error: replies,
and every event queued behind them, arrive later and later. So this module
spends UE's replies only where an answer is needed:

- ``object_call`` sends a WS ``"object.call"``, which UE runs and does not
  answer. Use it for inputs pushed into UE at a rate (detections, joint
  targets, panels). The cost: a failed call is only visible in UE's log
  (``WebSocket Function call failed``). It is checked against the project's
  Remote Control allow-list (``CustomAllowedRemoteFunctionCalls`` in
  ``Config/DefaultRemoteControl.ini``) exactly as ``/remote/object/call`` is.
- ``request`` tunnels one HTTP request and waits for its reply, matched by a
  ``RequestId`` that UE echoes. ``batch`` puts several requests in ONE
  ``/remote/batch`` request, so they cost one reply. (UE's own WS ``"batch"``
  message replies to each request in it, so it saves nothing.)
- ``register_preset`` subscribes to a preset's notifications: UE then pushes
  ``PresetFieldsChanged`` whenever an exposed property changes, at most every
  ``WebControl.FramesBetweenPropertyNotifications`` frames. In a packaged game
  UE notices the change by watching the property every
  ``RemoteControl.FramesBetweenPropertyWatch`` frames; in the editor and
  ``-game`` the owner must report it (``PostEditChangeProperty`` /
  ``FCoreUObjectDelegates::OnObjectPropertyChanged``). A notification carries
  the property's new value, so nothing has to be polled.
- ``PresetIndex`` reads what every preset exposes -- functions and properties
  by their C++ name, with the label a preset call routes by and the objects
  they are bound to (what ``object_call`` needs) -- in one batch.
- ``SequencedEventFeed`` / ``PropertyEventStream`` take events from a property
  that holds an engine-side buffer of recent events with sequence numbers
  (RammsUI's ``RammsBridgeReceiver.UIEventsJson``:
  ``{"latest_seq": N, "events": [{..., "seq": n}, ...]}``). Each event is
  delivered once, in order, even when several changes coalesce into one
  notification, and events from before the connection are not replayed.
- ``LatestWins`` sends, per key, one call at a time and only the newest of
  those made meanwhile. Calls that UE answers (``preset_call``, before an
  ``object_call`` target is known) stay inside its budget that way at any
  caller rate: unpaced, 40 + 10 tunnelled calls a second against RammpUI at
  24 FPS queued replies until discovery timed out, and nothing resolved on
  that connection again.
- ``RemoteControlThread`` runs all of this on a background thread for
  synchronous code.

Owner paths are read from the presets, so they name the EDITOR's level: in
play-in-editor, an ``object_call`` to one reaches the editor's copy of the
object, which does not tick, and a notification watches that copy too. A
preset call (``preset_call``) is resolved into the play world by UE. Against
a packaged game or ``-game`` there is only one world and the two agree.

Usage (asyncio):

    from ramms_tools.unreal_remote.websocket import RemoteControlWebSocket, PresetIndex, PropertyEventStream

    rc = RemoteControlWebSocket("127.0.0.1")
    rc.start()                                   # connects, and reconnects, in the background
    await rc.wait_connected()
    index = await rc.index()                     # this connection's presets, read once and shared
    update = index.function("UpdateDetectedObjects")
    await rc.object_call_all(update.owners, update.function, {"DetectedObjectsJSON": "..."})
    stream = PropertyEventStream(rc, "UIEventsJson", on_event=print)
    stream.start()                               # UI events, pushed by UE

Usage (synchronous):

    from ramms_tools.unreal_remote.websocket import RemoteControlThread

    with RemoteControlThread("127.0.0.1") as rc:
        index = rc.load_index()
        update = index.function("UpdatePanel")
        rc.object_call_all(update.owners, update.function, {"PanelJSON": "{}"})
        rc.watch_events("UIEventsJson", on_event=print)   # called on the background thread

Needs the ``websockets`` package, 12.0 or later (``pip install 'ramms-tools[ws]'``).
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import inspect
import itertools
import json
import logging
import threading
from dataclasses import dataclass, field as dataclass_field
from typing import Any, Awaitable, Callable, Iterable, Optional, Sequence, Union

try:
    import websockets
except ImportError as exc:  # pragma: no cover - exercised only without the extra
    raise ImportError(
        "ramms_tools.unreal_remote.websocket needs the 'websockets' package: pip install 'ramms-tools[ws]'"
    ) from exc

from ramms_tools.unreal_remote import UnrealRemoteError

logger = logging.getLogger(__name__)

DEFAULT_WS_PORT = 30020

Callback = Callable[..., Union[None, Awaitable[None]]]


class RemoteControlWebSocketError(UnrealRemoteError):
    """A request through the WebSocket failed: UE refused it, or answered in a shape this module does not read."""


@dataclass(frozen=True)
class RemoteResponse:
    """UE's reply to one tunnelled HTTP request.

    ``received``: the reply's position among the messages received on its connection
    (``RemoteControlWebSocket.received``). UE sends a client's messages in the order it queues them, so a
    notification received before the reply was queued before UE handled the request, and one received
    after it, after.
    """

    code: int
    body: Any
    received: int = dataclass_field(default=0, compare=False)

    @property
    def ok(self) -> bool:
        # Remote Control reports some failures in-band, with code 200 and an errorMessage.
        return self.code == 200 and not (isinstance(self.body, dict) and "errorMessage" in self.body)

    @property
    def error(self) -> Optional[str]:
        if self.ok:
            return None
        if isinstance(self.body, dict) and self.body.get("errorMessage"):
            return str(self.body["errorMessage"]).strip()
        return f"HTTP {self.code}" if self.code else "no reply"

    def raise_for_error(self, what: str = "request") -> "RemoteResponse":
        if not self.ok:
            raise RemoteControlWebSocketError(f"{what}: {self.error}")
        return self


def _call_now(callback: Callback, *args: Any) -> None:
    """Run a callback now; a coroutine it returns runs as a task. Logged, not raised."""
    try:
        result = callback(*args)
    except Exception:
        logger.exception("Remote Control WebSocket callback %r failed", callback)
        return
    if inspect.isawaitable(result):
        asyncio.get_running_loop().create_task(_invoke(lambda: result))


async def _invoke(callback: Callback, *args: Any) -> None:
    """Run a sync or async callback, logging (not raising) what it raises."""
    try:
        result = callback(*args)
        if inspect.isawaitable(result):
            await result
    except Exception:  # a callback's bug must not take the receive loop down
        logger.exception("Remote Control WebSocket callback %r failed", callback)


class RemoteControlWebSocket:
    """
    One WebSocket connection to UE's Remote Control server, reconnecting until closed.

    Args:
        host: Hostname or IP of the UE instance.
        port: WebSocket port (``WebControl.WebSocketServerPort``, default 30020).
        timeout: Default time to wait for a reply, and for the connection to open, in seconds.
        reconnect_delay: First wait before reconnecting; doubles up to max_reconnect_delay while UE is away.
        max_reconnect_delay: Longest wait between reconnection attempts.

    Every message from UE that is not a reply to one of this client's requests
    goes to the listeners (``add_listener``); ``on_fields_changed`` is the
    shortcut for property notifications. Presets registered with
    ``register_preset`` are registered again on every new connection.
    """

    INCOMPLETE_INDEX_RETRY_S = 2.0  # see index()

    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_WS_PORT, *, timeout: float = 5.0,
                 reconnect_delay: float = 1.0, max_reconnect_delay: float = 10.0):
        self.url = f"ws://{host}:{port}"
        self.timeout = timeout
        self.reconnect_delay = reconnect_delay
        self.max_reconnect_delay = max_reconnect_delay
        # Bumped on every new connection: lets a caller tell "still the connection I set up" from a new one.
        self.generation = 0
        # Messages received on the current connection. Inside a listener: the position of the message being
        # handled (listeners run as each message arrives, in order).
        self.received = 0
        self._ws: Any = None
        self._task: Optional[asyncio.Task] = None
        self._closing = False
        self._connected: Optional[asyncio.Event] = None
        self._request_ids = itertools.count(1)
        self._pending: dict[int, asyncio.Future] = {}
        self._presets: dict[str, bool] = {}  # name -> IgnoreRemoteChanges
        self._registered: dict[str, bool] = {}  # registered on the current connection -> IgnoreRemoteChanges
        self._index: Optional[tuple[int, asyncio.Future]] = None  # (generation, load) -- see index()
        self._listeners: list[Callback] = []
        self._on_connect: list[Callback] = []
        self._on_disconnect: list[Callback] = []

    # ── connection ───────────────────────────────────────────────

    @property
    def connected(self) -> bool:
        return self._ws is not None

    def start(self) -> asyncio.Task:
        """Connect in the background (on the running loop), reconnecting until ``close()``."""
        if self._task is None or self._task.done():
            self._closing = False
            self._task = asyncio.get_running_loop().create_task(self.run(), name="ramms-rc-websocket")
        return self._task

    async def wait_connected(self, timeout: Optional[float] = None) -> None:
        """Wait until a connection is open; raises TimeoutError after ``timeout`` seconds (None: wait forever)."""
        if self.connected:
            return
        try:
            await asyncio.wait_for(self._connected_event().wait(), timeout)
        except asyncio.TimeoutError as exc:
            raise TimeoutError(f"no WebSocket connection to {self.url} within {timeout} s") from exc

    async def close(self) -> None:
        """Stop reconnecting and close the connection. Requests still waiting fail with ConnectionError."""
        self._closing = True
        ws = self._ws
        if ws is not None:
            try:
                await ws.close()
            except Exception:
                pass
        task = self._task
        if task is not None and task is not asyncio.current_task():
            try:  # let the loop see the close and run its disconnect callbacks; cancelled if it takes longer
                await asyncio.wait_for(task, 2.0)
            except (asyncio.TimeoutError, asyncio.CancelledError, Exception):
                pass
        self._fail_pending("closed")

    async def run(self) -> None:
        """The connection loop ``start()`` runs: connect, serve messages, wait, reconnect."""
        delay = self.reconnect_delay
        logged_down = False
        while not self._closing:
            try:
                # max_size=None: a preset description or a batch reply can exceed the library's 1 MiB default.
                ws = await asyncio.wait_for(websockets.connect(self.url, max_size=None), self.timeout)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                if not logged_down:
                    logger.warning("Remote Control WebSocket %s unreachable (%s); retrying", self.url, exc)
                    logged_down = True
                await asyncio.sleep(delay)
                delay = min(delay * 2, self.max_reconnect_delay)
                continue
            if self._closing:
                # close() ran while the handshake was under way, so it saw no socket to close.
                await self._close_quietly(ws)
                break
            delay, logged_down = self.reconnect_delay, False
            self._ws = ws
            self.generation += 1
            self.received = 0
            self._registered = {}
            logger.info("Remote Control WebSocket connected to %s", self.url)
            try:
                for name in list(self._presets):
                    await self.register_preset(name, self._presets[name])
                self._connected_event().set()
                for callback in list(self._on_connect):
                    # Not awaited inline: a callback that makes requests needs this loop to read their replies.
                    asyncio.get_running_loop().create_task(_invoke(callback, self))
                async for message in ws:
                    self._dispatch(message)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                if not self._closing:
                    logger.warning("Remote Control WebSocket %s dropped: %s", self.url, exc)
            finally:
                self._ws = None
                self._connected_event().clear()
                self._fail_pending("WebSocket disconnected")
                # Closed, not just forgotten -- also when this task is cancelled (close() timing out, or the
                # task start() returned being cancelled).
                await self._close_quietly(ws)
                # Here too, so that a cancelled task still tells its listeners (a stream's readiness).
                for callback in list(self._on_disconnect):
                    _call_now(callback, self)
            if not self._closing:
                await asyncio.sleep(delay)

    @staticmethod
    async def _close_quietly(ws: Any) -> None:
        try:
            await asyncio.wait_for(ws.close(), 1.0)
        except (Exception, asyncio.CancelledError):
            pass

    def _connected_event(self) -> asyncio.Event:
        if self._connected is None:
            self._connected = asyncio.Event()
        return self._connected

    def _fail_pending(self, reason: str) -> None:
        pending, self._pending = self._pending, {}
        for future in pending.values():
            if not future.done():
                future.set_exception(ConnectionError(reason))

    def _dispatch(self, raw: Union[str, bytes]) -> None:
        try:
            # strict=False: Remote Control puts raw newlines in some errorMessages.
            message = json.loads(raw, strict=False)
        except (TypeError, ValueError):
            logger.debug("Remote Control WebSocket: unreadable message %r", raw[:200])
            return
        if not isinstance(message, dict):
            return
        self.received += 1
        if "ResponseCode" in message:
            # A reply: matched to its request by the RequestId UE echoes. A reply nobody waits for (its request
            # timed out) is dropped rather than kept.
            future = self._pending.pop(message.get("RequestId"), None)
            if future is not None and not future.done():
                future.set_result(RemoteResponse(int(message.get("ResponseCode") or 0), message.get("ResponseBody"),
                                                 self.received))
            return
        for listener in list(self._listeners):
            _call_now(listener, message)

    # ── callbacks ────────────────────────────────────────────────

    def add_listener(self, callback: Callable[[dict], Any]) -> Callable[[], None]:
        """Call ``callback(message)`` for every message from UE that is not a reply. Returns a remover.

        Listeners run as each message arrives, in order, on the connection's loop, so ``self.received`` is
        that message's position; keep them short. One that returns a coroutine has it run as a task.
        """
        self._listeners.append(callback)
        return lambda: self._listeners.remove(callback) if callback in self._listeners else None

    def on_fields_changed(self, callback: Callable[[str, dict], Any]) -> Callable[[], None]:
        """Call ``callback(preset_name, field)`` for each entry of every ``PresetFieldsChanged`` notification.

        ``field`` is UE's entry as is: ``PropertyLabel``, ``ObjectPath``, ``Id``, ``PropertyValue``. One
        notification can carry several fields, and several changes of one field within a notification
        interval arrive as one, with the last value.
        """
        def listener(message: dict) -> None:
            if message.get("Type") != "PresetFieldsChanged":
                return
            for field in message.get("ChangedFields") or []:
                if isinstance(field, dict):
                    _call_now(callback, message.get("PresetName") or "", field)
        return self.add_listener(listener)

    def on_connect(self, callback: Callable[["RemoteControlWebSocket"], Any]) -> Callable[[], None]:
        """Call ``callback(self)`` on every new connection (after its presets are registered again).
        Returns a remover."""
        self._on_connect.append(callback)
        return lambda: self._on_connect.remove(callback) if callback in self._on_connect else None

    def on_disconnect(self, callback: Callable[["RemoteControlWebSocket"], Any]) -> Callable[[], None]:
        """Call ``callback(self)`` each time a connection ends, however it ends (the task cancelled
        included); a coroutine it returns runs as a task. Returns a remover."""
        self._on_disconnect.append(callback)
        return lambda: self._on_disconnect.remove(callback) if callback in self._on_disconnect else None

    # ── sending ──────────────────────────────────────────────────

    async def send(self, message_name: str, parameters: dict) -> bool:
        """Send one WS message as is. False (nothing sent) when not connected."""
        ws = self._ws
        if ws is None:
            return False
        await ws.send(json.dumps({"MessageName": message_name, "Parameters": parameters}))
        return True

    async def object_call(self, object_path: str, function: str, parameters: Optional[dict] = None,
                          transaction: bool = False) -> bool:
        """Call UFUNCTION ``function`` (its C++ name) on one object. UE sends no reply, success or failure.

        Returns whether the message was sent (False when not connected).
        """
        return await self.send("object.call", {
            "ObjectPath": object_path,
            "FunctionName": function,
            "Parameters": parameters or {},
            "GenerateTransaction": bool(transaction),
        })

    async def object_call_all(self, object_paths: Iterable[str], function: str, parameters: Optional[dict] = None,
                              transaction: bool = False) -> int:
        """``object_call`` on each object (a preset entry can be bound to several). Returns how many were sent."""
        sent = 0
        for path in object_paths:
            sent += bool(await self.object_call(path, function, parameters, transaction))
        return sent

    async def preset_call(self, preset: str, label: str, parameters: Optional[dict] = None, transaction: bool = False,
                          timeout: Optional[float] = None) -> RemoteResponse:
        """Call a function through the preset that exposes it, by its label, tunnelled: UE replies.

        Needs no owner path, is resolved into the play world in play-in-editor, and reports a failure --
        but each one costs one of UE's messages. For calls made at a rate, use ``object_call`` once the
        owners are known, and send any of these through a LatestWins until then.
        """
        return await self.request("PUT", f"/remote/preset/{preset}/function/{label}",
                                  {"Parameters": parameters or {}, "GenerateTransaction": bool(transaction)}, timeout)

    async def request(self, verb: str, url: str, body: Any = None, timeout: Optional[float] = None) -> RemoteResponse:
        """One HTTP request through the WS ``"http"`` tunnel, and UE's reply to it.

        ``url`` reaches UE's router as written -- it is not URL-decoded on this path, so a label keeps its
        spaces (``/remote/preset/RCPS/property/UIEvents Json``), unlike over HTTP. Raises ConnectionError when
        not connected (or the connection drops first) and TimeoutError when no reply comes within ``timeout``. A refusal by UE is a RemoteResponse that is not ``ok``, not an exception.
        """
        ws = self._ws
        if ws is None:
            raise ConnectionError(f"not connected to {self.url}")
        request_id = next(self._request_ids)
        parameters: dict[str, Any] = {"RequestId": request_id, "Url": url, "Verb": verb}
        if body is not None:
            parameters["Body"] = body
        future = asyncio.get_running_loop().create_future()
        self._pending[request_id] = future
        try:
            await ws.send(json.dumps({"MessageName": "http", "Parameters": parameters}))
            return await asyncio.wait_for(future, timeout or self.timeout)
        except asyncio.TimeoutError as exc:
            raise TimeoutError(f"no reply from UE to {verb} {url}") from exc
        finally:
            self._pending.pop(request_id, None)

    async def batch(self, requests: Sequence[tuple[str, str, Any]], timeout: Optional[float] = None
                    ) -> list[RemoteResponse]:
        """Several ``(verb, url, body)`` requests in ONE tunnelled ``/remote/batch``: one reply from UE for all.

        UE runs them in order, in one frame. Returns one RemoteResponse per request, in order; a request UE
        gave no answer for comes back with code 0. Raises RemoteControlWebSocketError if the batch itself
        is refused.
        """
        if not requests:
            return []
        wrapped = []
        for index, (verb, url, body) in enumerate(requests):
            entry: dict[str, Any] = {"RequestId": index, "URL": url, "Verb": verb}
            if body is not None:
                entry["Body"] = body
            wrapped.append(entry)
        reply = (await self.request("PUT", "/remote/batch", {"Requests": wrapped}, timeout)).raise_for_error("batch")
        by_id = {}
        for sub in (reply.body or {}).get("Responses", []) if isinstance(reply.body, dict) else []:
            if isinstance(sub, dict):
                by_id[sub.get("RequestId")] = RemoteResponse(int(sub.get("ResponseCode") or 0), sub.get("ResponseBody"))
        return [by_id.get(index, RemoteResponse(0, None)) for index in range(len(requests))]

    async def register_preset(self, name: str, ignore_remote_changes: bool = False) -> bool:
        """Subscribe to ``name``'s notifications, on this connection and every later one. No reply.

        ``ignore_remote_changes``: leave out changes made by Remote Control clients (this one included).
        UE keeps one setting per client and preset, so when callers ask for different ones the preset is
        registered for every change (False) -- leaving them out only filters, and a caller that asked for
        that gets more, not less. A change of the setting is sent to UE at once (unregister, register).
        Returns whether it was sent now (False: not connected; it is sent on connecting).
        """
        ignore = self._presets.get(name, True) and ignore_remote_changes
        self._presets[name] = ignore
        current = self._registered.get(name)
        if current == ignore:
            return True
        if current is not None:
            await self.send("preset.unregister", {"PresetName": name})
            self._registered.pop(name, None)
        sent = await self.send("preset.register", {"PresetName": name, "IgnoreRemoteChanges": ignore})
        if sent:
            self._registered[name] = ignore
        return sent

    async def unregister_preset(self, name: str) -> bool:
        self._presets.pop(name, None)
        self._registered.pop(name, None)
        return await self.send("preset.unregister", {"PresetName": name})

    # ── common reads ─────────────────────────────────────────────

    async def index(self, refresh: bool = False, timeout: Optional[float] = None) -> "PresetIndex":
        """What every preset exposes, for this connection: read once (two replies) and shared.

        Callers asking at the same time join one read, later ones get the same index, and a new connection
        reads it again -- so owner paths never outlive the UE session they came from. ``refresh=True``
        reads it again now (joining a read already under way), e.g. while an entry is not bound yet. A
        failed read is not kept: the next call tries again. An incomplete one (a preset UE listed but did
        not describe, ``index.missing``) is returned, and read again by a call ``INCOMPLETE_INDEX_RETRY_S``
        or more after it -- so a preset that recovers is found, and one that never does costs a read every
        few seconds at most, not one per call.
        """
        generation = self.generation
        current = self._index
        if current is not None and current[0] == generation:
            load = current[1]
            if not load.done():
                return await asyncio.shield(load)
            if not refresh and not load.cancelled() and load.exception() is None:
                index = load.result()
                fresh = asyncio.get_running_loop().time() - index.loaded_at < self.INCOMPLETE_INDEX_RETRY_S
                if not index.missing or fresh:
                    return index
        load = asyncio.get_running_loop().create_task(PresetIndex.load(self, timeout=timeout))
        self._index = (generation, load)
        return await asyncio.shield(load)

    async def get_presets(self, timeout: Optional[float] = None) -> list[str]:
        """Names of the presets UE has loaded."""
        reply = (await self.request("GET", "/remote/presets", timeout=timeout)).raise_for_error("list presets")
        rows = reply.body.get("Presets", []) if isinstance(reply.body, dict) else []
        return [row.get("Name") for row in rows if isinstance(row, dict) and row.get("Name")]

    async def describe_presets(self, names: Sequence[str], timeout: Optional[float] = None) -> dict[str, dict]:
        """Every preset in ``names`` described, in one batch: name -> description (those UE could describe)."""
        replies = await self.batch([("GET", "/remote/preset/" + name, None) for name in names], timeout)
        described = {}
        for name, reply in zip(names, replies):
            if reply.ok and isinstance(reply.body, dict):
                described[name] = reply.body
            else:
                logger.warning("preset %s could not be described: %s", name, reply.error)
        return described

    async def get_preset_property(self, preset: str, label: str, timeout: Optional[float] = None) -> list[Any]:
        """The value of an exposed property, once per object it is bound to (``PropertyValues``)."""
        url = f"/remote/preset/{preset}/property/{label}"
        reply = (await self.request("GET", url, timeout=timeout)).raise_for_error(f"read {preset}.{label}")
        values = reply.body.get("PropertyValues", []) if isinstance(reply.body, dict) else []
        return [entry.get("PropertyValue") for entry in values if isinstance(entry, dict)]

    def __repr__(self) -> str:
        return f"RemoteControlWebSocket('{self.url}', connected={self.connected})"


# ── what presets expose ──────────────────────────────────────────


@dataclass(frozen=True)
class ExposedFunction:
    """A function a preset exposes. ``function`` is the UFUNCTION's C++ name (what ``object_call`` takes),
    ``label`` the name a preset call routes by (``/remote/preset/<preset>/function/<label>``), which the
    Remote Control UI can rename. ``owners`` is None when UE did not say, [] when bound to nothing."""

    preset: str
    label: str
    function: str
    owners: Optional[tuple[str, ...]]
    arguments: tuple[str, ...] = ()

    @property
    def bound(self) -> bool:
        return bool(self.owners)


@dataclass(frozen=True)
class ExposedProperty:
    """A property a preset exposes, by its C++ name (``property``) and label (what notifications name)."""

    preset: str
    label: str
    property: str
    owners: Optional[tuple[str, ...]]

    @property
    def bound(self) -> bool:
        return bool(self.owners)


def _owners(entry: dict) -> Optional[tuple[str, ...]]:
    # A missing OwnerObjects key is "unknown", not "bound to nothing" -- only an empty list means orphaned.
    if "OwnerObjects" not in entry:
        return None
    return tuple(o.get("Path", "") for o in (entry.get("OwnerObjects") or []) if isinstance(o, dict) and o.get("Path"))


class PresetIndex:
    """What every preset exposes, by C++ name.

    Look-ups are by the C++ name because it is the stable one: the label can be renamed from the Remote
    Control UI, and a preset re-exposing an entry after a level change keeps the stale one ("Name (1)").
    Where a name is exposed more than once, ``function()`` / ``property()`` prefer an entry that is bound
    to an object, then the first found (presets in the order given). ``functions`` / ``properties`` keep
    every entry.

    An index is what UE said when it was read. Its owner paths in particular are good for that UE session
    only: a restarted or reloaded UE can bind the same entries to objects at other paths, and an
    ``object_call`` to a stale path fails without a word. ``rc.index()`` gives the current connection's,
    shared; ``PresetIndex.load`` reads one now, for the caller alone. ``generation`` says which connection
    it was read on.
    """

    def __init__(self, functions: dict[str, list[ExposedFunction]], properties: dict[str, list[ExposedProperty]],
                 generation: Optional[int] = None):
        self.functions = functions
        self.properties = properties
        self.generation = generation
        self.missing: tuple[str, ...] = ()  # presets UE listed but did not describe when this was read
        self.loaded_at = 0.0

    def current(self, rc: "RemoteControlWebSocket") -> bool:
        """Read on rc's current connection."""
        return rc.connected and self.generation == rc.generation

    @classmethod
    def from_descriptions(cls, descriptions: dict[str, dict]) -> "PresetIndex":
        """Build from ``GET /remote/preset/<name>`` bodies, keyed by preset name."""
        functions: dict[str, list[ExposedFunction]] = {}
        properties: dict[str, list[ExposedProperty]] = {}
        for preset_name, body in descriptions.items():
            preset = body.get("Preset", body) if isinstance(body, dict) else {}
            for group in preset.get("Groups", []) or []:
                for entry in group.get("ExposedFunctions", []) or []:
                    underlying = entry.get("UnderlyingFunction") or {}
                    name = underlying.get("Name")
                    if not name:
                        continue
                    functions.setdefault(name, []).append(ExposedFunction(
                        preset=preset_name,
                        label=entry.get("DisplayName") or name,
                        function=name,
                        owners=_owners(entry),
                        arguments=tuple(a.get("Name") for a in underlying.get("Arguments", []) or [] if a.get("Name")),
                    ))
                for entry in group.get("ExposedProperties", []) or []:
                    underlying = entry.get("UnderlyingProperty") or {}
                    name = underlying.get("Name")
                    if not name:
                        continue
                    properties.setdefault(name, []).append(ExposedProperty(
                        preset=preset_name,
                        label=entry.get("DisplayName") or name,
                        property=name,
                        owners=_owners(entry),
                    ))
        return cls(functions, properties)

    @classmethod
    async def load(cls, rc: RemoteControlWebSocket, presets: Optional[Sequence[str]] = None,
                   timeout: Optional[float] = None) -> "PresetIndex":
        """Describe ``presets`` (default: every preset UE has) in one batch: two replies from UE in all."""
        generation = rc.generation
        names = list(presets) if presets is not None else await rc.get_presets(timeout)
        described = await rc.describe_presets(names, timeout) if names else {}
        index = cls.from_descriptions(described)
        index.generation = generation
        index.missing = tuple(name for name in names if name not in described)
        index.loaded_at = asyncio.get_running_loop().time()
        return index

    @staticmethod
    def _choose(entries: list) -> Any:
        return next((e for e in entries if e.bound), entries[0]) if entries else None

    def function(self, name: str) -> Optional[ExposedFunction]:
        return self._choose(self.functions.get(name, []))

    def property(self, name: str) -> Optional[ExposedProperty]:
        return self._choose(self.properties.get(name, []))

    def unbound(self) -> list[str]:
        """C++ names of functions whose every entry is bound to nothing (calls to them reach no object)."""
        return sorted(name for name, entries in self.functions.items()
                      if all(e.owners is not None and not e.owners for e in entries))

    def __repr__(self) -> str:
        return f"PresetIndex({len(self.functions)} functions, {len(self.properties)} properties)"


# ── events from a property ───────────────────────────────────────


class SequencedEventFeed:
    """
    Turns successive values of an event-buffer property into each event once, in sequence order.

    The property holds the engine's most recent events, each with a sequence number, plus the latest
    number: ``{"latest_seq": N, "events": [{..., "seq": n}, ...]}`` (key names configurable; the value may
    be that object or its JSON text). Because every value holds several events, events whose changes
    coalesced into one notification are all delivered.

    No I/O: ``baseline()`` sets where delivery starts (the engine's latest number when listening began, so
    events from before are not replayed); ``feed()`` takes each new value. Values fed before the baseline
    are held, and looked at again when it is set. ``reset()`` starts over, for a new connection.

    A latest number lower than the cursor means the engine's sequence restarted (its level reloaded):
    everything it now holds counts as new. That is only so for values taken after the baseline: a held
    value is from before it, so one with a lower number is older than the baseline and is skipped, not a
    restart. Events that fell out of the buffer between two values are reported as a warning.
    """

    def __init__(self, on_event: Optional[Callable[[dict], Any]] = None, *, latest_key: str = "latest_seq",
                 events_key: str = "events", seq_key: str = "seq", hold: int = 16):
        self.on_event = on_event
        self.latest_key, self.events_key, self.seq_key = latest_key, events_key, seq_key
        self.hold = hold
        self.cursor: Optional[int] = None
        self.lost = 0  # events that fell out of the engine's buffer before they were seen
        self._held: list[Any] = []

    def spawn(self) -> "SequencedEventFeed":
        """A new feed with the same keys, buffer size and on_event (for another owner's sequence)."""
        return SequencedEventFeed(self.on_event, latest_key=self.latest_key, events_key=self.events_key,
                                  seq_key=self.seq_key, hold=self.hold)

    def parse(self, value: Any) -> Optional[tuple[int, list[dict]]]:
        """A value -> ``(latest, events sorted by seq)``; None when it is not that shape."""
        try:
            data = json.loads(value) if isinstance(value, (str, bytes)) else value
        except ValueError:
            return None
        if not isinstance(data, dict) or not isinstance(data.get(self.latest_key), (int, float)):
            return None
        events = [dict(e, **{self.seq_key: int(e[self.seq_key])}) for e in data.get(self.events_key) or []
                  if isinstance(e, dict) and isinstance(e.get(self.seq_key), (int, float))]
        return int(data[self.latest_key]), sorted(events, key=lambda e: e[self.seq_key])

    def reset(self) -> None:
        self.cursor = None
        self._held = []

    def baseline(self, latest: int) -> list[dict]:
        """Start after ``latest``; returns (and delivers) the newer events among the values held until now."""
        self.cursor = int(latest)
        held, self._held = self._held, []
        out: list[dict] = []
        for value in held:
            out += self.feed(value, before_baseline=True)
        return out

    def feed(self, value: Any, before_baseline: bool = False) -> list[dict]:
        """Take one value of the property; returns the events not delivered before, oldest first, after
        passing each to ``on_event``.

        ``before_baseline``: the value was taken before the baseline was read (a held notification), so a
        lower latest number than the cursor means it is older, not that the sequence restarted.
        """
        if self.cursor is None:
            self._held = (self._held + [value])[-self.hold:]
            return []
        parsed = self.parse(value)
        if parsed is None:
            logger.warning("event feed: ignoring a value that is not {%s, %s}: %.200r",
                           self.latest_key, self.events_key, value)
            return []
        latest, events = parsed
        cursor = self.cursor
        if latest <= cursor and before_baseline:
            return []
        if latest < cursor:
            logger.info("event feed: sequence went back (%d < %d): the engine restarted it", latest, cursor)
            cursor = 0
        new = [e for e in events if e[self.seq_key] > cursor]
        if new and new[0][self.seq_key] > cursor + 1:  # from 0 too: a baseline or restart at 0 is a real start
            gone = new[0][self.seq_key] - cursor - 1
            self.lost += gone
            logger.warning("event feed: events %d..%d are gone (more between two values than the engine keeps)",
                           cursor + 1, new[0][self.seq_key] - 1)
        self.cursor = max(cursor, latest)
        if self.on_event is not None:
            for event in new:
                try:
                    self.on_event(event)
                except Exception:
                    logger.exception("event feed: on_event failed for %r", event)
        return new


class PropertyEventStream:
    """
    Events from an event-buffer property of a preset (see SequencedEventFeed), pushed by UE as notifications.

    On every connection: find the property (by C++ name) in the presets, register its preset, read its
    current value as the baseline, then deliver each event in later notifications once. The property's
    preset entry can be missing or unbound for a moment after UE (re)starts -- its owner is still being
    created -- so this looks again every ``retry`` seconds until it is there.

    A preset entry can be bound to several objects, each with its own event counter: each owner's
    sequence is followed on its own (``feeds``, by object path, from the ``ObjectPath`` of the baseline's
    values and of each notification), so one owner's events never hide or replay another's. An owner
    first heard from later (bound since) starts from its first notification: its newest event is
    delivered, older ones in its buffer are taken as history. All of them go to ``on_event``. With one owner,
    ``feed`` is its feed.

    Args:
        rc: The connection (started, or started later).
        property_name: The property's C++ name (``UIEventsJson``), or an ExposedProperty to skip the look-up.
        on_event: Called with each event dict, on rc's loop.
        feed: A SequencedEventFeed to use (for other key names); its on_event is replaced by ``on_event``.
            Further owners get copies of it.
        retry: Seconds between attempts while the property or its value cannot be found.
    """

    def __init__(self, rc: RemoteControlWebSocket, property_name: Union[str, ExposedProperty],
                 on_event: Optional[Callable[[dict], Any]] = None, *, feed: Optional[SequencedEventFeed] = None,
                 retry: float = 2.0):
        self.rc = rc
        self.property_name = property_name if isinstance(property_name, str) else property_name.property
        self.exposed: Optional[ExposedProperty] = None if isinstance(property_name, str) else property_name
        self._fixed = not isinstance(property_name, str)
        self.feed = feed or SequencedEventFeed()
        if on_event is not None:
            self.feed.on_event = on_event
        self.feeds: dict[str, SequencedEventFeed] = {}  # owner object path -> its sequence ("" when unnamed)
        self.retry = retry
        self.ready_generation = -1  # rc.generation the baseline was read on
        self._ready = asyncio.Event()
        self._baselined = False
        # Notifications before the baseline: (position received, preset, field).
        self._early: list[tuple[int, str, dict]] = []
        self._removers: list[Callable[[], None]] = []
        self._task: Optional[asyncio.Task] = None
        self._task_generation = -1

    @property
    def ready(self) -> bool:
        """Listening on the current connection (baseline read)."""
        return self.rc.connected and self.ready_generation == self.rc.generation

    @property
    def lost(self) -> int:
        """Events that fell out of an engine buffer before they were seen, over every owner."""
        return sum(f.lost for f in self.feeds.values())

    async def wait_ready(self, timeout: Optional[float] = None) -> None:
        try:
            await asyncio.wait_for(self._ready.wait(), timeout)
        except asyncio.TimeoutError as exc:
            raise TimeoutError(f"{self.property_name}: not listening within {timeout} s") from exc

    def start(self) -> None:
        """Begin (on the running loop): now if connected, and again on every new connection. After
        ``stop()``, starts over."""
        if not self._removers:
            self._removers = [
                self.rc.on_fields_changed(self._on_field),
                self.rc.on_connect(lambda rc: self._restart()),
                self.rc.on_disconnect(lambda rc: self._ready.clear()),
            ]
        if self.rc.connected:
            self._restart()

    def stop(self) -> None:
        """Stop listening: no more events, and no set-up on later connections, until ``start()``."""
        for remove in self._removers:
            remove()
        self._removers = []
        if self._task is not None:
            self._task.cancel()
        self._task = None
        self._task_generation = -1
        self.ready_generation = -1
        self._baselined = False
        self._early = []
        self._ready.clear()

    def _restart(self) -> None:
        generation = self.rc.generation
        if self._task_generation == generation and (self.ready_generation == generation
                                                     or (self._task is not None and not self._task.done())):
            # Already listening, or setting up, on this connection (start() and the connect callback can both
            # get here): a second baseline would reset the cursor under events already delivered.
            return
        if self._task is not None and not self._task.done():
            self._task.cancel()
        self.feed.reset()
        self.feeds = {}
        self._baselined = False
        self._early = []
        self._ready.clear()
        self._task_generation = generation
        self._task = asyncio.get_running_loop().create_task(self._set_up(generation))

    def _matches(self, preset: str, field: dict) -> bool:
        exposed = self.exposed
        return (exposed is not None and field.get("PropertyLabel") == exposed.label
                and (not preset or preset == exposed.preset))

    def _feed_for(self, field: dict) -> Optional[SequencedEventFeed]:
        owner = field.get("ObjectPath") or ""
        feed = self.feeds.get(owner)
        if feed is None and len(self.feeds) == 1 and (not owner or "" in self.feeds):
            # One owner, and one side does not name it: the same one. A DIFFERENT named owner is not --
            # sharing a cursor would drop its events or take its counter for a restart.
            feed = next(iter(self.feeds.values()))
        return feed

    def _take(self, field: dict, received: int) -> None:
        feed = self._feed_for(field)
        if feed is None:
            # An owner the baseline did not cover (bound, or readable, only since). UE sent this because the
            # value changed, for its newest event, so that one is new; the older ones in its buffer can be
            # from before it was bound, and are taken as history, as a baseline would.
            parsed = self.feed.parse(field.get("PropertyValue"))
            if parsed is None:
                return
            owner = field.get("ObjectPath") or ""
            feed = self.feed.spawn()
            feed.baseline(parsed[0] - 1)
            self.feeds[owner] = feed
            logger.info("%s: also listening on %s, from event %d", self.property_name, owner, parsed[0])
        feed.feed(field.get("PropertyValue"))

    def _on_field(self, preset: str, field: dict) -> None:
        if not self._baselined:
            # No baseline yet (and maybe no look-up, so no telling which field is ours): kept, with when it
            # came, and sorted out once the baseline is read.
            self._early = (self._early + [(self.rc.received, preset, field)])[-64:]
        elif self._matches(preset, field):
            self._take(field, self.rc.received)

    async def _set_up(self, generation: int) -> None:
        rc = self.rc
        logged = False
        attempt = 0
        while rc.connected and rc.generation == generation:
            attempt += 1
            try:
                if not self._fixed:
                    # This connection's index, shared with other callers; read again when retrying (the
                    # property's owner may have been bound since).
                    index = await rc.index(refresh=attempt > 1)
                    found = index.property(self.property_name)
                    self.exposed = found if found is not None and found.bound else None
                if self.exposed is not None:
                    await rc.register_preset(self.exposed.preset)
                    reply = await rc.request("GET", f"/remote/preset/{self.exposed.preset}/property/"
                                                    f"{self.exposed.label}")
                    values = reply.body.get("PropertyValues", []) if reply.ok and isinstance(reply.body, dict) else []
                    baselines: dict[str, int] = {}
                    for entry in values:
                        if not isinstance(entry, dict):
                            continue
                        parsed = self.feed.parse(entry.get("PropertyValue"))
                        if parsed is not None:
                            baselines[entry.get("ObjectPath") or ""] = parsed[0]
                    if baselines and rc.generation == generation:
                        self.feeds = {}
                        for owner, latest in baselines.items():
                            feed = self.feed if not self.feeds else self.feed.spawn()
                            feed.baseline(latest)
                            self.feeds[owner] = feed
                        self._baselined = True
                        # A notification received before the reply was queued by UE before it read the value:
                        # the baseline already covers it (and a lower number in it is older, not a restart).
                        # Those after it are newer, and taken as any later one.
                        early, self._early = self._early, []
                        for received, preset, field in early:
                            if received > reply.received and self._matches(preset, field):
                                self._take(field, received)
                        self.ready_generation = generation
                        self._ready.set()
                        logger.info("%s: listening for events after %s (%s on preset %s)", self.property_name,
                                    ", ".join(f"{latest}" + (f" on {owner}" if len(baselines) > 1 else "")
                                              for owner, latest in baselines.items()),
                                    self.exposed.label, self.exposed.preset)
                        return
                if not logged:
                    logger.warning("%s: not exposed and bound on any preset, or its value is unreadable; retrying",
                                   self.property_name)
                    logged = True
            except (ConnectionError, TimeoutError, RemoteControlWebSocketError) as exc:
                if not logged:
                    logger.warning("%s: set-up failed (%s); retrying", self.property_name, exc)
                    logged = True
            await asyncio.sleep(self.retry)


# ── pacing ───────────────────────────────────────────────────────


class LatestWins:
    """
    Per key, one send at a time; of the sends asked for meanwhile, only the newest goes next.

    For inputs that each carry the whole current state (detections, joint targets, a panel), where an
    intermediate one is not worth sending. With sends that wait for UE's reply (``preset_call``,
    ``request``), each key has at most one reply outstanding however often it is called, so the caller
    stays inside UE's one-message-per-frame budget. Sends UE does not answer (``object_call``) can go
    through the same key, which keeps that key's sends in call order whichever kind each is -- e.g. a
    preset call while the owner is unknown, then object calls -- and an older one never lands after a
    newer one.

    ``send`` is a callable returning an awaitable, called when its turn comes. A send that raises is
    logged and the next one goes. ``submit`` must be called on the loop (from another thread:
    ``RemoteControlThread.submit_latest``).
    """

    def __init__(self) -> None:
        self._pending: dict[Any, Callable[[], Awaitable[Any]]] = {}
        self._running: dict[Any, asyncio.Task] = {}
        self.superseded = 0  # sends replaced by a newer one before their turn

    def submit(self, key: Any, send: Callable[[], Awaitable[Any]]) -> None:
        if key in self._pending:
            self.superseded += 1
        self._pending[key] = send
        if key not in self._running:
            self._running[key] = asyncio.get_running_loop().create_task(self._drain(key))

    def busy(self, key: Any) -> bool:
        """A send for ``key`` is under way."""
        return key in self._running

    def drop(self, key: Any = None) -> None:
        """Forget the waiting send for ``key`` (every key: None). One under way finishes."""
        if key is None:
            self._pending.clear()
        else:
            self._pending.pop(key, None)

    async def _drain(self, key: Any) -> None:
        try:
            while key in self._pending:
                send = self._pending.pop(key)
                try:
                    await send()
                except Exception as exc:
                    logger.debug("LatestWins: send for %r failed: %r", key, exc)
        finally:
            self._running.pop(key, None)


# ── for synchronous code ─────────────────────────────────────────


class RemoteControlThread:
    """
    A RemoteControlWebSocket on its own event loop, in a daemon thread, for synchronous code.

    ``object_call`` does not wait (it returns a concurrent.futures.Future of whether it was sent);
    ``request`` / ``batch`` / ``preset_call`` / ``load_index`` block until UE replies; ``submit_latest``
    queues a send on ``latest`` (a LatestWins) and returns at once. Callbacks (``watch_events``' on_event,
    listeners added through ``rc``) run on the background thread.
    """

    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_WS_PORT, *, connect_timeout: Optional[float] = 5.0,
                 **options: Any):
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, name="ramms-rc-websocket", daemon=True)
        self._thread.start()
        self.rc: RemoteControlWebSocket = self.call(self._make(host, port, options))
        self.connect_timeout = connect_timeout
        self.latest = LatestWins()
        self._streams: list[PropertyEventStream] = []

    @staticmethod
    async def _make(host: str, port: int, options: dict) -> RemoteControlWebSocket:
        rc = RemoteControlWebSocket(host, port, **options)
        rc.start()
        return rc

    def call(self, coro: Awaitable, timeout: Optional[float] = None) -> Any:
        """Run a coroutine on the background loop and wait for its result."""
        return asyncio.run_coroutine_threadsafe(coro, self._loop).result(timeout)

    def submit(self, coro: Awaitable) -> concurrent.futures.Future:
        """Run a coroutine on the background loop without waiting."""
        return asyncio.run_coroutine_threadsafe(coro, self._loop)

    @property
    def connected(self) -> bool:
        return self.rc.connected

    def wait_connected(self, timeout: Optional[float] = None) -> None:
        self.call(self.rc.wait_connected(timeout))

    def object_call(self, object_path: str, function: str, parameters: Optional[dict] = None,
                    transaction: bool = False) -> concurrent.futures.Future:
        return self.submit(self.rc.object_call(object_path, function, parameters, transaction))

    def object_call_all(self, object_paths: Iterable[str], function: str, parameters: Optional[dict] = None,
                        transaction: bool = False) -> concurrent.futures.Future:
        return self.submit(self.rc.object_call_all(list(object_paths), function, parameters, transaction))

    def request(self, verb: str, url: str, body: Any = None, timeout: Optional[float] = None) -> RemoteResponse:
        self._wait_for_connection()
        return self.call(self.rc.request(verb, url, body, timeout))

    def batch(self, requests: Sequence[tuple[str, str, Any]], timeout: Optional[float] = None) -> list[RemoteResponse]:
        self._wait_for_connection()
        return self.call(self.rc.batch(list(requests), timeout))

    def preset_call(self, preset: str, label: str, parameters: Optional[dict] = None, transaction: bool = False,
                    timeout: Optional[float] = None) -> RemoteResponse:
        self._wait_for_connection()
        return self.call(self.rc.preset_call(preset, label, parameters, transaction, timeout))

    def submit_latest(self, key: Any, send: Callable[[], Awaitable[Any]]) -> None:
        """``latest.submit(key, send)`` on the background loop; ``send`` is called there, when its turn comes."""
        self._loop.call_soon_threadsafe(self.latest.submit, key, send)

    def load_index(self, presets: Optional[Sequence[str]] = None, timeout: Optional[float] = None,
                   refresh: bool = False) -> PresetIndex:
        """This connection's shared index (``rc.index``); with ``presets``, a fresh read of just those."""
        self._wait_for_connection()
        if presets is not None:
            return self.call(PresetIndex.load(self.rc, presets, timeout))
        return self.call(self.rc.index(refresh, timeout))

    def watch_events(self, property_name: Union[str, ExposedProperty], on_event: Callable[[dict], Any],
                     wait: Optional[float] = None, **options: Any) -> PropertyEventStream:
        """Start a PropertyEventStream; with ``wait``, block up to that long until it is listening."""
        async def start() -> PropertyEventStream:
            stream = PropertyEventStream(self.rc, property_name, on_event, **options)
            stream.start()
            return stream
        stream = self.call(start())
        self._streams.append(stream)
        if wait is not None:
            self.call(stream.wait_ready(wait))
        return stream

    def _wait_for_connection(self) -> None:
        if not self.rc.connected and self.connect_timeout is not None:
            self.wait_connected(self.connect_timeout)

    def close(self) -> None:
        if not self._loop.is_running():
            return
        for stream in self._streams:
            self._loop.call_soon_threadsafe(stream.stop)
        try:
            self.call(self.rc.close(), timeout=5.0)
        finally:
            self._loop.call_soon_threadsafe(self._loop.stop)
            self._thread.join(timeout=5.0)

    def __enter__(self) -> "RemoteControlThread":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

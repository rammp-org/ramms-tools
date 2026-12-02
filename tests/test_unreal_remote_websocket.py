"""ramms_tools.unreal_remote.websocket against an in-process stand-in for UE's Remote Control WebSocket server.

FakeUE speaks the parts of the protocol the module uses, in UE 5.8's shapes: the "http" tunnel (replies
carry the RequestId at the top level), "/remote/batch" (one reply for all), "object.call" (no reply),
"preset.register", and PresetFieldsChanged notifications of an event-buffer property shaped like
RammsUI's RammsBridgeReceiver.UIEventsJson.
"""
from __future__ import annotations

import asyncio
import json
import logging
import threading
import time

import pytest

websockets = pytest.importorskip("websockets")

from ramms_tools.unreal_remote.websocket import (  # noqa: E402
    PresetIndex,
    PropertyEventStream,
    RemoteControlThread,
    RemoteControlWebSocket,
    RemoteResponse,
    SequencedEventFeed,
)

RECEIVER = "/Game/Maps/Map_UI.Map_UI:PersistentLevel.RammsBridgeReceiver_1"
POSE = "/Game/Maps/Map_UI.Map_UI:PersistentLevel.BP_Display_C_1.RammsSkeletalPose"
LABEL = "UIEvents Json"


def owners(*paths):
    return [{"Name": p.rsplit(".", 1)[-1], "Path": p} for p in paths]


def function_entry(label, name, args=(), bound_to=(RECEIVER,), owners_key=True):
    entry = {"DisplayName": label, "UnderlyingFunction": {"Name": name, "Arguments": [{"Name": a} for a in args]}}
    if owners_key:
        entry["OwnerObjects"] = owners(*bound_to)
    return entry


def property_entry(label, name, bound_to=(RECEIVER,)):
    return {"DisplayName": label, "UnderlyingProperty": {"Name": name}, "OwnerObjects": owners(*bound_to)}


class FakeUE:
    def __init__(self):
        self.events: list[dict] = []
        self.seq = 0
        self.events_bound = True
        self.calls: list[dict] = []        # object.call parameters, in arrival order
        self.http: list[tuple[str, str]] = []  # (verb, url) of every tunnelled request (not batch sub-requests)
        self.delays: dict[str, float] = {}
        self.drop_ids: set[int] = set()    # batch sub-request ids to leave unanswered
        self.registered: dict[object, set[str]] = {}
        self.server = None
        self.port = None

    # ── what the presets expose ─────────────────────────────────

    def descriptions(self):
        return {
            "RCPS": {"Preset": {"Name": "RCPS", "Groups": [
                {"Name": "Bridge", "ExposedFunctions": [
                    function_entry("Update Panel", "UpdatePanel", ["PanelJSON"]),
                    function_entry("Update Detected Objects", "UpdateDetectedObjects", ["DetectedObjectsJSON"]),
                    function_entry("Poll UIEvents", "PollUIEvents", ["SinceSequence"]),
                ], "ExposedProperties": [
                    property_entry(LABEL, "UIEventsJson", (RECEIVER,) if self.events_bound else ()),
                ]},
                {"Name": "UI", "ExposedFunctions": [
                    function_entry("Set All Joint Targets", "SetAllJointTargets", [], (POSE,)),
                ]},
            ]}},
            "RCP_Old": {"Preset": {"Name": "RCP_Old", "Groups": [{"Name": "G", "ExposedFunctions": [
                # A stale copy, bound to nothing: must not win over RCPS's bound one.
                function_entry("Update Panel (1)", "UpdatePanel", ["PanelJSON"], ()),
                function_entry("Orphan", "OrphanFunction", [], ()),
            ]}]}},
        }

    def ui_events_value(self):
        return json.dumps({"latest_seq": self.seq, "events": self.events[-16:]})

    # ── routes ──────────────────────────────────────────────────

    def route(self, verb, url, body):
        if url == "/remote/presets":
            return 200, {"Presets": [{"Name": n} for n in self.descriptions()]}
        if url == "/remote/batch":
            responses = []
            for sub in body["Requests"]:
                if sub["RequestId"] in self.drop_ids:
                    continue
                code, rbody = self.route(sub["Verb"], sub["URL"], sub.get("Body"))
                responses.append({"RequestId": sub["RequestId"], "ResponseCode": code, "ResponseBody": rbody})
            return 200, {"Responses": responses}
        if url == f"/remote/preset/RCPS/property/{LABEL}":
            return 200, {"PropertyValues": [{"ObjectPath": RECEIVER, "PropertyValue": self.ui_events_value()}]}
        if url.startswith("/remote/preset/"):
            name = url[len("/remote/preset/"):]
            if name in self.descriptions():
                return 200, self.descriptions()[name]
        if url == "/slow" or url == "/fast":
            return 200, {"url": url}
        return 404, {"errorMessage": f"Route {url} could not be found."}

    # ── the server ──────────────────────────────────────────────

    async def start(self, port=0):
        self.server = await websockets.serve(self._handler, "127.0.0.1", port, max_size=None)
        self.port = list(self.server.sockets)[0].getsockname()[1]
        return self

    async def stop(self):
        self.server.close()
        await self.server.wait_closed()

    async def drop_clients(self):
        for ws in list(self.registered):
            await ws.close()

    async def _handler(self, ws, *args):
        self.registered[ws] = set()
        try:
            async for raw in ws:
                message = json.loads(raw)
                name, params = message.get("MessageName"), message.get("Parameters") or {}
                if name == "http":
                    asyncio.get_running_loop().create_task(self._reply(ws, params))
                elif name == "object.call":
                    self.calls.append(params)
                elif name == "preset.register":
                    self.registered[ws].add(params["PresetName"])
        finally:
            self.registered.pop(ws, None)

    async def _reply(self, ws, params):
        self.http.append((params["Verb"], params["Url"]))
        # Answered as UE does: read when the request is handled; only the reply is late.
        code, body = self.route(params["Verb"], params["Url"], params.get("Body"))
        await asyncio.sleep(self.delays.get(params["Url"], 0))
        await ws.send(json.dumps({"RequestId": params["RequestId"], "ResponseCode": code, "ResponseBody": body}))

    # ── engine-side events ─────────────────────────────────────

    async def post(self, *events, notify=True):
        """Post events; with notify, ONE notification for all of them (as when they share a frame)."""
        for event in events:
            self.seq += 1
            self.events.append(dict(event, seq=self.seq))
        if notify:
            await self.notify()

    async def notify(self):
        message = json.dumps({"Type": "PresetFieldsChanged", "PresetName": "RCPS", "PresetId": "x",
                              "ChangedFields": [{"PropertyLabel": LABEL, "ObjectPath": RECEIVER, "Id": "y",
                                                 "PropertyValue": self.ui_events_value()}],
                              "SequenceNumber": self.seq})
        for ws, presets in list(self.registered.items()):
            if "RCPS" in presets:
                await ws.send(message)

    def restart_sequence(self):
        self.seq, self.events = 0, []


async def until(predicate, timeout=3.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        await asyncio.sleep(0.01)


async def connected_pair():
    ue = await FakeUE().start()
    rc = RemoteControlWebSocket("127.0.0.1", ue.port, timeout=2.0, reconnect_delay=0.05, max_reconnect_delay=0.1)
    rc.start()
    await rc.wait_connected(3.0)
    return ue, rc


# ── transport ────────────────────────────────────────────────────


def test_replies_are_matched_to_their_requests():
    async def main():
        ue, rc = await connected_pair()
        ue.delays["/slow"] = 0.2
        slow, fast = await asyncio.gather(rc.request("GET", "/slow"), rc.request("GET", "/fast"))
        assert slow.body == {"url": "/slow"} and fast.body == {"url": "/fast"}
        missing = await rc.request("GET", "/nope")
        assert not missing.ok and missing.code == 404 and "could not be found" in missing.error
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_in_band_errors_are_not_ok():
    assert not RemoteResponse(200, {"errorMessage": "Function does not exist\n"}).ok
    assert RemoteResponse(200, {"errorMessage": "x\n"}).error == "x"
    assert RemoteResponse(0, None).error == "no reply"


def test_batch_is_one_tunnelled_request_and_keeps_order():
    async def main():
        ue, rc = await connected_pair()
        ue.drop_ids = {1}
        replies = await rc.batch([("GET", "/remote/preset/RCPS", None), ("GET", "/fast", None),
                                  ("GET", "/remote/preset/Nope", None)])
        assert ue.http == [("PUT", "/remote/batch")]
        assert replies[0].ok and "Preset" in replies[0].body
        assert replies[1] == RemoteResponse(0, None)
        assert replies[2].code == 404
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_object_call_sends_without_a_request():
    async def main():
        ue, rc = await connected_pair()
        assert await rc.object_call(RECEIVER, "UpdatePanel", {"PanelJSON": "{}"})
        assert await rc.object_call_all([RECEIVER, POSE], "SetAllJointTargets", {"Values": [1.0]}) == 2
        await until(lambda: len(ue.calls) == 3)
        assert ue.calls[0] == {"ObjectPath": RECEIVER, "FunctionName": "UpdatePanel",
                               "Parameters": {"PanelJSON": "{}"}, "GenerateTransaction": False}
        assert [c["ObjectPath"] for c in ue.calls[1:]] == [RECEIVER, POSE]
        assert ue.http == []
        await rc.close()
        assert not await rc.object_call(RECEIVER, "UpdatePanel")  # not connected: nothing sent
        await ue.stop()
    asyncio.run(main())


def test_requests_fail_fast_when_not_connected_and_the_client_reconnects():
    async def main():
        ue, rc = await connected_pair()
        port = ue.port
        await ue.stop()
        await until(lambda: not rc.connected)
        with pytest.raises(ConnectionError):
            await rc.request("GET", "/fast")
        ue = await FakeUE().start(port)
        await rc.wait_connected(3.0)
        assert rc.generation == 2
        assert (await rc.request("GET", "/fast")).ok
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_registered_presets_are_registered_again_on_reconnect():
    async def main():
        ue, rc = await connected_pair()
        await rc.register_preset("RCPS")
        await until(lambda: any("RCPS" in p for p in ue.registered.values()))
        await ue.drop_clients()
        await until(lambda: rc.generation == 2 and rc.connected)
        await until(lambda: any("RCPS" in p for p in ue.registered.values()))
        await rc.close()
        await ue.stop()
    asyncio.run(main())


# ── preset index ─────────────────────────────────────────────────


def test_preset_index_prefers_bound_entries_and_keeps_unknown_owners():
    ue = FakeUE()
    descriptions = ue.descriptions()
    descriptions["RCP_Old"]["Preset"]["Groups"][0]["ExposedFunctions"].append(
        function_entry("Mystery", "Mystery", owners_key=False))
    index = PresetIndex.from_descriptions(dict(reversed(list(descriptions.items()))))  # the stale preset first
    panel = index.function("UpdatePanel")
    assert (panel.preset, panel.label, panel.owners, panel.arguments) == ("RCPS", "Update Panel", (RECEIVER,),
                                                                          ("PanelJSON",))
    assert len(index.functions["UpdatePanel"]) == 2
    assert index.function("SetAllJointTargets").owners == (POSE,)
    assert index.function("Mystery").owners is None and not index.function("Mystery").bound
    assert index.unbound() == ["OrphanFunction"]
    prop = index.property("UIEventsJson")
    assert (prop.preset, prop.label, prop.owners) == ("RCPS", LABEL, (RECEIVER,))
    assert index.function("Nothing") is None


def test_preset_index_loads_in_two_replies():
    async def main():
        ue, rc = await connected_pair()
        index = await PresetIndex.load(rc)
        assert ue.http == [("GET", "/remote/presets"), ("PUT", "/remote/batch")]
        assert index.function("UpdateDetectedObjects").label == "Update Detected Objects"
        await rc.close()
        await ue.stop()
    asyncio.run(main())


# ── event feed ───────────────────────────────────────────────────


def value(latest, *seqs, **extra):
    return json.dumps({"latest_seq": latest, "events": [dict(extra, seq=s, id=f"e{s}") for s in seqs]})


def test_feed_delivers_each_event_once_in_order():
    got = []
    feed = SequencedEventFeed(got.append)
    feed.baseline(3)
    assert [e["seq"] for e in feed.feed(value(5, 1, 2, 3, 5, 4))] == [4, 5]
    assert feed.feed(value(5, 1, 2, 3, 4, 5)) == []  # the same value again: nothing new
    assert [e["seq"] for e in feed.feed(value(6, 2, 3, 4, 5, 6))] == [6]
    assert [e["id"] for e in got] == ["e4", "e5", "e6"]


def test_feed_holds_values_until_the_baseline():
    feed = SequencedEventFeed()
    assert feed.feed(value(4, 1, 2, 3, 4)) == []
    assert [e["seq"] for e in feed.baseline(2)] == [3, 4]


def test_feed_takes_a_restarted_sequence_as_new():
    feed = SequencedEventFeed()
    feed.baseline(40)
    assert [e["seq"] for e in feed.feed(value(2, 1, 2))] == [1, 2]
    assert feed.cursor == 2


def test_feed_reports_events_that_fell_out_of_the_buffer(caplog):
    feed = SequencedEventFeed()
    feed.baseline(1)
    with caplog.at_level(logging.WARNING):
        new = feed.feed(value(30, *range(15, 31)))
    assert [e["seq"] for e in new] == list(range(15, 31))
    assert feed.lost == 13 and "events 2..14 are gone" in caplog.text


def test_feed_ignores_other_shapes_and_takes_dicts():
    feed = SequencedEventFeed(latest_key="LatestSequence", events_key="Events", seq_key="Seq")
    feed.baseline(0)
    assert feed.feed("not json") == []
    assert feed.feed({"LatestSequence": 1, "Events": [{"Seq": 1}]}) == [{"Seq": 1}]


# ── events pushed by UE ──────────────────────────────────────────


def test_event_stream_delivers_new_events_once_and_survives_reconnects():
    async def main():
        ue, rc = await connected_pair()
        await ue.post({"event_type": "button_pressed", "button_id": "before"}, notify=False)  # from an earlier client
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await stream.wait_ready(3.0)
        assert stream.feed.cursor == 1

        await ue.post({"button_id": "a"})
        await ue.post({"button_id": "b1"}, {"button_id": "b2"}, {"button_id": "b3"})  # coalesced: one notification
        await until(lambda: len(got) == 4)
        assert [e["button_id"] for e in got] == ["a", "b1", "b2", "b3"]
        assert [e["seq"] for e in got] == [2, 3, 4, 5]

        await ue.post({"button_id": "while away"}, notify=False)
        await ue.drop_clients()
        await until(lambda: rc.generation == 2 and stream.ready)
        await ue.post({"button_id": "c"})
        await until(lambda: len(got) == 5)
        assert got[-1]["button_id"] == "c"  # "while away" predates the new connection's baseline

        ue.restart_sequence()  # the level reloaded: UE's sequence starts over
        await ue.post({"button_id": "d"})
        await until(lambda: len(got) == 6)
        assert (got[-1]["button_id"], got[-1]["seq"]) == ("d", 1)
        await asyncio.sleep(0.1)
        assert len(got) == 6  # and nothing twice
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_event_stream_waits_until_the_property_is_bound():
    async def main():
        ue, rc = await connected_pair()
        ue.events_bound = False  # its owner is not there yet (UE still starting the level)
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await asyncio.sleep(0.2)
        assert not stream.ready
        ue.events_bound = True
        await stream.wait_ready(3.0)
        await ue.post({"button_id": "a"})
        await until(lambda: len(got) == 1)
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_event_stream_keeps_notifications_from_before_its_baseline():
    async def main():
        ue, rc = await connected_pair()
        await rc.register_preset("RCPS")
        ue.delays[f"/remote/preset/RCPS/property/{LABEL}"] = 0.3  # the baseline read is slow ...
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await until(lambda: ("GET", f"/remote/preset/RCPS/property/{LABEL}") in ue.http)
        await ue.post({"button_id": "during"})  # ... and an event comes meanwhile
        await stream.wait_ready(3.0)
        await until(lambda: len(got) == 1)
        assert got[0]["button_id"] == "during"
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


# ── synchronous use ──────────────────────────────────────────────


class FakeUEThread:
    def __init__(self):
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()
        self.ue = self.run(FakeUE().start())

    def run(self, coro):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(5)

    def close(self):
        self.run(self.ue.stop())
        self.loop.call_soon_threadsafe(self.loop.stop)


def test_thread_facade():
    fake = FakeUEThread()
    got = []
    try:
        with RemoteControlThread("127.0.0.1", fake.ue.port, reconnect_delay=0.05) as rc:
            index = rc.load_index()
            update = index.function("UpdateDetectedObjects")
            assert rc.object_call_all(update.owners, update.function, {"DetectedObjectsJSON": "{}"}).result(2) == 1
            assert rc.request("GET", "/fast").body == {"url": "/fast"}
            assert [r.code for r in rc.batch([("GET", "/fast", None), ("GET", "/nope", None)])] == [200, 404]
            rc.watch_events("UIEventsJson", got.append, wait=3.0, retry=0.05)
            fake.run(fake.ue.post({"button_id": "x"}))
            deadline = time.monotonic() + 3
            while not got and time.monotonic() < deadline:
                time.sleep(0.01)
            assert [e["button_id"] for e in got] == ["x"]
            assert fake.ue.calls[0]["FunctionName"] == "UpdateDetectedObjects"
    finally:
        fake.close()

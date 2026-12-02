"""ramms_tools.unreal_remote.websocket against an in-process stand-in for UE's Remote Control WebSocket server.

FakeUE speaks the parts of the protocol the module uses, in UE 5.8's shapes: the "http" tunnel (replies
carry the RequestId at the top level), "/remote/batch" (one reply for all), "object.call" (no reply),
"preset.register", and PresetFieldsChanged notifications of an event-buffer property shaped like
RammsUI's RammsBridgeReceiver.UIEventsJson. Like UE it sends each client's messages in the order it
queued them, and with frame_rate set, at most one per frame.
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
    LatestWins,
    PresetIndex,
    PropertyEventStream,
    RemoteControlThread,
    RemoteControlWebSocket,
    RemoteResponse,
    SequencedEventFeed,
)

RECEIVER = "/Game/Maps/Map_UI.Map_UI:PersistentLevel.RammsBridgeReceiver_1"
SECOND = "/Game/Maps/Map_UI.Map_UI:PersistentLevel.RammsBridgeReceiver_2"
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
    def __init__(self, frame_rate=None):
        self.frame_rate = frame_rate      # None: send at once; else one queued message per client per frame
        self.outboxes: dict[object, asyncio.Queue] = {}
        self.max_outbox = 0
        self.events: list[dict] = []
        self.seq = 0
        self.events_bound = True
        self.second = None  # with {"seq": n, "events": [...]}: UIEventsJson is also bound to SECOND, its own counter
        self.calls: list[dict] = []        # object.call parameters, in arrival order
        self.http: list[tuple[str, str]] = []  # (verb, url) of every tunnelled request (not batch sub-requests)
        self.delays: dict[str, float] = {}  # url -> seconds before its reply is queued (out of order)
        self.preset_calls: list[str] = []
        self.registrations: list[tuple] = []  # ("register", preset, IgnoreRemoteChanges) / ("unregister", preset)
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
                    property_entry(LABEL, "UIEventsJson", self.owners() if self.events_bound else ()),
                ]},
                {"Name": "UI", "ExposedFunctions": [
                    function_entry("Set All Joint Targets", "SetAllJointTargets", [], (POSE,) if self.events_bound else ()),
                ]},
            ]}},
            "RCP_Old": {"Preset": {"Name": "RCP_Old", "Groups": [{"Name": "G", "ExposedFunctions": [
                # A stale copy, bound to nothing: must not win over RCPS's bound one.
                function_entry("Update Panel (1)", "UpdatePanel", ["PanelJSON"], ()),
                function_entry("Orphan", "OrphanFunction", [], ()),
            ]}]}},
        }

    def owners(self):
        return (RECEIVER, SECOND) if self.second is not None else (RECEIVER,)

    def ui_events_value(self, owner=RECEIVER):
        if owner == SECOND:
            return json.dumps({"latest_seq": self.second["seq"], "events": self.second["events"][-16:]})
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
        if url.startswith("/remote/preset/RCPS/function/"):
            self.preset_calls.append(url.rsplit("/", 1)[-1])
            return 200, {"ReturnedValues": [{}]}
        if url == f"/remote/preset/RCPS/property/{LABEL}":
            if not self.events_bound:
                return 404, {"errorMessage": "Unable to resolve the preset field."}
            return 200, {"PropertyValues": [{"ObjectPath": o, "PropertyValue": self.ui_events_value(o)}
                                            for o in self.owners()]}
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
        outbox = self.outboxes[ws] = asyncio.Queue()
        sender = asyncio.get_running_loop().create_task(self._send_loop(ws, outbox))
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
                    self.registrations.append(("register", params["PresetName"], params.get("IgnoreRemoteChanges")))
                elif name == "preset.unregister":
                    self.registered[ws].discard(params["PresetName"])
                    self.registrations.append(("unregister", params["PresetName"]))
        finally:
            self.registered.pop(ws, None)
            self.outboxes.pop(ws, None)
            sender.cancel()

    def _queue(self, ws, text):
        outbox = self.outboxes.get(ws)
        if outbox is not None:
            outbox.put_nowait(text)
            self.max_outbox = max(self.max_outbox, outbox.qsize())

    async def _send_loop(self, ws, outbox):
        while True:
            text = await outbox.get()
            if self.frame_rate:
                await asyncio.sleep(1.0 / self.frame_rate)
            try:
                await ws.send(text)
            except Exception:
                return

    async def _reply(self, ws, params):
        self.http.append((params["Verb"], params["Url"]))
        delay = self.delays.get(params["Url"], 0)
        if delay:
            await asyncio.sleep(delay)
        code, body = self.route(params["Verb"], params["Url"], params.get("Body"))
        self._queue(ws, json.dumps({"RequestId": params["RequestId"], "ResponseCode": code, "ResponseBody": body}))

    # ── engine-side events ─────────────────────────────────────

    async def post(self, *events, notify=True, owner=RECEIVER):
        """Post events; with notify, ONE notification for all of them (as when they share a frame)."""
        for event in events:
            if owner == SECOND:
                self.second["seq"] += 1
                self.second["events"].append(dict(event, seq=self.second["seq"]))
            else:
                self.seq += 1
                self.events.append(dict(event, seq=self.seq))
        if notify:
            await self.notify(owner)

    async def notify(self, owner=RECEIVER):
        message = json.dumps({"Type": "PresetFieldsChanged", "PresetName": "RCPS", "PresetId": "x",
                              "ChangedFields": [{"PropertyLabel": LABEL, "ObjectPath": owner, "Id": "y",
                                                 "PropertyValue": self.ui_events_value(owner)}],
                              "SequenceNumber": self.seq})
        for ws, presets in list(self.registered.items()):
            if "RCPS" in presets:
                self._queue(ws, message)

    def restart_sequence(self):
        self.seq, self.events = 0, []


async def until(predicate, timeout=3.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        await asyncio.sleep(0.01)


async def connected_pair(**fake):
    ue = await FakeUE(**fake).start()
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


def test_feed_counts_events_lost_right_after_a_baseline_of_zero(caplog):
    feed = SequencedEventFeed()
    feed.baseline(0)
    with caplog.at_level(logging.WARNING):
        new = feed.feed(value(20, *range(5, 21)))
    assert [e["seq"] for e in new] == list(range(5, 21))
    assert feed.lost == 4 and "events 1..4 are gone" in caplog.text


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


def test_event_stream_takes_events_queued_after_its_baseline_read():
    async def main():
        ue, rc = await connected_pair(frame_rate=50.0)  # replies take frames: the set-up spans several
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await until(lambda: ("GET", f"/remote/preset/RCPS/property/{LABEL}") in ue.http)
        await ue.post({"button_id": "during"})  # queued after the reply: newer than the baseline
        await stream.wait_ready(3.0)
        await until(lambda: len(got) == 1)
        assert got[0]["button_id"] == "during" and stream.feed.cursor == 1
        await asyncio.sleep(0.1)
        assert len(got) == 1
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_event_stream_does_not_replay_a_notification_older_than_its_baseline():
    """A notification queued before UE read the baseline can carry a LOWER latest_seq than the baseline.
    That is an older value, not a restarted sequence, and its events must not be delivered."""
    async def main():
        ue, rc = await connected_pair(frame_rate=20.0)
        await rc.register_preset("RCPS")
        await until(lambda: any("RCPS" in p for p in ue.registered.values()))
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await ue.post({"button_id": "old"})                # notified: latest_seq 1, ahead of the set-up's replies
        await ue.post({"button_id": "older"}, notify=False)  # latest_seq 2 by the time UE reads the baseline
        await stream.wait_ready(3.0)
        assert stream.feed.cursor == 2
        await ue.post({"button_id": "new"})
        await until(lambda: len(got) == 1)
        await asyncio.sleep(0.15)
        assert [e["button_id"] for e in got] == ["new"]
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_event_stream_sets_up_once_per_connection():
    async def main():
        ue, rc = await connected_pair()
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await stream.wait_ready(3.0)
        await ue.post({"button_id": "a"})
        await until(lambda: len(got) == 1)
        stream._restart()  # e.g. the connect callback arriving after start() already set up
        await ue.post({"button_id": "b"})
        await until(lambda: len(got) == 2)
        assert ue.http.count(("GET", f"/remote/preset/RCPS/property/{LABEL}")) == 1
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_feed_skips_held_values_older_than_the_baseline():
    feed = SequencedEventFeed()
    for latest in (9, 10, 11):
        feed.feed(value(latest, *range(max(1, latest - 3), latest + 1)))
    assert [e["seq"] for e in feed.baseline(10)] == [11]  # 9 is older, not a restart
    assert feed.cursor == 11 and feed.lost == 0
    feed = SequencedEventFeed()
    feed.feed(value(4, 3, 4))                 # the review's case: held 4, baseline 5
    assert feed.baseline(5) == [] and feed.cursor == 5  # nothing replayed, the cursor not moved back


def test_the_connection_index_is_read_once_shared_and_again_after_a_reconnect():
    async def main():
        ue, rc = await connected_pair(frame_rate=50.0)
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        first, second = await asyncio.gather(rc.index(), rc.index())  # with the stream's own look-up
        await stream.wait_ready(3.0)
        assert first is second and await rc.index() is first
        assert ue.http.count(("GET", "/remote/presets")) == 1
        assert (await rc.index(refresh=True)) is not first and ue.http.count(("GET", "/remote/presets")) == 2
        await ue.drop_clients()
        await until(lambda: rc.generation == 2 and rc.connected)
        again = await rc.index()
        assert again.current(rc) and not first.current(rc)
        await stream.wait_ready(3.0)
        assert ue.http.count(("GET", "/remote/presets")) == 3  # the new connection's one read, shared
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_a_failed_index_read_is_not_kept():
    async def main():
        ue, rc = await connected_pair()
        route = ue.route
        ue.route = lambda verb, url, body: (500, {"errorMessage": "busy"}) if url == "/remote/presets" else route(verb, url, body)
        with pytest.raises(Exception):
            await rc.index()
        ue.route = route
        assert (await rc.index()).function("UpdatePanel") is not None
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_preset_index_records_its_connection():
    async def main():
        ue, rc = await connected_pair()
        index = await PresetIndex.load(rc)
        assert index.generation == rc.generation and index.current(rc)
        await ue.drop_clients()
        await until(lambda: rc.generation == 2 and rc.connected)
        assert not index.current(rc)
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_each_owner_of_the_property_has_its_own_sequence():
    """The property bound to two objects, each with its own counter: owner B's event 1 is not hidden by
    owner A's, and different counters are not taken for a restart."""
    async def main():
        ue, rc = await connected_pair()
        ue.second = {"seq": 7, "events": [{"button_id": f"b{n}", "seq": n} for n in range(1, 8)]}
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await stream.wait_ready(3.0)
        assert {o: f.cursor for o, f in stream.feeds.items()} == {RECEIVER: 0, SECOND: 7}
        await ue.post({"button_id": "a1"})
        await ue.post({"button_id": "b8"}, owner=SECOND)
        await ue.post({"button_id": "a2"})
        await until(lambda: len(got) == 3)
        await asyncio.sleep(0.1)
        assert [(e["button_id"], e["seq"]) for e in got] == [("a1", 1), ("b8", 8), ("a2", 2)]
        assert stream.lost == 0
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_a_stopped_stream_stays_stopped_and_can_start_again():
    async def main():
        ue, rc = await connected_pair()
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await stream.wait_ready(3.0)
        stream.stop()
        reads = lambda: ue.http.count(("GET", f"/remote/preset/RCPS/property/{LABEL}"))
        before = reads()
        await ue.post({"button_id": "while stopped"})
        await ue.drop_clients()
        await until(lambda: rc.generation == 2 and rc.connected)
        await asyncio.sleep(0.2)
        assert reads() == before and not stream.ready and got == []  # no set-up for a stopped stream
        stream.start()
        await stream.wait_ready(3.0)
        await ue.post({"button_id": "after start"})
        await until(lambda: len(got) == 1)
        assert got[0]["button_id"] == "after start"
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_close_during_the_handshake_closes_the_socket(monkeypatch):
    """close() while the handshake is under way sees no socket; the one the handshake then opens must be
    closed, not left open after shutdown."""
    import ramms_tools.unreal_remote.websocket as module

    class Socket:
        closed = False

        async def close(self):
            self.closed = True

        def __aiter__(self):
            return self

        async def __anext__(self):
            await asyncio.sleep(10)

    sockets = []

    async def slow_connect(url, **options):
        await asyncio.sleep(0.2)
        sockets.append(Socket())
        return sockets[-1]

    monkeypatch.setattr(module.websockets, "connect", slow_connect)

    async def main():
        rc = RemoteControlWebSocket("127.0.0.1", 1, timeout=2.0)
        task = rc.start()
        await asyncio.sleep(0.05)
        await rc.close()
        await asyncio.sleep(0.3)
        assert task.done() and len(sockets) == 1 and sockets[0].closed and not rc.connected
    asyncio.run(main())


def test_a_cancelled_connection_task_closes_its_socket(monkeypatch):
    import ramms_tools.unreal_remote.websocket as module
    sockets = []

    class Socket:
        closed = False

        async def close(self):
            self.closed = True

        def __aiter__(self):
            return self

        async def __anext__(self):
            await asyncio.sleep(10)

    async def connect(url, **options):
        sockets.append(Socket())
        return sockets[-1]

    monkeypatch.setattr(module.websockets, "connect", connect)

    async def main():
        rc = RemoteControlWebSocket("127.0.0.1", 1)
        task = rc.start()
        await rc.wait_connected(1.0)
        task.cancel()
        await asyncio.sleep(0.05)
        assert sockets[0].closed and not rc.connected
    asyncio.run(main())


def test_a_cancelled_connection_task_still_tells_its_listeners():
    async def main():
        ue, rc = await connected_pair()
        told = []
        rc.on_disconnect(lambda rc: told.append(rc.generation))
        stream = PropertyEventStream(rc, "UIEventsJson", retry=0.05)
        stream.start()
        await stream.wait_ready(3.0)
        rc._task.cancel()
        await asyncio.sleep(0.05)
        assert told == [1] and not stream.ready and not stream._ready.is_set()
        with pytest.raises(TimeoutError):
            await stream.wait_ready(0.1)  # not "ready" while disconnected
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_registering_again_with_another_setting_reaches_ue():
    async def main():
        ue, rc = await connected_pair()
        await rc.register_preset("RCPS", ignore_remote_changes=True)
        await rc.register_preset("RCPS", ignore_remote_changes=False)  # e.g. a stream, which needs every change
        await rc.register_preset("RCPS", ignore_remote_changes=True)   # does not take that away again
        await rc.register_preset("RCPS")
        await until(lambda: len(ue.registrations) == 3)
        await asyncio.sleep(0.05)
        assert ue.registrations == [("register", "RCPS", True), ("unregister", "RCPS"), ("register", "RCPS", False)]
        await ue.drop_clients()
        await until(lambda: len(ue.registrations) == 4)
        assert ue.registrations[-1] == ("register", "RCPS", False)  # the same on the next connection
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_an_incomplete_index_is_read_again_later():
    async def main():
        ue, rc = await connected_pair()
        rc.INCOMPLETE_INDEX_RETRY_S = 0.2
        route = ue.route
        ue.route = (lambda verb, url, body: (500, {"errorMessage": "busy"}) if url == "/remote/preset/RCP_Old"
                    else route(verb, url, body))
        first = await rc.index()
        assert first.missing == ("RCP_Old",) and first.function("UpdatePanel") is not None
        assert await rc.index() is first  # not read again at once ...
        ue.route = route
        await asyncio.sleep(0.25)
        again = await rc.index()          # ... but once the retry interval has passed
        assert again is not first and again.missing == () and len(again.functions["UpdatePanel"]) == 2
        assert await rc.index() is again
        assert ue.http.count(("PUT", "/remote/batch")) == 2
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_a_named_owner_is_never_matched_to_another_owners_sequence():
    """Only RECEIVER is readable at set-up; SECOND is bound later, with its own counter already at 7. Its
    notifications must not use RECEIVER's cursor. It starts from its first notification: the event that
    notification was sent for is delivered, the older ones in its buffer are history."""
    async def main():
        ue, rc = await connected_pair()
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.05)
        stream.start()
        await stream.wait_ready(3.0)
        assert list(stream.feeds) == [RECEIVER]
        await ue.post({"button_id": "unnamed"}, owner="")  # a notification naming no owner: the one owner's
        await until(lambda: len(got) == 1)
        ue.second = {"seq": 7, "events": [{"button_id": f"b{n}", "seq": n} for n in range(1, 8)]}
        await ue.post({"button_id": "b8"}, owner=SECOND)
        await ue.post({"button_id": "a2"})
        await ue.post({"button_id": "b9"}, owner=SECOND)
        await until(lambda: len(got) == 4)
        await asyncio.sleep(0.1)
        assert [(e["button_id"], e["seq"]) for e in got] == [("unnamed", 1), ("b8", 8), ("a2", 2), ("b9", 9)]
        assert {o: f.cursor for o, f in stream.feeds.items()} == {RECEIVER: 2, SECOND: 9}
        stream.stop()
        await rc.close()
        await ue.stop()
    asyncio.run(main())


# ── staying inside UE's reply budget ─────────────────────────────


def test_latest_wins_sends_one_at_a_time_and_only_the_newest():
    async def main():
        sent, gate = [], asyncio.Event()

        def send(n):
            async def go():
                sent.append(n)
                if n == 0:
                    await gate.wait()
            return go

        latest = LatestWins()
        latest.submit("objects", send(0))
        await asyncio.sleep(0.01)  # 0 is under way ...
        for n in range(1, 5):      # ... and these come meanwhile
            latest.submit("objects", send(n))
        latest.submit("joints", send(100))
        await asyncio.sleep(0.05)
        assert sent == [0, 100]  # "objects" 1..4 wait behind 0; another key is not held up
        gate.set()
        await until(lambda: not latest.busy("objects"))
        assert sent == [0, 100, 4] and latest.superseded == 3
    asyncio.run(main())


def _input_load(rc, stop, latest=None):
    """The UI bridge's rates: 40 detected-object pushes and 10 joint pushes a second, as preset calls."""
    async def run():
        n = 0
        while not stop.is_set():
            n += 1
            calls = [("Update Detected Objects", {"DetectedObjectsJSON": str(n)})]
            if n % 4 == 0:
                calls.append(("Set All Joint Targets", {"Values": [float(n)]}))
            for label, params in calls:
                make = (lambda label=label, params=params: rc.preset_call("RCPS", label, params, timeout=5.0))
                if latest is None:
                    asyncio.get_running_loop().create_task(make())  # fire and forget
                else:
                    latest.submit(label, make)
            await asyncio.sleep(0.025)
    return asyncio.get_running_loop().create_task(run())


def test_unpaced_preset_calls_outrun_a_slower_engine():
    async def main():
        # 12 frames a second against ~50 calls a second (timer-coarse platforms run both slower): the
        # replies queue faster than they go out, and the queue only grows.
        ue, rc = await connected_pair(frame_rate=12.0)
        stop = asyncio.Event()
        load = _input_load(rc, stop)
        await asyncio.sleep(1.5)
        stop.set()
        await load
        assert ue.max_outbox > 18, ue.max_outbox  # more than 1.5 s of frames behind
        await rc.close()
        await ue.stop()
    asyncio.run(main())


def test_latest_wins_preset_calls_leave_room_for_set_up_against_a_24_fps_engine():
    async def main():
        ue, rc = await connected_pair(frame_rate=24.0)
        ue.events_bound = False  # the receiver is not up yet: inputs go as preset calls meanwhile
        stop, latest = asyncio.Event(), LatestWins()
        load = _input_load(rc, stop, latest)
        got = []
        stream = PropertyEventStream(rc, "UIEventsJson", got.append, retry=0.25)
        stream.start()
        await asyncio.sleep(1.0)
        ue.events_bound = True
        await stream.wait_ready(5.0)
        await ue.post({"button_id": "after_bind"})
        await until(lambda: got, 3.0)
        stop.set()
        await load
        assert [e["button_id"] for e in got] == ["after_bind"]
        assert ue.max_outbox < 12, ue.max_outbox
        assert latest.superseded > 0 and ue.preset_calls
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
            assert rc.preset_call("RCPS", "Update Panel", {"PanelJSON": "{}"}).ok
            rc.submit_latest("panel", lambda: rc.rc.preset_call("RCPS", "Update Panel", {"PanelJSON": "{}"}))
            deadline = time.monotonic() + 3
            while len(fake.ue.preset_calls) < 2 and time.monotonic() < deadline:
                time.sleep(0.01)
            assert fake.ue.preset_calls == ["Update Panel", "Update Panel"]
            rc.watch_events("UIEventsJson", got.append, wait=3.0, retry=0.05)
            fake.run(fake.ue.post({"button_id": "x"}))
            deadline = time.monotonic() + 3
            while not got and time.monotonic() < deadline:
                time.sleep(0.01)
            assert [e["button_id"] for e in got] == ["x"]
            assert fake.ue.calls[0]["FunctionName"] == "UpdateDetectedObjects"
    finally:
        fake.close()

"""A panel sent again must not disturb the operator: the tool's resend steps and --repeat send it so.

What the UI does with it (nothing, for the same panel) is RammsUI's; these check that the tool sends
the same panel, as different JSON text every other time, and stops when the step ends.
"""

from __future__ import annotations

import argparse
import http.client
import json
import threading
import time

import pytest

import ramms_tools.scripts.ui_bridge_test as ubt


class Recorder:
    def __init__(self):
        self.sent = []

    def update_panel(self, pan):
        self.sent.append(json.dumps(pan))


def _wait(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        time.sleep(0.01)
    return predicate()


def test_the_resender_sends_the_same_panel_with_its_keys_in_another_order_every_other_time(capsys):
    client = Recorder()
    pan = ubt.PANEL_SCENARIOS["stress"][0]
    resender = ubt.PanelResender(client, pan, 0.01)
    assert _wait(lambda: len(client.sent) >= 4)
    resender.stop()
    count = len(client.sent)
    time.sleep(0.05)
    assert len(client.sent) == count  # stopped
    assert all(json.loads(text) == pan for text in client.sent)  # the same panel every time
    assert client.sent[0] != client.sent[1] and client.sent[0] == client.sent[2]  # as other text, every other time
    assert f"sent again {count} times" in capsys.readouterr().out


def test_the_resend_steps_stop_resending_when_they_end(monkeypatch):
    client = Recorder()
    args = argparse.Namespace(resend_interval=0.01)
    resender = ubt._resend(client, args, "long-message")
    assert json.loads(client.sent[0]) == ubt.PANEL_SCENARIOS["long-message"][0]
    assert _wait(lambda: len(client.sent) > 2)
    resender.stop()
    assert not [t for t in threading.enumerate() if t.name == "panel-resender" and t.is_alive()]


def test_panel_repeat_sends_it_again(monkeypatch, capsys):
    client = Recorder()
    monkeypatch.setattr(ubt.time, "sleep", lambda s: None)
    args = argparse.Namespace(scenario="selection", advance=False, phases=False, pct=None, scales=False,
                              interval=0.5, wait=False, timeout=1.0, repeat=3)
    assert ubt.cmd_panel(client, args) == 0
    pan = ubt.PANEL_SCENARIOS["selection"][0]
    assert len(client.sent) == 4 and all(json.loads(t) == pan for t in client.sent)
    assert "sent it again 3 times" in capsys.readouterr().out


class SlowRecorder(Recorder):
    """A push that takes a while, as an HTTP call to a busy editor does."""

    def __init__(self, delay):
        super().__init__()
        self.delay, self.in_flight = delay, threading.Event()

    def update_panel(self, pan):
        self.in_flight.set()
        time.sleep(self.delay)
        super().update_panel(pan)
        self.in_flight.clear()


def test_stop_returns_only_once_the_push_in_flight_has_landed(capsys):
    # A bounded join returned while a slow push was still under way, which then landed after the
    # next step's panel and overwrote it.
    client = SlowRecorder(0.4)
    resender = ubt.PanelResender(client, ubt.PANEL_SCENARIOS["stress"][0], 0.0)
    assert _wait(client.in_flight.is_set)
    resender.stop()
    landed = len(client.sent)
    assert not client.in_flight.is_set() and landed >= 1
    time.sleep(0.5)
    assert len(client.sent) == landed   # nothing arrives after stop() returned


class Failing:
    def __init__(self, exc):
        self.exc = exc

    def update_panel(self, pan):
        raise self.exc


@pytest.mark.parametrize("exc, reported", [
    (TimeoutError("timed out"), "TimeoutError: timed out"),
    (http.client.IncompleteRead(b"{"), "IncompleteRead: IncompleteRead(1 bytes read)"),
    (ubt.BridgeError("PUT /remote/object/call failed"), "PUT /remote/object/call failed"),
])
def test_a_failed_push_ends_the_resends_and_is_reported(capsys, exc, reported):
    # A read timeout (TimeoutError) or a truncated response (IncompleteRead) escapes BridgeClient
    # as itself, not as BridgeError: it used to end the worker with no error recorded, so the
    # step reported a clean run.
    resender = ubt.PanelResender(Failing(exc), ubt.PANEL_SCENARIOS["stress"][0], 0.0)
    assert _wait(lambda: resender.error is not None)
    resender.stop()
    assert resender.error == reported and resender.pushes == 0
    assert f"stopped on an error: {reported}" in capsys.readouterr().out


def test_panel_repeat_with_pct_sends_that_progress_panel_again(monkeypatch, capsys):
    client = Recorder()
    monkeypatch.setattr(ubt.time, "sleep", lambda s: None)
    args = argparse.Namespace(scenario="progress", advance=False, phases=False, pct=0.5, scales=False,
                              interval=0.5, wait=False, timeout=1.0, repeat=4)
    assert ubt.cmd_panel(client, args) == 0
    pan = ubt.progress_panel(0.5)
    assert len(client.sent) == 5 and all(json.loads(t) == pan for t in client.sent)
    assert "sent it again 4 times" in capsys.readouterr().out


def test_panel_repeat_is_refused_with_the_runs_of_several_panels(monkeypatch, capsys):
    client = Recorder()
    monkeypatch.setattr(ubt.time, "sleep", lambda s: None)
    for run in ({"advance": True}, {"phases": True}, {"scales": True}):
        flags = {"advance": False, "phases": False, "scales": False, **run}
        args = argparse.Namespace(scenario="progress", pct=None, interval=0.5, wait=False, timeout=1.0, repeat=3,
                                  **flags)
        assert ubt.cmd_panel(client, args) == 2
    assert client.sent == []
    assert "--repeat sends one panel again" in capsys.readouterr().err


def test_panel_scales_alone_runs_the_scale_pairs(monkeypatch):
    client = Recorder()
    monkeypatch.setattr(ubt.time, "sleep", lambda s: None)
    args = argparse.Namespace(scenario="progress", advance=False, phases=False, pct=None, scales=True,
                              interval=0.5, wait=False, timeout=1.0, repeat=0)
    assert ubt.cmd_panel(client, args) == 0
    sent = [json.loads(t)["progress"]["pct"] for t in client.sent]
    assert sent == [pct for pair in ubt.PROGRESS_SCALE_PAIRS for pct in pair]


def test_a_negative_repeat_is_refused_before_anything_is_sent():
    with pytest.raises(argparse.ArgumentTypeError, match="0 or more"):
        ubt._non_negative_int("-1")
    assert ubt._non_negative_int("0") == 0 and ubt._non_negative_int("3") == 3


def test_the_long_message_scenario_does_not_fit_without_scrolling():
    pan, _ = ubt.PANEL_SCENARIOS["long-message"]
    assert len(pan["message"]) > 2000 and [b["button_id"] for b in pan["buttons"]] == ["long:ok", "long:cancel"]


@pytest.mark.parametrize("value", ["nan", "inf", "-inf", "0", "-1"])
def test_an_interval_that_is_not_a_finite_positive_number_is_refused(value):
    # nan passes "> 0" by failing every comparison, and as an interval it does not wait at all.
    with pytest.raises(argparse.ArgumentTypeError, match="greater than 0"):
        ubt._positive_float(value)

    assert ubt._positive_float("0.5") == 0.5

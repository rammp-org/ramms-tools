"""A panel sent again must not disturb the operator: the tool's resend steps and --repeat send it so.

What the UI does with it (nothing, for the same panel) is RammsUI's; these check that the tool sends
the same panel, as different JSON text every other time, and stops when the step ends.
"""

from __future__ import annotations

import argparse
import json
import threading
import time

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


def test_the_long_message_scenario_does_not_fit_without_scrolling():
    pan, _ = ubt.PANEL_SCENARIOS["long-message"]
    assert len(pan["message"]) > 2000 and [b["button_id"] for b in pan["buttons"]] == ["long:ok", "long:cancel"]

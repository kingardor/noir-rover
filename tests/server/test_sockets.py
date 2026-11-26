"""The state route, driving over /ws/events, the raw pad route, a typed turn's events, and the
video socket's one-frame slot."""

from __future__ import annotations

import asyncio
import json
import struct
import time

import pytest

from src import server
from src.contracts import Box, FaceSeen
from tests.server.conftest import jpeg, recv_until, sync, wait_for

WS = "ws://127.0.0.1:8012"
ORIGIN = {"origin": "http://127.0.0.1:8012"}


def test_index_and_assets_revalidate(client):
    r = client.get("/")
    assert r.status_code == 200 and r.headers["cache-control"] == "no-cache"
    for path in ("/style.css", "/js/app.js"):
        r = client.get(path)
        assert r.status_code == 200 and r.headers["cache-control"] == "no-cache", path


def test_new_socket_receives_faces_already_in_view(client, noir, monkeypatch):
    box = Box("Alice", 0.3, 0.1, 0.6, 0.4, "person")
    face = FaceSeen("Alice", 0.9, box, time.time())
    monkeypatch.setattr(noir.eyes, "recent_faces", lambda: [face])
    with client.websocket_connect(WS + "/ws/events", headers=ORIGIN) as ws:
        hello = ws.receive_json()
        assert hello["type"] == "hello"
        assert hello["state"]["faces"] == [face.to_dict()]


def test_state_has_the_documented_shape(client, noir):
    d = client.get("/api/state").json()
    assert set(d) == {"robot", "link", "sensors", "motion", "voice", "missions", "faces", "model", "settings", "version"}
    assert d["robot"] == "sim" and d["link"]["kind"] == "sim"
    assert d["model"] == {"name": noir.brain.model, "ready": False}        # Ollama is "stopped"
    assert {"range_m", "battery_pct", "x", "y", "heading_deg"} <= set(d["sensors"])
    assert {"wheel", "latched", "blocked", "gear", "agency", "action", "asking"} <= set(d["motion"])
    assert set(d["missions"]) >= {"running", "available", "routes", "last_run"}
    assert d["voice"]["state"] in ("idle", "listening", "thinking", "speaking")
    assert d["settings"]["voices"] and d["version"]


def test_hello_then_drive_moves_and_stop_latches(client, noir):
    with client.websocket_connect(WS + "/ws/events", headers=ORIGIN) as ws:
        hello = json.loads(ws.receive_text())
        assert hello["type"] == "hello" and hello["state"]["robot"] == "sim"
        x0 = noir.robot.sensors().x
        for _ in range(5):
            ws.send_text(json.dumps({"type": "drive", "forward": 1.0, "right": 0.0, "turn_left": 0.0}))
            time.sleep(0.02)
        sync(ws)
        assert wait_for(lambda: noir.robot.sensors().x > x0 + 0.05), "he did not drive forward"
        assert noir.motion.state().wheel == "you"

        ws.send_text(json.dumps({"type": "stop"}))
        recv_until(ws, lambda e: e["type"] == "motion" and e["state"]["latched"])
        assert wait_for(lambda: noir.robot.sensors().speed == 0.0)
        x1 = noir.robot.sensors().x
        ws.send_text(json.dumps({"type": "drive", "forward": 1.0, "right": 0.0, "turn_left": 0.0}))
        sync(ws, "latched")
        time.sleep(0.05)
        assert noir.robot.sensors().x == pytest.approx(x1, abs=1e-3), "a latched stop must hold"

        assert client.post("/api/release").json() == {"ok": True}
        assert not noir.motion.state().latched
        for _ in range(5):
            ws.send_text(json.dumps({"type": "drive", "forward": 1.0, "right": 0.0, "turn_left": 0.0}))
            time.sleep(0.02)
        sync(ws, "released")
        assert wait_for(lambda: noir.robot.sensors().x > x1 + 0.05), "release must let him drive again"


def test_gear_and_ping(client, noir):
    with client.websocket_connect(WS + "/ws/events", headers=ORIGIN) as ws:
        json.loads(ws.receive_text())
        ws.send_text(json.dumps({"type": "gear", "gear": "fine"}))
        recv_until(ws, lambda e: e["type"] == "motion" and e["state"]["gear"] == "fine")
        assert noir.settings.gear == "fine"
        ws.send_text(json.dumps({"type": "ping", "t": 12.5}))
        assert recv_until(ws, lambda e: e["type"] == "pong")[-1] == {"type": "pong", "t": 12.5}
        ws.send_text("not json")                         # ignored, the socket stays up
        sync(ws, "after junk")


def test_stop_route_latches_and_release_unlatches(client, noir):
    assert client.post("/api/stop").json() == {"ok": True}
    assert noir.motion.state().latched
    assert client.post("/api/release").json() == {"ok": True}
    assert not noir.motion.state().latched


def test_raw_pad_route_drives_and_respects_stop(client, noir):
    x0 = noir.robot.sensors().x
    for _ in range(3):
        r = client.post("/robot/move", json={"x": 0.0, "y": 0.2, "rotate": 0.0, "duration_ms": 400})
        assert r.status_code == 200 and r.json() == {"ok": True}
    assert wait_for(lambda: noir.robot.sensors().x > x0 + 0.02)

    h0 = noir.robot.sensors().heading_deg
    client.post("/robot/move", json={"x": 0.0, "y": 0.0, "rotate": 2.0, "duration_ms": 400})
    assert wait_for(lambda: noir.robot.sensors().heading_deg > h0 + 1.0), "positive rotate turns left"

    assert client.post("/robot/stop").json() == {"ok": True}
    assert not noir.motion.state().latched               # /robot/stop does not latch
    client.post("/api/stop")
    r = client.post("/robot/move", json={"x": 0, "y": 0.2, "rotate": 0, "duration_ms": 400})
    assert r.status_code == 409 and r.json()["ok"] is False and "Release" in r.json()["why"]

    bad = client.post("/robot/move", json={"x": "fast", "y": 0, "rotate": 0, "duration_ms": 400})
    assert bad.status_code == 400 and bad.json()["ok"] is False
    junk = client.post("/robot/move", content=b"{nope")
    assert junk.status_code == 400 and "why" in junk.json()


def test_typed_message_gives_turn_events_in_order(client, noir, scripted):
    scripted.plan = [[]]
    scripted.mood = ["dry"]
    scripted.speak = [{"mood": "dry", "say": "Still here."}]
    with client.websocket_connect(WS + "/ws/events", headers=ORIGIN) as ws:
        json.loads(ws.receive_text())
        r = client.post("/api/say", json={"text": "Are you there?"})
        assert r.status_code == 200 and r.json()["ok"] is True
        turn_id = r.json()["id"]
        seen = recv_until(ws, lambda e: e["type"] == "turn.end" and e["id"] == turn_id)
    mine = [e for e in seen if e["type"].startswith("turn.") and e["id"] == turn_id]
    kinds = [e["type"] for e in mine]
    assert kinds[0] == "turn.start" and kinds[-1] == "turn.end"
    assert "turn.step" in kinds and kinds.index("turn.say") < kinds.index("turn.end")
    assert mine[0]["text"] == "Are you there?" and mine[0]["source"] == "typed"
    say = next(e for e in mine if e["type"] == "turn.say")
    assert say["text"] and say["mood"]
    for e in mine:
        if e["type"] == "turn.step":
            assert set(e["step"]) == {"key", "kind", "label", "detail", "status", "ms"}

    rows = client.get("/api/turns").json()
    assert rows[0]["id"] == turn_id and set(rows[0]) == {"id", "ts", "text", "say", "mood", "total_ms"}
    rec = client.get(f"/api/turns/{turn_id}").json()
    assert {"id", "ts", "text", "source", "say", "mood", "steps", "checks", "look", "first_sound_ms",
            "total_ms"} <= set(rec)
    assert client.get("/api/turns/nope").status_code == 404
    assert client.post("/api/say", json={"text": "  "}).status_code == 400
    assert client.post("/api/turns/reset").json() == {"ok": True}


def test_video_sends_the_newest_frame_not_a_backlog(client, noir, monkeypatch):
    """While one frame is going out, five more arrive: only the last of them follows."""
    real = server.send_frame
    sent: list[bytes] = []

    async def slow_first(ws, frame):
        if not sent:
            sent.append(frame.jpeg)
            await asyncio.sleep(0.4)                    # a slow browser
        await real(ws, frame)

    monkeypatch.setattr(server, "send_frame", slow_first)
    frames = [jpeg((i * 40, 0, 0)) for i in range(7)]
    with client.websocket_connect(WS + "/ws/video", headers=ORIGIN) as ws:
        time.sleep(0.05)
        noir.robot.push_frame(frames[0])
        time.sleep(0.15)                                 # frame 0 is on its way out
        for f in frames[1:6]:
            noir.robot.push_frame(f)
        first = ws.receive_bytes()
        second = ws.receive_bytes()
        noir.robot.push_frame(frames[6])
        third = ws.receive_bytes()
    assert first[8:] == frames[0]
    assert second[8:] == frames[5], "the frames in between must have been replaced, not queued"
    assert third[8:] == frames[6]
    ts = struct.unpack(">d", third[:8])[0]
    assert abs(ts - time.time()) < 5


def test_video_starts_with_the_current_frame(client, noir):
    noir.robot.push_frame(jpeg((0, 90, 0)))
    with client.websocket_connect(WS + "/ws/video", headers=ORIGIN) as ws:
        msg = ws.receive_bytes()
    assert msg[8:10] == b"\xff\xd8"


def test_audio_sockets_isolate_and_release_capture(client, noir, monkeypatch):
    from contextlib import ExitStack

    core = noir.core
    captured = []
    monkeypatch.setattr(core.listener, "feed", lambda pcm: captured.append(pcm))
    # The real listener handles the buttons; only the PCM contents are recorded here.
    path = WS + "/ws/audio"
    with ExitStack() as outer:
        a = outer.enter_context(client.websocket_connect(path, headers=ORIGIN))
        a.send_json({"type": "ptt", "down": True})
        a.send_bytes(b"a-start")
        assert wait_for(lambda: captured == [b"a-start"])
        with client.websocket_connect(path, headers=ORIGIN) as b:
            b.send_bytes(b"b-passive")
            b.send_json({"type": "ptt", "down": False})
            b.send_json({"type": "ptt", "down": True})
            b.send_bytes(b"b-active")
            assert wait_for(lambda: b"b-active" in captured)
            assert core._ptt and core.listener._ptt
            a.send_bytes(b"a-passive")
            a.send_json({"type": "ptt", "down": False})
            # Closing a non-owner halfway through B's push cannot end or submit it.
            outer.close()
            b.send_bytes(b"b-still-active")
            assert wait_for(lambda: b"b-still-active" in captured)
            assert core._ptt and core.listener._ptt
        assert wait_for(lambda: not core._ptt)
        assert not core.listener._ptt
    assert captured == [b"a-start", b"b-active", b"b-still-active"]


def test_departed_mic_discards_partial_sample_and_other_tab_can_claim(client, noir):
    path = WS + "/ws/audio"
    with client.websocket_connect(path, headers=ORIGIN) as standby:
        with client.websocket_connect(path, headers=ORIGIN) as active:
            active.send_json({"type": "ptt", "down": True})
            active.send_bytes(b"abc")
            assert wait_for(lambda: noir.core.listener._leftover == b"abc")
        assert wait_for(lambda: noir.core.listener._leftover == b"")
        standby.send_bytes(b"z")
        assert wait_for(lambda: noir.core.listener._leftover == b"z")

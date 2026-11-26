"""Every screen's routes return the documented shape, for an empty store and for one with data."""

from __future__ import annotations

import json
import time

import pytest

from fastapi.testclient import TestClient

from src import server
from src.contracts import Scene, Sensors
from tests.server.conftest import HERE, LOCAL, jpeg, wait_for

THING = {"id", "kind", "label", "first_seen", "last_seen", "count", "place", "frame_id"}
SIGHTING = {"id", "ts", "kind", "label", "caption", "frame_id", "place", "x", "y", "score"}
PERSON = {"id", "name", "known", "first_seen", "last_seen", "count", "photos", "best_match", "frame_id"}
CHECK = {"key", "title", "state", "detail", "reading", "actions"}


def refused(r, status):
    assert r.status_code == status, r.text
    body = r.json()
    assert body["ok"] is False and isinstance(body["why"], str) and body["why"]
    assert "Traceback" not in r.text
    return body


def put_mug(noir) -> int:
    """One look that saw a mug, the way the eyes store it."""
    s = Sensors(odom_ok=True, x=0.5, y=0.2, ts=time.time())
    frame_id, new = noir.store.remember_look(jpeg((200, 200, 200)), Scene(caption="A mug on the floor.",
                                                                           objects=["mug"]), s)
    assert new
    return frame_id


# ── Memory ──────────────────────────────────────────────────────────────────

def test_memory_empty(client):
    assert client.get("/api/memory/things").json() == []
    g = client.get("/api/memory/graph?range=week").json()
    assert set(g) == {"nodes", "edges", "counts"} and g["nodes"] == [] and g["edges"] == []
    assert set(g["counts"]) == {"sightings", "things", "people", "since"}
    assert client.get("/api/memory/search?q=mug").json() == {"hits": [], "answer": None}
    refused(client.get("/api/memory/things/999"), 404)
    refused(client.post("/api/memory/things/999/forget"), 404)
    refused(client.get("/api/frames/999.jpg"), 404)
    refused(client.get("/api/frames/abc.jpg"), 404)


def test_memory_with_a_thing(client, noir):
    frame_id = put_mug(noir)
    things = client.get("/api/memory/things?range=all&kinds=thing").json()
    assert len(things) == 1 and set(things[0]) == THING and things[0]["label"] == "mug"
    assert client.get("/api/memory/things?kinds=event").json() == []
    tid = things[0]["id"]
    g = client.get("/api/memory/graph").json()
    assert [n["label"] for n in g["nodes"]] == ["mug"] and g["counts"]["things"] == 1
    d = client.get(f"/api/memory/things/{tid}").json()
    assert set(d) == {"thing", "sightings", "connections", "note"}
    assert set(d["sightings"][0]) == SIGHTING
    hits = client.get("/api/memory/search?q=mug").json()
    assert hits["hits"] and set(hits["hits"][0]) == SIGHTING and hits["answer"].startswith("Mug")

    pic = client.get(f"/api/frames/{frame_id}.jpg")
    assert pic.status_code == 200 and pic.headers["content-type"] == "image/jpeg" and pic.content[:2] == b"\xff\xd8"
    crop = client.get(f"/api/frames/{frame_id}.jpg?crop=0,0,0.5,0.5")
    assert crop.status_code == 200 and crop.content != pic.content
    refused(client.get(f"/api/frames/{frame_id}.jpg?crop=1,2"), 400)

    assert client.post(f"/api/memory/things/{tid}/forget").json() == {"ok": True}
    assert client.get("/api/memory/things").json() == []


# ── Casebook ────────────────────────────────────────────────────────────────

def test_diary_empty(client):
    assert client.get("/api/diary/days").json() == []
    d = client.get("/api/diary?date=2026-01-02").json()
    assert d["empty"] is True and d["date"] == "2026-01-02" and d["line"]
    assert set(d["stats"]) == {"distance_m", "awake_s", "people", "new_things", "conversations", "battery_used"}
    assert d["timeline"] == []
    written = client.post("/api/diary/write", json={"date": "2026-01-02"}).json()
    assert written["empty"] is True and written["line"]
    refused(client.post("/api/diary/listen", json={"date": "2026-01-02"}), 409)
    refused(client.get("/api/diary?date=yesterday"), 400)


def test_diary_with_a_day(client, noir):
    noir.store.record_event("Alice came in.")
    put_mug(noir)
    days = client.get("/api/diary/days").json()
    assert len(days) == 1 and set(days[0]) == {"date", "distance_m", "new_things", "people", "has_entry"}
    date = days[0]["date"]
    assert days[0]["has_entry"] is False
    entry = client.post("/api/diary/write", json={"date": date}).json()
    assert {"date", "title", "paragraphs", "cites", "stats", "timeline", "written_at", "dropped",
            "fallback"} <= set(entry)
    assert entry["paragraphs"] and {"text", "cites", "sentences"} <= set(entry["paragraphs"][0])
    assert all({"n", "frame_id", "label", "ts"} <= set(c) for c in entry["cites"])
    assert all({"ts", "text", "cite"} <= set(t) for t in entry["timeline"])
    assert client.get(f"/api/diary?date={date}").json()["title"] == entry["title"]
    assert client.get("/api/diary/days").json()[0]["has_entry"] is True
    assert client.post("/api/diary/listen", json={"date": date}).json() == {"ok": True}


# ── People ──────────────────────────────────────────────────────────────────

def test_people_empty(client, noir):
    d = client.get("/api/people").json()
    assert d == {"people": [], "recent": [], "threshold": noir.settings.face_threshold, "greet": True}
    body = refused(client.post("/api/people/introduce", json={"name": "Alice"}), 409)
    assert "face" in body["why"]
    refused(client.post("/api/people/introduce", json={"name": ""}), 400)
    refused(client.post("/api/people/7/name", json={"name": "Bob"}), 404)
    refused(client.post("/api/people/7/forget"), 404)


def test_people_introduce_name_and_forget(make_noir):
    noir = make_noir(camera="render")
    with TestClient(server.create_app(noir), base_url=LOCAL, client=HERE) as client:
        noir.robot.add_person("Alice", 2.0, 1.2)         # a metre in front of the dock
        assert wait_for(lambda: (frame := noir.robot.frame()) and noir.robot.people_in(frame.jpeg))
        r = client.post("/api/people/introduce", json={"name": "Alice"})
        assert r.status_code == 200, r.text
        out = r.json()
        assert out["ok"] is True and out["captured"] == 1 and out["wanted"] >= 1 and out["person"]["name"] == "Alice"
        assert wait_for(lambda: client.get("/api/people").json()["recent"], timeout=3.0)
        d = client.get("/api/people").json()
        alice = next(p for p in d["people"] if p["name"] == "Alice")
        assert PERSON <= set(alice) and "photo_ids" in alice and alice["known"] is True
        assert {"name", "person_id", "ts", "place", "match", "frame_id"} <= set(d["recent"][0])
        renamed = client.post(f"/api/people/{alice['id']}/name", json={"name": "Alicia"}).json()
        assert renamed["ok"] is True and renamed["person"]["name"] == "Alicia"
        noir.robot.remove_person("Alice")
        assert client.post(f"/api/people/{alice['id']}/forget").json() == {"ok": True}
        assert all(p["id"] != alice["id"] for p in client.get("/api/people").json()["people"])


# ── Missions ────────────────────────────────────────────────────────────────

def test_missions_shape_start_and_stop(client, noir):
    m = client.get("/api/missions").json()
    assert set(m) == {"running", "available", "routes", "last_run"} and m["running"] == []
    assert {a["name"] for a in m["available"]} >= {"follow", "patrol", "look_around", "sentry", "detective",
                                                    "hide_and_seek"}
    assert all({"name", "title", "about", "new", "params"} <= set(a) for a in m["available"])
    assert m["routes"] and set(m["routes"][0]) == {"name", "saved"}

    assert client.post("/api/missions/sentry/start", json={"after_min": 0}).json() == {"ok": True}
    running = client.get("/api/missions").json()["running"]
    assert running and set(running[0]) == {"name", "since", "status", "params"}
    assert client.post("/api/missions/sentry/stop").json() == {"ok": True}
    assert wait_for(lambda: client.get("/api/missions").json()["running"] == [])

    refused(client.post("/api/missions/juggling/start"), 409)
    client.post("/api/stop")
    assert "Release" in refused(client.post("/api/missions/look_around/start"), 409)["why"]
    client.post("/api/release")


def test_routes_record_and_home(client, noir):
    refused(client.post("/api/routes/record", json={"name": "Hall loop"}), 409)     # not driven yet
    for _ in range(12):
        client.post("/robot/move", json={"x": 0, "y": 0.25, "rotate": 0, "duration_ms": 400})
        time.sleep(0.01)
    assert wait_for(lambda: noir.robot.sensors().x > 0.3)
    assert client.post("/api/routes/record", json={"name": "Hall loop"}).json()["ok"] is True
    assert "Hall loop" in [r["name"] for r in client.get("/api/missions").json()["routes"]]
    refused(client.post("/api/routes/record", json={}), 400)
    assert client.post("/api/home").json() == {"ok": True}
    client.post("/api/missions/go_home/stop")


# ── Settings, Setup, Lab ────────────────────────────────────────────────────

def test_settings_read_and_patch(client, noir):
    s = client.get("/api/settings").json()
    assert {"voice", "volume", "wake_word", "persona", "top_speed", "stop_distance", "agency", "greet",
            "face_threshold", "turn_sign", "camera", "voices"} <= set(s)
    r = client.post("/api/settings", json={"top_speed": 0.5, "agency": "never", "volume": "loud", "bogus": 1})
    out = r.json()
    assert r.status_code == 200 and set(out["changed"]) == {"top_speed", "agency"}
    assert out["top_speed"] == 0.5 and noir.motion.state().agency == "never"
    assert json.loads(noir.settings.path.read_text())["agency"] == "never"     # saved
    refused(client.post("/api/settings", content=b"[1, 2]"), 400)


def test_setup_with_ollama_stopped(client):
    d = client.get("/api/setup").json()
    assert set(d) == {"computer", "robot", "ready"} and d["ready"] is False
    keys = [c["key"] for c in d["computer"]]
    assert keys == ["model", "embed", "vad", "faces"]
    for c in d["computer"] + d["robot"]:
        assert set(c) == CHECK and c["state"] in ("ready", "attention", "waiting") and c["detail"]
    model = d["computer"][0]
    assert model["state"] == "attention" and "ollama" in model["detail"].lower()
    assert model["actions"] == [{"id": "retry", "label": "Try again"}]
    assert d["robot"] == [{"key": "sim", "title": "Simulator", "state": "ready",
                           "detail": "The simulator is running. Nothing real will move.",
                           "reading": "simulator", "actions": []}]


def test_setup_says_what_to_pull(client, noir, monkeypatch):
    monkeypatch.setattr(noir, "_ollama_models", lambda: {"some-other-model:latest"})
    d = client.get("/api/setup").json()
    model, embed = d["computer"][0], d["computer"][1]
    assert f"ollama pull {noir.brain.model}" in model["detail"]
    assert f"ollama pull {noir.brain.embed_model}" in embed["detail"]
    monkeypatch.setattr(noir, "_ollama_models", lambda: {f"{noir.brain.model}:latest", noir.brain.embed_model})
    monkeypatch.setattr(noir.brain, "ready", True)
    d = client.get("/api/setup").json()
    assert [c["state"] for c in d["computer"][:2]] == ["ready", "ready"]


def test_setup_actions(client, noir):
    assert client.post("/api/setup/retry").json() == {"ok": True}
    assert client.post("/api/setup/reconnect").json()["ok"] is True
    body = refused(client.post("/api/setup/speaker_test"), 409)          # no browser playing sound
    assert "speaker" in body["why"].lower()
    refused(client.post("/api/setup/turn_answer", json={"went": "up"}), 400)
    refused(client.post("/api/setup/dance"), 404)


def test_turn_check_turns_left_and_right_flips_the_signs(client, noir):
    noir.robot.turn_sign, noir.robot.turn_checked = 1.0, False      # as the Scout carries them
    h0 = noir.robot.sensors().heading_deg
    r = client.post("/api/setup/turn_check")
    assert r.status_code == 200, r.text
    assert r.json()["ok"] is True and r.json()["unit"] == "deg"
    assert noir.robot.sensors().heading_deg == pytest.approx(h0 + 30, abs=3)

    out = client.post("/api/setup/turn_answer", json={"went": "right"}).json()
    assert out == {"ok": True, "turn_sign": -1, "roll_sign": -1, "turn_checked": True}
    assert noir.robot.turn_sign == -1.0 and noir.robot.turn_checked is True
    saved = json.loads(noir.settings.path.read_text())
    assert saved["turn_sign"] == -1 and saved["roll_sign"] == -1 and saved["turn_checked"] is True

    out = client.post("/api/setup/turn_answer", json={"went": "left"}).json()
    assert out["turn_sign"] == -1 and out["turn_checked"] is True        # left: nothing flips

    client.post("/api/stop")
    assert "Release" in refused(client.post("/api/setup/turn_check"), 409)["why"]


def test_lab_without_and_with_a_scorecard(client, tmp_path, monkeypatch):
    monkeypatch.setattr(server, "ROOT", tmp_path)
    d = client.get("/api/lab").json()
    assert set(d) == {"eyes", "sensors", "scorecard"}
    assert {"camera_age_ms", "change_check_ms", "caption_ms", "skipped_pct", "search_ms"} <= set(d["eyes"])
    assert d["scorecard"] == {"driving": None, "conversation": None, "memory": None, "speech": None}
    assert "battery_pct" in d["sensors"]
    body = refused(client.post("/api/evals/run"), 404)
    assert "evals" in body["why"]

    (tmp_path / "evals" / "results").mkdir(parents=True)
    (tmp_path / "evals" / "results" / "latest.json").write_text(json.dumps(
        {"when": 1.0, "driving": {"score": 9, "of": 10}, "memory": "broken"}))
    card = client.get("/api/lab").json()["scorecard"]
    assert card["driving"] == {"score": 9, "of": 10, "when": 1.0} and card["memory"] is None


# ── The simulator's controls ────────────────────────────────────────────────

def test_sim_controls(client, noir):
    assert client.post("/api/sim/obstacle", json={"ahead_m": 0.2}).json() == {"ok": True}
    assert wait_for(lambda: (noir.robot.sensors().range_m or 9) < 0.35)
    assert client.post("/api/sim/clear").json() == {"ok": True}
    assert client.post("/api/sim/drain", json={"to_pct": 40}).json() == {"ok": True}
    assert noir.robot.sensors().battery_pct == pytest.approx(40, abs=1)
    assert client.post("/api/sim/room", json={"name": "hallway"}).json()["ok"] is True
    refused(client.post("/api/sim/room", json={"name": "attic"}), 400)
    assert client.post("/api/sim/drop_link", json={"seconds": 1}).json() == {"ok": True}
    assert client.post("/api/sim/person", json={"name": "Bob", "x": 2.0, "y": 1.0}).json() == {"ok": True}
    assert client.post("/api/sim/person", json={"name": "Bob", "remove": True}).json() == {"ok": True}
    assert client.post("/api/sim/reset").json() == {"ok": True}
    refused(client.post("/api/sim/obstacle", json={"ahead_m": "near"}), 400)
    refused(client.post("/api/sim/fly"), 404)


def test_sim_controls_refused_on_a_real_robot(client, noir, monkeypatch):
    monkeypatch.setattr(noir, "kind", "scout")
    refused(client.post("/api/sim/reset"), 404)


def test_unknown_address_is_a_plain_404(client):
    body = refused(client.get("/api/nothing-here"), 404)
    assert body["why"] == "There's nothing at that address."

"""The missions on the simulator, through the real arbiter, eyes and memory."""

from __future__ import annotations

import math
import time

import pytest

from src import missions as missions_mod
from src.contracts import Sensors
from src.missions import CATALOGUE, Manager

from .conftest import ended, running, short_route, wait_until


def pose(rig) -> dict:
    return rig["sim"].world()["pose"]


def heading(rig) -> float:
    """World heading, degrees counter-clockwise from +x (the hallway spot faces 0)."""
    return rig["sim"].world()["pose"]["heading_deg"]


def turned(a: float, b: float) -> float:
    return (b - a + 180) % 360 - 180


def distance_to(rig, x: float, y: float) -> float:
    p = pose(rig)
    return math.hypot(p["x"] - x, p["y"] - y)


# ── The shape the app and the UI read ─────────────────────────────────────────────────────

def test_state_has_the_api_shape(rig):
    st = rig["mgr"].state()
    assert set(st) == {"running", "available", "routes", "last_run"}
    names = [a["name"] for a in st["available"]]
    assert names == list(CATALOGUE)
    for a in st["available"]:
        assert set(a) == {"name", "title", "about", "new", "params"}
    new = {a["name"] for a in st["available"] if a["new"]}
    assert new == {"sentry", "detective", "hide_and_seek"}
    patrol = next(a for a in st["available"] if a["name"] == "patrol")
    assert patrol["params"]["route"] == "Evening round"
    assert st["routes"][0]["name"] == "Evening round" and st["routes"][0]["saved"]
    assert st["last_run"] is None


def test_unknown_mission_and_latched_stop_are_refused(rig):
    r = rig["mgr"].start("dance")
    assert not r["ok"] and r["why"]
    rig["arb"].stop()
    r = rig["mgr"].start("look_around")
    assert not r["ok"] and "Stop" in r["why"]


def test_every_change_is_published(rig):
    rig["mgr"].start("look_around", frames=4)
    ended(rig, "look_around")
    events = rig["bus"].of("mission")
    assert len(events) >= 3
    assert any(e["state"]["running"] for e in events)
    assert events[-1]["state"]["running"] == [] and events[-1]["ended"]["name"] == "look_around"


# ── follow ────────────────────────────────────────────────────────────────────────────────

def test_follow_refuses_a_name_it_does_not_know(rig):
    r = rig["mgr"].start("follow", person="Bob")
    assert not r["ok"] and "Bob" in r["why"]
    assert running(rig["mgr"]) == []


@pytest.mark.parametrize("side_y, turns_left", [(1.0, False), (2.0, True)])
def test_follow_turns_towards_the_face(rig, side_y, turns_left):
    sim = rig["sim"]
    sim.set_room("hallway")                             # x 4.6, facing +x along the hallway
    sim.add_person("Alice", 6.2, side_y)                # y 1.0 is on his right, 2.0 on his left
    assert rig["mgr"].start("follow", person="Alice")["ok"]
    assert wait_until(lambda: abs(heading(rig)) > 5)
    assert (heading(rig) > 0) == turns_left
    rig["mgr"].stop("follow")


def test_follow_closes_the_distance(rig):
    sim = rig["sim"]
    sim.set_room("hallway")
    sim.add_person("Alice", 6.6, 1.5)                   # 2 m ahead: her face looks small
    assert rig["mgr"].start("follow", person="Alice", distance_m=0.8)["ok"]
    assert wait_until(lambda: distance_to(rig, 6.6, 1.5) < 1.2, timeout=3.0)
    assert sim.sensors().range_m >= rig["arb"].limits.stop_distance - 0.01


def test_follow_opens_the_distance(rig):
    sim = rig["sim"]
    sim.set_room("hallway")
    sim.add_person("Alice", 5.1, 1.5)                   # 0.5 m ahead: too close
    assert rig["mgr"].start("follow")["ok"]             # nobody named: the biggest face
    assert wait_until(lambda: distance_to(rig, 5.1, 1.5) > 0.7, timeout=3.0)


def test_follow_ends_on_stop(rig):
    sim = rig["sim"]
    sim.set_room("hallway")
    sim.add_person("Alice", 6.6, 1.5)
    rig["mgr"].start("follow", person="Alice")
    assert wait_until(lambda: sim.sensors().speed > 0)
    rig["arb"].stop()
    ended(rig, "follow", timeout=1.0)
    assert wait_until(lambda: sim.sensors().speed == 0.0)


def test_follow_searches_then_gives_up_and_says_so(rig, monkeypatch):
    monkeypatch.setattr(missions_mod, "FOLLOW_GIVE_UP_S", 12.0)
    rig["sim"].set_room("hallway")                      # nobody here
    assert rig["mgr"].start("follow", person="Alice")["ok"]
    assert wait_until(lambda: "Looking" in (rig["mgr"].state()["running"] or [{}])[0].get("status", ""))
    info = ended(rig, "follow", timeout=3.0)
    assert abs(heading(rig)) > 10                       # it turned while searching
    assert rig["speaker"].lines[-1] == "I lost Alice, so I stopped following."
    assert info["why"] == "I lost Alice, so I stopped following."


def test_follow_finds_someone_by_searching(rig):
    sim = rig["sim"]
    sim.set_room("hallway")
    sim.turn_precise(90)                                # facing a hallway wall, Alice out of view
    sim.add_person("Alice", 6.0, 1.5)
    assert rig["sim"].visible_people() == []
    rig["mgr"].start("follow", person="Alice")
    assert wait_until(lambda: rig["sim"].visible_people() != [], timeout=3.0)
    rig["mgr"].stop()


# ── patrol and detective ──────────────────────────────────────────────────────────────────

def test_patrol_refuses_an_unknown_route(rig):
    r = rig["mgr"].start("patrol", route="Morning round")
    assert not r["ok"] and "Morning round" in r["why"]


def test_patrol_takes_notes_and_keeps_the_last_run(rig):
    route = short_route(rig["sim"])
    assert rig["mgr"].start("patrol", route=route)["ok"]
    info = ended(rig, "patrol", timeout=3.0)
    assert info["why"] == "Finished"
    last = rig["mgr"].state()["last_run"]
    assert last["name"] == "patrol" and last["route"] == route
    assert last["distance_m"] > 2.0 and len(last["trail"]) >= 5 and last["seconds"] > 10
    assert last["notes"] and all({"n", "x", "y", "ts", "place", "text"} <= set(n) for n in last["notes"])
    assert rig["speaker"].lines == []                   # a patrol is quiet


def test_detective_says_what_it_sees_and_records_it(rig):
    route = short_route(rig["sim"], "Study line")
    assert rig["mgr"].start("detective", route=route)["ok"]
    ended(rig, "detective", timeout=3.0)
    lines = rig["speaker"].lines
    assert lines and all(line.endswith(".") for line in lines)
    events = {t["label"].lower() for t in rig["store"].things(kinds=["event"])}
    assert {line.lower().rstrip(".") for line in lines} <= events   # shown as sentences, no full stop
    assert rig["mgr"].state()["last_run"]["name"] == "detective"


# ── look around ───────────────────────────────────────────────────────────────────────────

def test_look_around_ends_where_it_started_and_speaks_once(rig):
    rig["sim"].set_room("study")
    start = heading(rig)
    assert rig["mgr"].start("look_around", frames=8)["ok"]
    info = ended(rig, "look_around", timeout=3.0)
    assert turned(start, heading(rig)) == pytest.approx(0, abs=0.5)
    assert len(rig["speaker"].lines) == 1
    line = rig["speaker"].lines[0]
    assert line.startswith("I saw ") and "a mug" in line and "a desk chair" in line
    assert info["why"] == line
    assert len(rig["mgr"].state()["last_run"]["notes"]) == 8


def test_look_around_without_a_speaker_shows_the_line(rig):
    rig["mgr"].speaker = None
    rig["mgr"].start("look_around", frames=4)
    ended(rig, "look_around")
    notices = [e["text"] for e in rig["bus"].of("notice")]
    assert any(t.startswith("I saw ") for t in notices)


# ── go home and the battery ───────────────────────────────────────────────────────────────

def test_go_home_reaches_the_dock(rig):
    rig["sim"].set_room("hallway")
    assert rig["mgr"].start("go_home")["ok"]
    info = ended(rig, "go_home", timeout=3.0)
    assert info["why"] == "I'm on the dock."
    assert rig["sim"].dock_bearing()[0] <= missions_mod.HOME_REACH_M
    assert wait_until(lambda: rig["sim"].sensors().charging)


def test_go_home_is_refused_on_a_robot_without_a_dock_bearing(rig):
    from tests.body.conftest import RecordingRobot

    mgr = Manager(RecordingRobot(), rig["arb"], rig["eyes"], rig["store"], None, rig["bus"])
    assert mgr.start("go_home") == {"ok": False, "why": "I can't find the dock on this robot yet."}


def test_low_battery_reports_when_homing_is_unavailable(rig):
    mgr = rig["mgr"]
    mgr.robot.dock_bearing = None
    assert not mgr.check_battery(Sensors(battery_pct=10))
    assert rig["speaker"].lines == ["Low battery. I can't find the dock on this robot yet."]


def test_low_battery_sends_him_home_once_per_discharge(rig):
    mgr = rig["mgr"]
    rig["sim"].set_room("study")
    low = Sensors(battery_pct=11.0, charging=False)
    assert mgr.check_battery(Sensors(battery_pct=40.0)) is False
    assert mgr.check_battery(low) is True
    assert rig["speaker"].lines[0] == "Low battery. I'm going home."
    assert "go_home" in running(mgr)
    assert mgr.check_battery(low) is False
    assert mgr.check_battery(Sensors(battery_pct=9.0)) is False
    ended(rig, "go_home", timeout=3.0)
    assert rig["speaker"].lines.count("Low battery. I'm going home.") == 1
    mgr.check_battery(Sensors(battery_pct=50.0, charging=True))     # charged: the next one counts
    assert mgr.check_battery(low) is True


# ── sentry ────────────────────────────────────────────────────────────────────────────────

def test_sentry_notices_a_new_thing_and_a_stranger_then_stands_down(rig, monkeypatch):
    posts = []
    import httpx

    monkeypatch.setattr(httpx, "post", lambda url, json=None, timeout=None: posts.append((url, json)))
    rig["settings"]["notify_url"] = "http://localhost:9/notify"
    sim, mgr = rig["sim"], rig["mgr"]
    sim.set_room("study")                               # facing the chair and the mug
    assert mgr.start("sentry", after_min=0.1)["ok"]
    assert wait_until(lambda: mgr.state()["running"] and mgr.state()["running"][0]["status"] == "Armed")

    sim.place_obstacle(0.4)                             # a box appears in front of him
    assert wait_until(lambda: any("box" in e["text"] for e in rig["bus"].of("notice") if e["level"] == "warn"))

    sim.add_person("Stranger 1", 1.9, 1.2)              # someone he doesn't know, in view
    assert wait_until(lambda: any("don't know" in e["text"] for e in rig["bus"].of("notice")
                                  if e["level"] == "warn"))
    events = [t["label"] for t in rig["store"].things(kinds=["event"])]
    assert any("box" in e for e in events) and any("don't know" in e for e in events)
    assert wait_until(lambda: len(posts) >= 2)
    assert posts[0][0] == "http://localhost:9/notify" and posts[0][1]["send_to"] == "phone"

    sim.remove_person("Stranger 1")
    sim.add_person("Alice", 1.9, 1.0)                   # she's back
    info = ended(rig, "sentry", timeout=3.0)
    assert info["why"] == "Stood down"
    line = rig["speaker"].lines[-1]
    assert line.startswith("Welcome back, Alice.") and "box" in line and "don't know" in line


def test_sentry_waits_while_someone_known_is_around(rig):
    sim, mgr = rig["sim"], rig["mgr"]
    sim.set_room("study")
    sim.add_person("Alice", 1.9, 1.2)
    mgr.start("sentry", after_min=0.25)
    time.sleep(0.4)                                     # 40 simulated seconds, past after_min
    assert mgr.state()["running"][0]["status"] != "Armed"
    mgr.stop("sentry")
    assert running(mgr) == []


def test_sentry_stays_armed_beside_a_moving_mission(rig):
    mgr = rig["mgr"]
    rig["sim"].set_room("study")
    mgr.start("sentry", after_min=20)
    mgr.start("look_around", frames=4)
    assert set(running(mgr)) == {"sentry", "look_around"}
    ended(rig, "look_around")
    assert running(mgr) == ["sentry"]


# ── hide and seek ─────────────────────────────────────────────────────────────────────────

def test_hide_and_seek_counts_then_finds_a_person(rig):
    sim = rig["sim"]
    sim.set_room("study")                               # x 2.5 facing -x
    sim.add_person("Alice", 3.5, 1.2)                   # behind him
    assert rig["mgr"].start("hide_and_seek", count=5)["ok"]
    info = ended(rig, "hide_and_seek", timeout=3.0)
    lines = rig["speaker"].lines
    assert lines[0] == "I'm counting to 5. Go and hide."
    assert lines[1:4] == ["3", "2", "1"]
    assert lines[-1] == "Found you, Alice." and info["why"] == "Found you, Alice."


def test_hide_and_seek_gives_up_when_nobody_is_there(rig, monkeypatch):
    monkeypatch.setattr(missions_mod, "SEEK_GIVE_UP_S", 40.0)
    rig["sim"].set_room("study")
    rig["mgr"].start("hide_and_seek", count=3)
    info = ended(rig, "hide_and_seek", timeout=3.0)
    assert rig["speaker"].lines[-1] == "I give up." and info["why"] == "I give up."
    assert rig["sim"].sensors().range_m is None or rig["sim"].sensors().range_m >= 0.29


# ── One at a time, and you come first ─────────────────────────────────────────────────────

def test_only_one_moving_mission_at_a_time(rig):
    sim, mgr = rig["sim"], rig["mgr"]
    sim.set_room("hallway")
    sim.add_person("Alice", 6.6, 1.5)
    mgr.start("follow", person="Alice")
    assert running(mgr) == ["follow"]
    mgr.start("look_around", frames=4)
    assert running(mgr) == ["look_around"]
    info = [e["ended"] for e in rig["bus"].of("mission") if e.get("ended")]
    assert info[0]["name"] == "follow"


def _take_the_wheel(rig, seconds: float = 0.03) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rig["arb"].drive("you", 0, 0, 0.5)
        time.sleep(0.002)


@pytest.mark.parametrize("name, params", [("look_around", {"frames": 8}), ("go_home", {}),
                                          ("hide_and_seek", {"count": 3}), ("patrol", {})])
def test_moving_missions_yield_to_you(rig, name, params):
    sim, mgr = rig["sim"], rig["mgr"]
    sim.set_room("hallway")
    assert mgr.start(name, **params)["ok"]
    assert wait_until(lambda: sim.sensors().speed > 0 or abs(sim.sensors().yaw_rate) > 0)
    _take_the_wheel(rig)
    info = ended(rig, name, timeout=2.0)
    assert "took the wheel" in info["why"]
    assert rig["arb"].state().wheel == "you"


def test_follow_yields_to_you_and_then_carries_on(rig):
    sim, mgr = rig["sim"], rig["mgr"]
    sim.set_room("hallway")
    sim.add_person("Alice", 6.2, 1.0)                   # on his right: follow turns right
    mgr.start("follow", person="Alice")
    assert wait_until(lambda: heading(rig) < -2)
    before = heading(rig)
    _take_the_wheel(rig, 0.02)                          # you turn him left for ~2 s
    assert turned(before, heading(rig)) > 20
    assert running(mgr) == ["follow"]
    assert wait_until(lambda: rig["arb"].state().wheel == "mission", timeout=1.0)   # after the yield
    mgr.stop()

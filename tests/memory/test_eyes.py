"""Eyes: fresh deliberate looks, the change gate, stale boxes, the face watcher."""

from __future__ import annotations

import threading

import pytest

from src.contracts import Box, Scene, Sensors
from src.eyes import GREET_AFTER_S, MOVING_LOOK_EVERY_S, Eyes
from src.faces import SimFaces
from src.memory import Store

from .conftest import Clock, FakeBus, FakeModel, FakeRobot, FakeSim, jpeg

ROOM = jpeg((90, 80, 70), size=(1280, 720), shapes=[("rect", (100, 400, 300, 600), (230, 230, 230))])
OTHER = jpeg((20, 30, 90), size=(1280, 720), shapes=[("circle", (700, 100, 1100, 500), (250, 200, 40))])
FACE_BOX = Box(label="Alice", x1=0.4, y1=0.2, x2=0.55, y2=0.45, kind="person")


@pytest.fixture
def rig(tmp_path):
    clock = Clock()
    model = FakeModel([Scene(caption="A mug on the floor.", objects=["mug"])], clock=clock)
    store = Store(tmp_path / "m.db", model=model)
    robot, bus, sim = FakeRobot(), FakeBus(), FakeSim()
    faces = SimFaces(sim, store)
    eyes = Eyes(robot, model, store, faces, bus, clock=clock)
    yield {"eyes": eyes, "model": model, "store": store, "robot": robot, "bus": bus, "sim": sim, "clock": clock}
    eyes.close()
    store.close()


# ── Deliberate looks ────────────────────────────────────────────────────────────────────

def test_look_needs_a_picture(rig):
    assert rig["eyes"].look() is None


def test_look_sends_384_px_and_stamps_time_after_the_call(rig):
    eyes, model, robot, clock = rig["eyes"], rig["model"], rig["robot"], rig["clock"]
    robot.show(ROOM)
    model.scene_takes = 6.0                    # a slow model
    asked = clock()
    look = eyes.look("what is on the floor?")
    assert model.sizes[-1] == (384, 216)
    assert look.ts == asked + 6.0              # stamped when the answer arrived
    assert look.answer == "an answer" and look.scene.objects == ["mug"]
    ev = rig["bus"].of("look")[-1]
    assert ev["look"]["frame_id"] == look.frame_id and "jpeg" not in ev["look"] and ev["boxes"] == []
    assert rig["store"].recall("mug")[0].frame_id == look.frame_id
    assert eyes.latest() is look


def test_look_waits_for_a_fresh_frame(rig):
    eyes, robot, clock = rig["eyes"], rig["robot"], rig["clock"]
    robot.show(ROOM)
    clock.advance(5)                           # the newest frame is now 5 s old

    def deliver():
        robot.show(OTHER)

    threading.Timer(0.05, deliver).start()
    look = eyes.look()
    assert look is not None and look.jpeg == OTHER


def test_deliberate_looks_run_while_the_model_is_busy(rig):
    rig["robot"].show(ROOM)
    rig["model"].free = False
    assert rig["eyes"].look() is not None
    assert rig["eyes"].background_tick() == "busy"


# ── The background loop and its change gate ────────────────────────────────────────────

def test_change_gate_skips_the_same_scene_and_catches_a_new_one(rig):
    eyes, robot, model = rig["eyes"], rig["robot"], rig["model"]
    robot.show(ROOM)
    assert eyes.background_tick() == "looked"
    robot.show(ROOM)                           # a new frame of the same picture
    assert eyes.background_tick() == "skipped"
    robot.show(ROOM)
    assert eyes.background_tick() == "skipped"
    assert model.count("scene") == 1
    robot.show(OTHER)
    assert eyes.background_tick() == "looked"
    assert model.count("scene") == 2
    lab = eyes.lab()
    assert lab["skipped_pct"] == 50.0
    assert set(lab) >= {"camera_age_ms", "change_check_ms", "caption_ms", "skipped_pct", "search_ms"}


def test_background_waits_for_the_model_and_for_new_frames(rig):
    eyes, robot, model = rig["eyes"], rig["robot"], rig["model"]
    assert eyes.background_tick() == "no frame"
    robot.show(ROOM)
    model.free = False
    assert eyes.background_tick() == "busy"
    model.free = True
    assert eyes.background_tick() == "looked"
    assert eyes.background_tick() == "same frame"


def test_moving_blurs_so_he_waits_but_looks_once_a_minute(rig):
    eyes, robot, clock = rig["eyes"], rig["robot"], rig["clock"]
    robot.show(ROOM)
    assert eyes.background_tick() == "looked"
    robot.state = Sensors(odom_ok=True, speed=0.25)
    robot.show(OTHER)
    assert eyes.background_tick() == "moving"
    clock.advance(MOVING_LOOK_EVERY_S)
    robot.show(ROOM)                           # even an unchanged scene: it's been a minute
    assert eyes.background_tick() == "looked"


# ── Boxes ───────────────────────────────────────────────────────────────────────────────

def test_boxes_are_dropped_once_he_moves(rig):
    eyes, robot, bus, model = rig["eyes"], rig["robot"], rig["bus"], rig["model"]
    robot.show(ROOM)
    model.boxes = [Box(label="mug", x1=0.1, y1=0.5, x2=0.2, y2=0.8)]
    assert eyes.locate(["mug"])[0].label == "mug"
    assert bus.of("look")[-1]["boxes"][0]["label"] == "mug"
    eyes.faces_tick()                          # still: boxes stay
    assert bus.of("look")[-1]["boxes"]
    robot.state = Sensors(odom_ok=True, x=0.1)
    eyes.faces_tick()
    assert bus.of("look")[-1]["boxes"] == []
    n = len(bus.of("look"))
    eyes.faces_tick()                          # dropped once, not every tick
    assert len(bus.of("look")) == n


def test_turning_also_drops_boxes(rig):
    eyes, robot, bus, model = rig["eyes"], rig["robot"], rig["bus"], rig["model"]
    robot.show(ROOM)
    model.boxes = [Box(label="mug", x1=0.1, y1=0.5, x2=0.2, y2=0.8)]
    eyes.locate(["mug"])
    robot.state = Sensors(odom_ok=True, heading_deg=10)
    eyes.faces_tick()
    assert bus.of("look")[-1]["boxes"] == []


# ── Faces ───────────────────────────────────────────────────────────────────────────────

def tick(rig, seconds: float, step: float = 0.2):
    for _ in range(int(round(seconds / step))):
        rig["clock"].advance(step)
        rig["robot"].show(ROOM)
        rig["eyes"].faces_tick()


def person_sightings(rig, name):
    return [r for r in rig["store"].people()["recent"] if r["name"] == name]


def test_faces_event_tracks_position_without_another_sighting(rig):
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 1)
    shifted = Box(label="Alice", x1=0.15, y1=0.2, x2=0.30, y2=0.45, kind="person")
    rig["sim"].people = [("Alice", shifted)]
    tick(rig, 1)
    events = rig["bus"].of("faces")
    assert len(events) == 2
    assert events[-1]["faces"][0]["box"]["x1"] == shifted.x1
    assert len(person_sightings(rig, "Alice")) == 1


def test_face_sightings_are_debounced(rig):
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 10)
    assert len(person_sightings(rig, "Alice")) == 1
    assert len(rig["bus"].of("faces")) == 1    # only when who-is-in-view changes
    tick(rig, 52)
    assert len(person_sightings(rig, "Alice")) == 2   # once a minute while she stays
    rig["sim"].people = []
    tick(rig, 5)
    assert len(rig["bus"].of("faces")) == 2 and rig["eyes"].faces() == []
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 1)
    assert len(person_sightings(rig, "Alice")) == 3   # she came back


def test_a_known_person_is_noticed_after_ten_minutes_away(rig):
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 1)
    assert [n["name"] for n in rig["bus"].of("notice")] == ["Alice"]   # first time today
    rig["sim"].people = []
    tick(rig, 60)
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 1)
    assert len(rig["bus"].of("notice")) == 1   # a minute away: no fuss
    rig["sim"].people = []
    rig["clock"].advance(GREET_AFTER_S)
    tick(rig, 1)
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 1)
    assert len(rig["bus"].of("notice")) == 2


def test_strangers_get_no_greeting(rig):
    rig["sim"].people = [(None, FACE_BOX)]
    tick(rig, 1)
    assert rig["bus"].of("notice") == []
    faces = rig["eyes"].faces()
    assert len(faces) == 1 and faces[0].name is None


def test_faces_are_never_stale(rig):
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 1)
    assert [f.name for f in rig["eyes"].faces()] == ["Alice"]
    rig["clock"].advance(3)                    # the camera stopped: frame too old to trust
    assert rig["eyes"].faces() == []


def test_people_in_view_are_stored_with_a_look(rig):
    rig["sim"].people = [("Alice", FACE_BOX)]
    tick(rig, 1)
    for _ in range(3):
        rig["robot"].show(ROOM)
        rig["eyes"].faces_tick()
        rig["eyes"].look()
    g = rig["store"].graph()
    ids = {n["label"]: n["id"] for n in g["nodes"]}
    assert any({e["a"], e["b"]} == {ids["Alice"], ids["mug"]} for e in g["edges"])


@pytest.mark.parametrize("background", [False, True])
@pytest.mark.parametrize("scanned", [True, False])
def test_slow_caption_keeps_frame_pose_time_and_only_its_own_faces(rig, monkeypatch, background, scanned):
    eyes, robot, model, clock = rig["eyes"], rig["robot"], rig["model"], rig["clock"]
    monkeypatch.setattr(rig["sim"], "people_in", lambda jpeg: [("Alice" if jpeg == ROOM else "Bob", FACE_BOX)])
    robot.state = Sensors(odom_ok=True, x=1.0)
    robot.show(ROOM)
    if scanned:
        eyes.faces_tick()
    captured_at = clock()
    robot.state.x = 1.5  # an updated odometry sample after delivery, even before captioning

    def caption(_jpeg, _question):
        clock.advance(2)
        robot.state = Sensors(odom_ok=True, x=3.0)
        robot.show(OTHER)
        eyes.faces_tick()
        return Scene(caption="A mug.", objects=["mug"]), None

    monkeypatch.setattr(model, "scene", caption)
    records = []
    remember = rig["store"].remember_look

    def record(jpeg, scene, sensors, ts, emb, people):
        records.append((jpeg, sensors.x, ts, people))
        return remember(jpeg, scene, sensors, ts, emb, people)

    monkeypatch.setattr(rig["store"], "remember_look", record)
    if background:
        assert eyes.background_tick() == "looked"
    else:
        assert eyes.look().ts == captured_at + 2
    assert records == [(ROOM, 1.0, captured_at, ["Alice"] if scanned else [])]
    assert [f.name for f in eyes.recent_faces()] == ["Bob"]


def test_introduce_in_the_simulator_names_a_stranger(rig):
    rig["sim"].people = [(None, FACE_BOX)]
    tick(rig, 1)
    res = rig["eyes"].faces_src.introduce("Bob")
    assert res["ok"] and res["person"]["name"] == "Bob" and res["captured"] == 1 and res["wanted"] == 5
    assert rig["store"].people()["people"][0]["count"] >= 1   # history kept
    tick(rig, 0.4)
    assert [f.name for f in rig["eyes"].faces()] == ["Bob"]


def test_background_thread_runs_and_stops(tmp_path):
    model = FakeModel([Scene(caption="A chair.", objects=["chair"])])
    store = Store(tmp_path / "m.db", model=model)
    robot = FakeRobot()
    eyes = Eyes(robot, model, store, SimFaces(FakeSim(), store), FakeBus())
    robot.show(ROOM)
    eyes.start()
    try:
        for _ in range(50):
            if eyes.latest():
                break
            threading.Event().wait(0.02)
        assert eyes.latest() is not None and eyes.latest().scene.objects == ["chair"]
    finally:
        eyes.close()
        store.close()


def test_a_frame_that_is_not_a_picture_never_reaches_the_model():
    """The camera can hand over a frame cut short on the way; the model errors on those."""
    from src.eyes import shrink

    good = jpeg()
    assert shrink(good)[:2] == b"\xff\xd8"
    assert shrink(good[: len(good) // 2]) == b""
    assert shrink(b"\xff\xd8\xff\xe0 not a picture \xff\xd9") == b""


def test_unrecognised_frame_has_no_simulated_faces(rig, monkeypatch):
    sim = rig["sim"]
    sim.people = [("Alice", FACE_BOX)]
    monkeypatch.setattr(sim, "people_in", lambda jpeg: None)
    assert rig["eyes"].faces_src.scan(OTHER) == []
    assert rig["store"].people()["people"] == []


def test_disconnected_camera_cannot_reuse_a_stale_picture_for_a_look(rig):
    rig["robot"].show(ROOM)
    rig["clock"].advance(10)
    assert rig["eyes"].look("who is there?") is None
    assert rig["model"].count("scene") == 0

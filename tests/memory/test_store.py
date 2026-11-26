"""The memory store: sightings, merging, search, disk use, forgetting, people, the trail, days."""

from __future__ import annotations

from datetime import datetime

from src.contracts import Scene, Sensors
from src.memory import SEEN_WITH_MIN, Store, normalise_label, range_since

from .conftest import jpeg

T0 = datetime(2026, 11, 26, 21, 0).timestamp()
STUDY = Sensors(odom_ok=True, x=1.0, y=1.0, heading_deg=0.0)
HALL = Sensors(odom_ok=True, x=6.0, y=1.0, heading_deg=90.0)
ZONES = [{"name": "study floor", "x1": 0, "y1": 0, "x2": 3, "y2": 3},
         {"name": "hallway", "x1": 5, "y1": 0, "x2": 8, "y2": 3}]


def look(store, objects, ts, sensors=STUDY, caption="", relations=(), pic=None, people=()):
    scene = Scene(caption=caption, objects=list(objects), relations=[list(r) for r in relations])
    return store.remember_look(pic or jpeg(), scene, sensors, ts, people=people)


# ── Labels and merging ──────────────────────────────────────────────────────────────────

def test_labels_are_normalised_and_sentences_rejected():
    assert normalise_label("The Coffee Mug") == "coffee mug"
    assert normalise_label("an apple.") == "apple"
    assert normalise_label("a cat sitting on the warm windowsill") == ""
    assert normalise_label("") == ""


def test_red_mug_and_red_rug_stay_apart(store):
    look(store, ["red mug"], T0)
    look(store, ["red rug"], T0 + 1)
    labels = sorted(t["label"] for t in store.things())
    assert labels == ["red mug", "red rug"]


def test_mug_and_coffee_mug_merge(store):
    look(store, ["mug"], T0)
    look(store, ["A coffee mug"], T0 + 1)
    things = store.things()
    assert [t["label"] for t in things] == ["mug"]
    assert store.last_seen("coffee mug").label == "mug"
    # the second label is remembered as a name for the same thing: no new embedding next time
    model = store.model
    before = model.count("embed_texts")
    look(store, ["coffee mug"], T0 + 2)
    assert model.count("embed_texts") == before


def test_without_a_model_only_identical_labels_merge(tmp_path):
    s = Store(tmp_path / "m.db")
    look(s, ["mug"], T0)
    look(s, ["the mug"], T0 + 1)
    look(s, ["coffee mug"], T0 + 2)
    assert sorted(t["label"] for t in s.things()) == ["coffee mug", "mug"]


def test_long_labels_never_become_things(store):
    look(store, ["a cat sitting on the warm windowsill", "lamp"], T0)
    assert [t["label"] for t in store.things()] == ["lamp"]


# ── Seen or not, when and where ────────────────────────────────────────────────────────

def test_seen_versus_never_seen(store):
    store.set_places(ZONES)
    look(store, ["mug", "chair"], T0, caption="A white mug on the study floor.")
    hits = store.recall("mug")
    assert hits and hits[0].label == "mug"
    assert store.recall("elephant") == []
    assert store.search("elephant") == {"hits": [], "answer": None}


def test_when_and_where(store):
    store.set_places(ZONES)
    look(store, ["mug"], T0, sensors=STUDY)
    hit = store.recall("mug")[0]
    assert hit.ts == T0 and hit.place == "study floor"
    assert (hit.x, hit.y) == (1.0, 1.0)
    assert hit.frame_id and store.frame_jpeg(hit.frame_id)
    later = T0 + 3600
    look(store, ["mug"], later, sensors=HALL)
    hit = store.recall("mug")[0]
    assert hit.ts == later and hit.place == "hallway"
    res = store.search("mug", now=later)
    assert res["answer"] == "Mug: last seen today at 22:00, hallway."


def test_without_places_the_place_is_empty(store):
    look(store, ["mug"], T0)
    assert store.recall("mug")[0].place == ""


def test_no_odometry_means_no_position(store):
    store.set_places(ZONES)
    look(store, ["mug"], T0, sensors=Sensors(odom_ok=False, x=1, y=1))
    hit = store.recall("mug")[0]
    assert hit.x is None and hit.place == ""


def test_since_filters_old_sightings(store):
    look(store, ["mug"], T0)
    assert store.recall("mug", since=T0 + 10) == []


# ── Search ──────────────────────────────────────────────────────────────────────────────

def test_prefix_and_plural_match(store):
    look(store, ["coffee table", "mug"], T0)
    assert store.recall("mugs")[0].label == "mug"
    assert store.recall("table")[0].label == "coffee table"
    assert store.recall("where is the mug?")[0].label == "mug"


def test_only_named_subjects_get_a_last_known_location(store):
    look(store, ["post", "cup", "phone charger"], T0, caption="A post near a cup and a phone charger.")
    for missing in ("postman", "cupboard", "phone", "where did I leave my phone?"):
        assert store.last_seen(missing) is None
        assert store.search(missing)["answer"] is None
    assert store.search("phone")["hits"]  # related results remain browsable
    assert store.last_seen("chargers").label == "phone charger"
    assert store.last_seen("cup").label == "cup"


def test_caption_words_are_searched(store):
    look(store, ["lamp"], T0, caption="A lamp beside an open umbrella.")
    hits = store.recall("umbrella")
    assert hits and hits[0].caption.startswith("A lamp")


def test_text_to_image_finds_a_picture_by_meaning(store, model):
    cat_pic = jpeg((200, 180, 120), shapes=[("circle", (200, 150, 400, 350), (30, 30, 30))])
    door_pic = jpeg((20, 20, 60), shapes=[("rect", (250, 50, 400, 450), (240, 220, 160))])
    model.picture(cat_pic, "cat window")
    model.picture(door_pic, "door hallway")
    look(store, ["animal"], T0, pic=cat_pic)
    look(store, ["frame"], T0 + 1, pic=door_pic, sensors=HALL)
    hits = store.recall("kitty")                 # no label or caption says cat
    assert hits and hits[0].label == "animal"
    assert store.recall("door")[0].label == "frame"
    assert store.recall("submarine") == []       # below the floor: nothing, never padding


def test_search_shape(store):
    look(store, ["mug"], T0)
    res = store.search("mug")
    assert set(res) == {"hits", "answer"}
    assert set(res["hits"][0]) == {"id", "ts", "kind", "label", "caption", "frame_id", "place", "x", "y", "score"}
    assert store.last_search_ms is not None


# ── Disk use ────────────────────────────────────────────────────────────────────────────

def test_one_frame_per_new_sighting_and_flat_disk(store):
    look(store, ["mug", "chair"], T0)
    frames = list(store.frames_dir.glob("*.jpg"))
    assert len(frames) == 1
    look(store, ["mug", "chair"], T0 + 5)
    size = store.disk_bytes()
    for i in range(40):                           # the same scene, look after look
        look(store, ["mug", "chair"], T0 + 10 + i * 10, caption="A mug and a chair.")
    assert len(list(store.frames_dir.glob("*.jpg"))) == 1
    assert store.disk_bytes() == size
    look(store, ["mug", "chair", "cat"], T0 + 500)  # something new: one more frame
    assert len(list(store.frames_dir.glob("*.jpg"))) == 2


def test_standing_still_logs_no_trail(store):
    store.log_pose(STUDY, ts=T0)
    store.log_pose(STUDY, ts=T0 + 1)
    size = store.disk_bytes()
    for i in range(200):
        store.log_pose(Sensors(odom_ok=True, x=1.0 + (i % 2) * 0.01, y=1.0, battery_pct=80), ts=T0 + 2 + i)
    assert store.disk_bytes() == size
    assert len(store.trail(T0)) == 1


def test_a_thing_seen_again_much_later_is_a_new_sighting(store):
    look(store, ["mug"], T0)
    look(store, ["mug"], T0 + 60)
    look(store, ["mug"], T0 + 3600)
    t = store.things()[0]
    assert t["count"] == 2 and t["last_seen"] == T0 + 3600


def test_a_held_frame_is_saved_when_an_event_cites_it(store):
    look(store, ["mug"], T0)
    fid, new = look(store, ["mug"], T0 + 5)
    assert new == [] and not (store.frames_dir / f"{fid}.jpg").exists()
    assert store.frame_jpeg(fid)                  # still in RAM
    ev = store.record_event("Alice opened the door.", frame_id=fid, ts=T0 + 6)
    assert ev.kind == "event" and ev.frame_id == fid
    assert (store.frames_dir / f"{fid}.jpg").exists()


def test_frame_crop(store):
    fid, _ = look(store, ["mug"], T0, pic=jpeg(size=(400, 200)))
    from PIL import Image
    import io

    crop = store.frame_jpeg(fid, crop=(0.0, 0.0, 0.5, 0.5))
    assert Image.open(io.BytesIO(crop)).size == (200, 100)
    assert store.frame_jpeg(99999) is None


# ── The graph ───────────────────────────────────────────────────────────────────────────

def test_relations_and_seen_with(store):
    for i in range(SEEN_WITH_MIN):
        g = store.graph()
        assert not any(e["predicate"] == "seen with" for e in g["edges"])
        look(store, ["mug", "laptop"], T0 + i, relations=[("mug", "on", "rug")])
    g = store.graph()
    ids = {n["label"]: n["id"] for n in g["nodes"]}
    on = [e for e in g["edges"] if e["predicate"] == "on"]
    assert on and on[0]["a"] == ids["mug"] and on[0]["b"] == ids["rug"] and on[0]["count"] == SEEN_WITH_MIN
    together = [e for e in g["edges"] if e["predicate"] == "seen with"
                and {e["a"], e["b"]} == {ids["mug"], ids["laptop"]}]
    assert together and together[0]["count"] == SEEN_WITH_MIN
    assert set(g["counts"]) == {"sightings", "things", "people", "since"}
    detail = store.thing(ids["mug"])
    assert set(detail) == {"thing", "sightings", "connections", "note"}
    assert {c["predicate"] for c in detail["connections"]} >= {"on", "seen with"}
    assert detail["note"].startswith("Seen once")


def test_people_in_view_are_linked_to_things(store):
    pid = store.ensure_person("Alice")
    store.record_person(pid, 0.8, jpeg(), STUDY, T0)
    for i in range(SEEN_WITH_MIN):
        look(store, ["guitar"], T0 + i, people=["Alice"])
    g = store.graph()
    ids = {n["label"]: n["id"] for n in g["nodes"]}
    assert any({e["a"], e["b"]} == {ids["Alice"], ids["guitar"]} for e in g["edges"])


def test_things_filters_by_kind_and_range(store):
    look(store, ["mug"], T0)
    store.record_event("The light went out.", ts=T0 + 1)
    assert {t["kind"] for t in store.things(kinds=["event"])} == {"event"}
    assert set(store.things()[0]) == {"id", "kind", "label", "first_seen", "last_seen", "count", "place", "frame_id"}
    assert store.things(range="tonight", now=T0 + 10 * 86400) == []


# ── Forgetting ──────────────────────────────────────────────────────────────────────────

def test_forgetting_a_thing_removes_sightings_relations_and_frames(store):
    look(store, ["mug"], T0, relations=[("mug", "on", "desk")])
    mug = next(t for t in store.things() if t["label"] == "mug")
    frame = store.frames_dir / f"{mug['frame_id']}.jpg"
    assert frame.exists()
    assert store.forget_thing(mug["id"]) is True
    assert store.recall("mug") == []
    assert not frame.exists()
    assert all(mug["id"] not in (e["a"], e["b"]) for e in store.graph()["edges"])
    assert store.thing(mug["id"]) is None
    assert store.forget_thing(mug["id"]) is False


# ── People ──────────────────────────────────────────────────────────────────────────────

def test_strangers_named_keep_their_history(store):
    pid = store.add_stranger([0.1] * 128, jpeg(size=(80, 80)), ts=T0)
    store.record_person(pid, 0.7, jpeg(), STUDY, T0)
    store.record_person(pid, 0.75, jpeg(), STUDY, T0 + 60)
    view = store.people()
    p = view["people"][0]
    assert p["name"] is None and p["known"] is False and p["count"] == 2 and p["photos"] == 1
    named = store.name_person(pid, "Bob")
    assert named["name"] == "Bob" and named["known"] and named["count"] == 2
    assert [h.label for h in store.recall("bob")] == ["Bob"]
    assert set(view) == {"people", "recent", "threshold", "greet"}
    assert set(view["recent"][0]) >= {"name", "ts", "place", "match", "frame_id"}


def test_naming_a_stranger_after_someone_known_merges_them(store):
    alice = store.ensure_person("Alice")
    store.record_person(alice, 0.9, jpeg(), STUDY, T0)
    s = store.add_stranger([0.2] * 128, None, ts=T0 + 10)
    store.record_person(s, 0.5, jpeg(), STUDY, T0 + 1000)
    merged = store.name_person(s, "alice")
    assert merged["id"] == alice and merged["count"] == 2
    assert store.person(s) is None
    assert len(store.people()["people"]) == 1


def test_forgetting_a_person_deletes_photos_and_match_data(store):
    pid = store.ensure_person("Alice")
    store.add_face_ref(pid, [0.3] * 128, jpeg(size=(80, 80)), "faces/Alice.jpg")
    store.record_person(pid, 0.9, jpeg(), STUDY, T0)
    photos = list(store.frames_dir.glob("*.jpg"))
    assert len(photos) == 2
    assert store.forget_person(pid)
    assert list(store.frames_dir.glob("*.jpg")) == []
    assert store.face_refs() == [] and store.people()["people"] == []
    assert store.is_forgotten("Alice") and store.recall("alice") == []
    store.ensure_person("Alice")                     # introducing again clears it
    assert not store.is_forgotten("Alice")


def test_face_refs_stop_at_five(store):
    pid = store.ensure_person("Alice")
    counts = [store.add_face_ref(pid, [float(i)] * 128, None) for i in range(1, 8)]
    assert counts == [1, 2, 3, 4, 5, 5, 5]


def test_a_continuing_visit_keeps_one_frame(store):
    pid = store.ensure_person("Alice")
    for i in range(5):
        store.record_person(pid, 0.9, jpeg(), STUDY, T0 + i * 60)
    assert len(list(store.frames_dir.glob("*.jpg"))) == 1
    store.record_person(pid, 0.9, jpeg(), STUDY, T0 + 3600)      # a new visit
    assert len(list(store.frames_dir.glob("*.jpg"))) == 2


def test_a_person_seen_in_two_rooms_keeps_both_frames(store):
    store.set_places(ZONES)
    pid = store.ensure_person("Alice")
    study, hall = jpeg(), jpeg((220, 170, 100))
    first = store.record_person(pid, 0.9, study, STUDY, T0)
    second = store.record_person(pid, 0.9, hall, HALL, T0 + 1)
    assert first.frame_id != second.frame_id
    assert store.frame_jpeg(second.frame_id) == hall


# ── Trail, days, ranges ─────────────────────────────────────────────────────────────────

def test_trail_is_thinned_and_the_day_adds_up(store):
    for i in range(51):                       # 1 m straight ahead in 2 cm steps, once a second
        store.log_pose(Sensors(odom_ok=True, x=i * 0.02, y=0.0, battery_pct=80 - i * 0.1), ts=T0 + i)
    pts = store.trail(T0)
    assert 5 <= len(pts) <= 7
    stats = store.day_stats("2026-11-26")
    assert abs(stats["distance_m"] - 1.0) < 0.06
    assert stats["awake_s"] == 50
    assert abs(stats["battery_used"] - 5.0) < 0.2
    assert abs(store.trail_distance(T0) - 1.0) < 0.21


def test_docking_is_an_event(store):
    store.log_pose(Sensors(odom_ok=True, battery_pct=50, charging=False), ts=T0)
    store.log_pose(Sensors(odom_ok=True, battery_pct=50, charging=True), ts=T0 + 1)
    assert [h.label for h in store.recall("dock")] == ["Back on the dock."]


def test_day_summary(store):
    store.set_places(ZONES)
    look(store, ["mug"], T0)
    pid = store.ensure_person("Alice")
    store.record_person(pid, 0.9, jpeg(), STUDY, T0 + 100)
    store.count_turn(T0 + 200)
    store.count_turn(T0 + 300)
    store.record_event("Alice left.", ts=T0 + 400)
    s = store.day_stats("2026-11-26")
    assert (s["people"], s["new_things"], s["conversations"]) == (1, 1, 2)
    ev = store.day_evidence("2026-11-26")
    texts = [t["text"] for t in ev["timeline"]]
    assert texts == ["First saw a mug (study floor)", "Alice in view (study floor)", "Alice left"]
    assert [c["n"] for c in ev["cites"]] == [1, 2]
    days = store.days()
    assert days[0]["date"] == "2026-11-26" and days[0]["has_entry"] is False
    store.save_diary("2026-11-26", {"date": "2026-11-26", "title": "x"})
    assert store.days()[0]["has_entry"] is True and store.diary("2026-11-26")["title"] == "x"


def test_ranges():
    three_am = datetime(2026, 11, 26, 3, 0).timestamp()
    two_pm = datetime(2026, 11, 26, 14, 0).timestamp()
    assert range_since("tonight", three_am) == datetime(2026, 11, 25, 18, 0).timestamp()
    assert range_since("tonight", two_pm) == datetime(2026, 11, 26, 0, 0).timestamp()
    assert range_since("week", two_pm) == datetime(2026, 11, 19, 14, 0).timestamp()
    assert range_since("all", two_pm) == 0.0


def test_the_simulator_keeps_its_own_file(tmp_path, model):
    real = Store(tmp_path / "memory.db", model=model)
    sim = Store(tmp_path / "sim" / "memory.db", model=model)
    look(sim, ["traffic cone"], T0)
    assert real.recall("traffic cone") == [] and sim.recall("traffic cone")
    assert real.frames_dir != sim.frames_dir


def test_memory_events_are_published(tmp_path, model):
    from .conftest import FakeBus

    bus = FakeBus()
    s = Store(tmp_path / "m.db", model=model, bus=bus)
    look(s, ["mug"], T0)
    look(s, ["mug"], T0 + 5)
    assert len(bus.of("memory")) == 1 and bus.of("memory")[0]["new"][0]["label"] == "mug"


def test_survives_a_restart(tmp_path, model):
    s = Store(tmp_path / "m.db", model=model)
    fid, _ = look(s, ["mug"], T0)
    s.close()
    s2 = Store(tmp_path / "m.db", model=model)
    assert s2.recall("mug")[0].frame_id == fid
    fid2, _ = look(s2, ["lamp"], T0 + 10)
    assert fid2 > fid


def test_many_threads_at_once(store):
    import threading

    errors = []
    FRUIT = ["apple", "pear", "plum", "fig"]

    def worker(n):
        try:
            for i in range(15):
                look(store, [FRUIT[n], "mug"], T0 + i, caption=f"Look {i}.")
                store.recall("mug")
                store.log_pose(Sensors(odom_ok=True, x=n + i * 0.3, y=0.0), ts=T0 + i)
        except Exception as e:  # noqa: BLE001
            errors.append(e)

    threads = [threading.Thread(target=worker, args=(n,)) for n in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert errors == []
    assert sorted(t["label"] for t in store.things()) == ["apple", "fig", "mug", "pear", "plum"]


def test_the_room_itself_and_captions_are_not_things(store):
    _, new = look(store, ["mug", "floor", "dark floor", "beige wall", "walls", "blinds label", "corner", "person"], T0,
                  relations=[("mug", "on", "floor"), ("mug", "is", "blinds"), ("mug", "next to", "blinds")])
    assert sorted(s.label for s in new) == ["blinds", "mug"]
    edges = {(e["predicate"]) for e in store.graph()["edges"]}
    assert edges == {"next to"}                      # "is" says nothing; the floor is not a thing


def test_a_label_gets_the_right_article():
    from src.memory import a_label

    assert [a_label(x) for x in ("mug", "armchair", "blinds", "shoes", "glass", "the dock", "Alice")] == [
        "a mug", "an armchair", "blinds", "shoes", "a glass", "the dock", "Alice"]

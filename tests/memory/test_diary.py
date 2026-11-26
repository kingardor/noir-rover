"""The diary: built only from the day's evidence, every claim checked before it is kept."""

from __future__ import annotations

from datetime import datetime

import pytest

from src.contracts import Scene, Sensors
from src.diary import _title, read_entry, supported, write_entry

from .conftest import jpeg

DAY = "2026-11-26"
STUDY = Sensors(odom_ok=True, x=1.0, y=1.0)


def at(h, m):
    return datetime(2026, 11, 26, h, m).timestamp()


@pytest.fixture
def day(store):
    store.set_places([{"name": "study", "x1": 0, "y1": 0, "x2": 3, "y2": 3}])
    store.remember_look(jpeg(), Scene(caption="A mug on the floor.", objects=["mug"]), STUDY, at(21, 2))
    alice = store.ensure_person("Alice")
    store.record_person(alice, 0.8, jpeg(), STUDY, at(21, 14))
    store.record_event("The cat crossed the hallway.", ts=at(21, 31))
    store.count_turn(at(21, 20))
    return store


def test_a_day_with_nothing_in_it_makes_no_model_call(store, model):
    entry = write_entry(DAY, store, model)
    assert entry["empty"] is True and entry["line"].startswith("Nothing to report")
    assert model.count("write") == 0
    assert store.diary(DAY) is None


def test_supported_sentences_are_kept_with_their_frames(day, model):
    # one call for the day's three log lines, one for the totals
    model.written = ["At 21:02 I first saw a mug in the study. At 21:14 Alice was in view.",
                     "I had 1 conversation."]
    entry = write_entry(DAY, day, model)
    assert entry["title"] == "1 person, 1 new thing" and entry["dropped"] == 0 and not entry["fallback"]
    assert [p["text"] for p in entry["paragraphs"]] == [
        "At 21:02 I first saw a mug in the study. At 21:14 Alice was in view.", "I had 1 conversation."]
    assert entry["paragraphs"][0]["cites"] == [1, 2] and entry["paragraphs"][1]["cites"] == []
    assert [s["cite"] for s in entry["paragraphs"][0]["sentences"]] == [1, 2]
    assert {c["n"]: c["label"] for c in entry["cites"]} == {1: "mug", 2: "Alice"}
    assert set(entry["stats"]) == {"distance_m", "awake_s", "people", "new_things", "conversations", "battery_used"}
    assert entry["timeline"][0]["cite"] == 1
    assert day.diary(DAY)["title"] == entry["title"]
    assert read_entry(DAY, day)["paragraphs"] == entry["paragraphs"]
    # the model only ever sees the day's log, a few lines at a time
    prompts = [c[1] for c in model.calls if c[0] == "write"]
    assert len(prompts) == 2
    assert "21:02 First saw a mug in the study" in prompts[0] and "21:14 Alice in view in the study" in prompts[0]
    assert "Totals:" in prompts[1] and "21:02" not in prompts[1]


def test_an_unsupported_sentence_is_dropped(day, model):
    model.written = [
        "Alice was in view at 21:14. "
        "Bob came by at 21:14. "                     # a name not in the log
        "At 23:50 the mug moved. "                   # a time not in the log
        "Alice left at 21:02.",                      # a time from another line
        "Alice stayed for 40 minutes. "              # a number not in the log
        "At 21:02 the cat crossed the hallway.",     # a thing moved to another line's time
    ]
    entry = write_entry(DAY, day, model)
    assert [s["text"] for p in entry["paragraphs"] for s in p["sentences"]] == ["Alice was in view at 21:14."]
    assert entry["dropped"] == 5


def test_if_nothing_survives_the_timeline_is_the_entry(day, model):
    model.written = ["Charlie broke in at 03:00.", "Charlie took 9 mugs."]
    entry = write_entry(DAY, day, model)
    assert entry["fallback"] == "nothing the model wrote could be checked" and entry["title"] == "What I logged"
    texts = [s["text"] for p in entry["paragraphs"] for s in p["sentences"]]
    assert texts == ["21:02 First saw a mug (study).", "21:14 Alice in view (study).",
                     "21:31 The cat crossed the hallway."]


def test_no_answer_from_the_model_falls_back(day, model):
    model.written = ""
    entry = write_entry(DAY, day, model)
    assert entry["fallback"] == "the model gave no entry" and len(entry["paragraphs"]) == 1


def test_a_model_that_raises_falls_back(day, model):
    def boom(_prompt):
        raise RuntimeError("model down")

    model.written = boom
    assert write_entry(DAY, day, model)["fallback"] == "the model gave no entry"


def test_a_long_day_is_cut_into_a_few_paragraphs(store, model):
    store.set_places([{"name": "study", "x1": 0, "y1": 0, "x2": 3, "y2": 3}])
    for i in range(30):
        store.record_event(f"Event number {i}.", ts=at(20, i))
    model.written = lambda prompt: "It was a quiet stretch."
    entry = write_entry(DAY, store, model)
    prompts = [c[1] for c in model.calls if c[0] == "write"]
    assert len(prompts) == 4                                     # three groups and the totals
    assert all(p.count("Event number") <= 6 for p in prompts[:3])
    assert len(entry["paragraphs"]) == 4


def test_the_title_comes_from_the_numbers():
    assert _title({"people": 2, "new_things": 6, "distance_m": 12.4}) == "2 people, 6 new things, 12.4 m"
    assert _title({"people": 0, "new_things": 0, "distance_m": 0}) == "What I logged"


def test_the_checker():
    ev = "Thursday 26 November. Totals: drove 12.4 m. 21:14 Alice in view (study)"
    names = ["Alice", "Bob"]
    assert supported("Thursday was quiet.", ev, names)
    assert supported("I drove 12 m.", ev, names)
    assert supported("The study stayed dark until Alice showed up.", ev, names)
    assert not supported("Bob showed up.", ev, names)
    assert not supported("I saw three cats.", ev, names)
    assert not supported("Friday was quiet.", ev, names)


def test_lines_from_the_same_minute_become_one_note(store, model):
    store.record_event("The cat crossed the hallway.", ts=at(21, 31))
    store.record_event("The cat came back.", ts=at(21, 31) + 20)
    model.written = lambda prompt: "At 21:31 the cat crossed the hallway and came back."
    entry = write_entry(DAY, store, model)
    prompt = next(c[1] for c in model.calls if c[0] == "write")
    assert "21:31 The cat crossed the hallway; The cat came back" in prompt and prompt.count("21:31") == 1
    assert entry["paragraphs"][0]["text"] == "At 21:31 the cat crossed the hallway and came back."

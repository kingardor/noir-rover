"""Whole turns through Core with a scripted model and fakes for the body: what he does, what
he then says about it, the record and events the Cockpit reads, the stop fast path and the
wake gate."""

from __future__ import annotations

import threading
import time

import numpy as np
import pytest

from src.contracts import MoveResult, Sighting
from tests.brain.conftest import turn, wait_for
from tests.brain.fakes import act, face


def say(line, mood="neutral"):
    return {"mood": mood, "say": line}


# ── A plain turn, its record and its events ─────────────────────────────────

def test_typed_turn_end_to_end(make_core, scripted, body):
    scripted.plan = [[act("forward", 0.5)]]
    scripted.mood = ["dry"]
    scripted.speak = [say("Done. Half a metre closer.")]
    core = make_core()
    rec = turn(core, "Drive forward half a metre")
    assert body.motion.moves() == [("move", "noir", 0.5, 0.0)]
    assert rec["say"] == "Done. Half a metre closer." and rec["mood"] == "dry"
    assert rec["did"] == ["drove forward 0.5 m"] and rec["results"] == []
    types = core.rec.types()
    assert types[0] == "turn.start" and types[-1] == "turn.end"
    assert types.index("turn.say") < types.index("turn.end")
    assert core.rec.of("turn.say")[0] == {"type": "turn.say", "ts": pytest.approx(time.time(), abs=5),
                                          "id": rec["id"], "text": rec["say"], "mood": "dry"}


def test_record_has_the_shape_the_lab_reads(make_core, scripted):
    scripted.plan = [[act("forward", 0.5)]]
    scripted.speak = [say("Half a metre, done.")]
    rec = turn(make_core(), "Drive forward half a metre")
    for key in ("id", "ts", "text", "source", "say", "mood", "steps", "checks", "look", "first_sound_ms",
                "total_ms"):
        assert key in rec
    for step in rec["steps"]:
        assert {"key", "kind", "label", "detail", "start_ms", "ms", "tokens", "raw"} <= set(step)
    keys = [s["key"] for s in rec["steps"]]
    assert {"plan.wheels", "plan.skills", "plan.tools", "plan.mood", "move.0", "line", "check"} <= set(keys)
    line = next(s for s in rec["steps"] if s["key"] == "line")
    assert line["raw"] and line["tokens"] == 7                   # every model call's raw output is kept
    assert all({"name", "passed", "note"} <= set(c) for c in rec["checks"]) and rec["checks"]
    assert all(c["passed"] for c in rec["checks"])


def test_steps_go_run_then_done_under_one_key(make_core, scripted):
    scripted.plan = [[act("forward", 0.5)]]
    core = make_core()
    turn(core, "Drive forward")
    move = [e["step"]["status"] for e in core.rec.of("turn.step") if e["step"]["key"] == "move.0"]
    assert move == ["run", "done"]
    for e in core.rec.of("turn.step"):
        assert set(e["step"]) == {"key", "kind", "label", "detail", "status", "ms"}


def test_moves_go_through_motion_as_noir(make_core, scripted, body):
    scripted.plan = [[act("forward", 0.3), act("slide_left", 0.2), act("slide_right", 0.1), act("back", 0.4),
                      ]]
    turn(make_core(), "forward, slide left, slide right, back")
    assert body.motion.moves() == [("move", "noir", 0.3, 0.0), ("move", "noir", 0.0, -0.2),
                                   ("move", "noir", 0.0, 0.1), ("move", "noir", -0.4, 0.0)]
    scripted.plan = [[act("turn_left", 45), act("turn_right", 30)]]
    turn(make_core(), "turn left then turn right")
    assert body.motion.moves()[-2:] == [("turn", "noir", 45.0), ("turn", "noir", -30.0)]


# ── What he says must match what happened ───────────────────────────────────

def test_a_blocked_move_is_reported_as_blocked(make_core, scripted, body):
    body.motion.results = [MoveResult(ok=False, done=0.2, asked=0.5, unit="m", reason="blocked")]
    scripted.plan = [[act("forward", 0.5)]]
    scripted.speak = [say("Done, half a metre."), say("All done.")]
    rec = turn(make_core(), "Drive forward half a metre")
    assert rec["say"] == "I drove forward 0.2 of 0.5 m and stopped: something is in the way."
    assert rec["results"] == ["drove forward 0.2 of 0.5 m and stopped: something is in the way"]
    assert any(not c["passed"] and c["name"] == "states the result" for c in rec["checks"])


def test_a_blocked_move_told_truthfully_is_kept(make_core, scripted, body):
    body.motion.results = [MoveResult(ok=False, done=0.2, asked=0.5, unit="m", reason="blocked")]
    scripted.plan = [[act("forward", 0.5)]]
    scripted.speak = [say("I got 0.2 metres in and stopped. Something is in the way.", "concerned")]
    rec = turn(make_core(), "Drive forward half a metre")
    assert rec["say"] == "I got 0.2 metres in and stopped. Something is in the way."


def test_a_declined_move_is_reported_as_declined(make_core, scripted, body):
    body.motion.results = [MoveResult(ok=False, done=0.0, asked=90, unit="deg", reason="declined")]
    scripted.plan = [[act("turn_left", 90)]]
    scripted.speak = [say("Turning left now."), say("Turned left.")]
    rec = turn(make_core(), "Turn left")
    assert rec["say"] == "I didn't turn left 90 degrees: you said no."


def test_a_failed_step_ends_the_sequence(make_core, scripted, body):
    body.motion.results = [MoveResult(ok=False, done=0.0, asked=1, unit="m", reason="blocked")]
    scripted.plan = [[act("forward", 1), act("turn_left", 90)]]
    turn(make_core(), "Drive forward a metre and turn left")
    assert len(body.motion.moves()) == 1


def test_a_move_that_raises_is_reported_as_failed(make_core, scripted, body):
    def boom(*a, **k):
        raise RuntimeError("arbiter bug")
    body.motion.move = boom
    scripted.plan = [[act("forward", 0.5)]]
    scripted.speak = [say("Done."), say("Done!")]
    rec = turn(make_core(), "Drive forward")
    assert rec["say"].startswith("I tried to drive forward 0.5 m but the move failed")


def test_an_empty_recall_becomes_i_havent_seen_it(make_core, scripted, body):
    scripted.plan = [[act("recall", 0, "keys")]]
    scripted.speak = [say("They're on the kitchen table."), say("Check the sofa.")]
    rec = turn(make_core(), "Have you seen my keys?")
    assert body.memory.queries == ["keys"]
    assert rec["say"] == "I have no recorded sighting to go on."


def test_a_recall_that_only_looks_related_is_not_a_sighting(make_core, scripted, body):
    # Asked for the postman, the store's search-by-meaning offers the nearest thing it has.
    body.memory.hits["postman"] = [Sighting(id=3, ts=time.time() - 3600, kind="thing", label="book", place="study",
                                            score=0.64)]
    scripted.plan = [[act("recall", 0, "postman")]]
    scripted.speak = [say("I haven't seen the postman.")]
    rec = turn(make_core(), "Have you seen the postman?")
    assert rec["results"] == ["haven't seen postman"]


def test_unseen_target_cannot_borrow_the_forward_range(make_core, scripted, body):
    body.robot.state.range_m = 2.77
    scripted.plan = [[act("recall", 0, "wallet")]]
    scripted.speak = [say("I haven't seen your wallet. It is 2.77 m away."),
                      say("I have no sighting of it.")]
    rec = turn(make_core(), "Have you seen my wallet?")
    assert rec["results"] == ["haven't seen wallet"]
    assert "2.77" not in rec["say"]


def test_named_recall_followups_can_chain(make_core, body):
    core = make_core()
    for query in ("Where's my mug?", "And my keys?", "What about my glasses?"):
        turn(core, query)
    turn(core, "Tell me a joke.")
    turn(core, "And my dog?")
    assert body.memory.queries == ["mug", "keys", "glasses"]


def test_repeat_missing_sighting_explains_the_limit(make_core, scripted):
    core = make_core()
    scripted.plan = [[act("recall", 0, "wallet")], [act("recall", 0, "wallet")]]
    same = say("I haven't seen your wallet.")
    scripted.speak = [same, same, same]
    first = turn(core, "Have you seen my wallet?")
    second = turn(core, "Are you sure? Where is it?")
    assert first["say"] != second["say"]
    assert second["say"] == "I checked again. I don't have a recorded location."


def test_a_recall_says_what_the_thing_was_next_to(make_core, scripted, body):
    body.memory.hits["mug"] = [Sighting(id=3, ts=time.time() - 30, kind="thing", label="mug", place="study", score=1.0)]
    body.memory.things = lambda: [{"id": 4, "label": "mug"}]
    body.memory.thing = lambda thing_id: {"connections": [
        {"predicate": "next to", "direction": "out", "other": {"label": "lamp"}},
        {"predicate": "seen with", "direction": "in", "other": {"label": "rug"}}]}
    scripted.plan = [[act("recall", 0, "mug")]]
    rec = turn(make_core(), "What was next to the mug?")
    assert rec["results"] == ["last saw mug just now, place: study, it was next to lamp"]


def test_an_empty_recall_told_honestly(make_core, scripted):
    scripted.plan = [[act("recall", 0, "keys")]]
    scripted.speak = [say("I haven't seen your keys.", "sorry")]
    assert turn(make_core(), "Have you seen my keys?")["say"] == "I have no recorded sighting to go on."


def test_a_recall_hit_goes_into_the_line(make_core, scripted, body):
    when = time.time() - 600
    body.memory.hits["keys"] = [Sighting(id=1, ts=when, kind="thing", label="keys", place="hall floor")]
    scripted.plan = [[act("recall", 0, "keys")]]
    scripted.speak = [say("Your keys were on the hall floor ten minutes ago.")]
    rec = turn(make_core(), "Have you seen my keys?")
    assert rec["results"][0].startswith("last saw keys today at") and "place: hall floor" in rec["results"][0]
    assert "last saw keys" in scripted.speaks()[0]["messages"][-1]["content"]


# ── Looking ─────────────────────────────────────────────────────────────────

def test_look_takes_a_fresh_frame_with_the_question(make_core, scripted, body):
    scripted.plan = [[act("look", 0, "What's on the floor?")]]
    scripted.speak = [say("A red shoe on a rug.", "curious")]
    rec = turn(make_core(), "What's on the floor in front of you?")
    assert body.eyes.questions == ["What's on the floor?"]
    assert rec["look"] == {"frame_id": 7, "scene": body.eyes.scene.to_dict()}
    content = scripted.speaks()[0]["messages"][-1]["content"]
    assert "red shoe" in content and "answer to the question: A red shoe on a rug" in content


def test_look_happens_after_the_wheels(make_core, scripted, body):
    order = []
    real_look = body.eyes.look
    body.eyes.look = lambda q=None: order.append(("look", len(body.motion.moves()))) or real_look(q)
    scripted.plan = [[act("turn_right", 180), act("look", 0, "What do you see?")]]
    turn(make_core(), "Turn around and tell me what you see")
    assert order == [("look", 1)]


def test_no_camera_is_said_plainly(make_core, scripted, body):
    body.eyes.camera = False
    scripted.plan = [[act("look", 0, "What do you see?")]]
    scripted.speak = [say("A tidy room."), say("All clear.")]
    rec = turn(make_core(), "What do you see?")
    assert rec["look"] is None and "can't see" in rec["say"]


def test_a_made_up_count_is_retried(make_core, scripted, body):
    scripted.plan = [[act("look", 0, "How many people?")]]
    scripted.speak = [say("Three people are here."), say("Nobody's here.")]
    rec = turn(make_core(), "How many people can you see?")
    assert rec["say"] == "Nobody's here."


# ── People ──────────────────────────────────────────────────────────────────

def test_who_is_here_names_come_from_the_faces(make_core, scripted, body):
    body.eyes.seen = [face("Alice"), face(None)]
    scripted.plan = [[act("who_is_here")]]
    scripted.speak = [say("Alice, and someone I don't know.")]
    rec = turn(make_core(), "Who's here?")
    assert rec["results"] == ["in view: Alice and one person I don't know"]
    assert rec["say"] == "Alice, and someone I don't know."
    assert not body.eyes.questions


def test_the_range_sensor_does_not_measure_the_named_person(make_core, scripted, body):
    body.eyes.seen = [face("Alice")]
    scripted.plan = [[act("who_is_here")]]
    scripted.speak = [say("Alice is 1.2 m away."), say("I can see Alice.")]
    rec = turn(make_core(), "Who's in view right now?")
    assert rec["say"] == "I can see Alice." and not body.eyes.questions


def test_unrecognized_person_with_no_face_is_reported_from_fresh_picture(make_core, scripted, body):
    body.eyes.scene.people = 1
    body.eyes.scene.caption = "A person with their back to the camera."
    body.eyes.answer = "Yes."
    scripted.plan = [[act("who_is_here")]]
    # Alice is known to the rover. A model's guess cannot put her in this frame.
    scripted.speak = [say("Alice is here."), say("I don't see a person in front of me. In view: one person I don't know.")]
    rec = turn(make_core(), "Is there a person in front of you?")
    assert len(body.eyes.questions) == 1 and rec["look"]["frame_id"] == 7
    assert rec["results"] == ["in view: one person I don't know"]
    assert "person" in rec["say"].lower() and "Alice" not in rec["say"]


@pytest.mark.parametrize("people,answer,expected", [
    (0, "No.", "nobody in view"),
    (0, "Unclear.", "I can't tell whether anyone is in this picture"),
    (0, None, "I can't tell whether anyone is in this picture"),
    (2, "No.", "I can't tell whether anyone is in this picture"),
    (0, "Yes.", "in view: someone I don't recognize"),
])
def test_people_observation_distinguishes_empty_unknown_and_conflicting(make_core, scripted, body,
                                                                       people, answer, expected):
    body.eyes.scene.people = people
    body.eyes.answer = answer
    scripted.plan = [[act("who_is_here")]]
    rec = turn(make_core(), "Who's here?")
    assert rec["results"] == [expected] and rec["look"]


def test_no_faces_and_no_camera_reports_missing_picture(make_core, scripted, body):
    body.eyes.camera = False
    scripted.plan = [[act("who_is_here")]]
    rec = turn(make_core(), "Who's here?")
    assert rec["results"] == ["no picture: the camera isn't sending frames"] and not rec["look"]
    assert not any(phrase in rec["say"].lower() for phrase in ("nobody", "no one"))


def test_a_made_up_name_is_retried(make_core, scripted, body):
    scripted.plan = [[]]
    scripted.speak = [say("Charlie was here earlier."), say("Quiet evening so far.")]
    rec = turn(make_core(), "Anything happen today?")
    assert rec["say"] == "Quiet evening so far."
    assert any(c["name"] == "names backed up" and not c["passed"] for c in rec["checks"])


def test_remember_person_uses_the_hook(make_core, scripted, body):
    scripted.plan = [[act("remember_person", 0, "Bob")]]
    scripted.speak = [say("Got it. I'll know Bob next time.")]
    rec = turn(make_core(), "This is Bob")
    assert body.introduced == ["Bob"] and rec["results"][0].startswith("stored Bob's face")


def test_remember_person_without_a_hook(make_core, scripted, body):
    core = make_core()
    core.introduce = None
    scripted.plan = [[act("remember_person", 0, "Bob")]]
    scripted.speak = [say("Hello."), say("Hi there.")]
    assert turn(core, "This is Bob")["say"] == "I can't learn Bob's face right now."


# ── Missions ────────────────────────────────────────────────────────────────

@pytest.mark.parametrize("said,skill,expected", [
    ("Follow Alice", act("follow", 0, "Alice"), ("follow", {"person": "Alice"})),
    ("Follow me", act("follow", 0, ""), ("follow", {})),
    ("Patrol the hallway route", act("patrol", 0, "hallway"), ("patrol", {"route": "hallway"})),
    ("Have a look around the room", act("look_around"), ("look_around", {})),
    ("Go back to your dock", act("go_home"), ("go_home", {})),
])
def test_missions_start(make_core, scripted, body, said, skill, expected):
    scripted.plan = [[skill]]
    rec = turn(make_core(), said)
    assert body.missions.started == [expected] and rec["results"][0].startswith("I'm now ")


def test_a_mission_that_wont_start_is_reported(make_core, scripted, body):
    body.missions.reply = {"ok": False, "why": "nobody in view"}
    scripted.plan = [[act("follow", 0, "")]]
    scripted.speak = [say("On my way."), say("Following.")]
    rec = turn(make_core(), "Follow me")
    assert rec["say"] == "I couldn't start following you: nobody in view."


def test_stop_mission(make_core, scripted, body):
    body.missions.running = [{"name": "follow"}]
    scripted.plan = [[act("stop_mission")]]
    rec = turn(make_core(), "Stop following me please and wait")
    assert body.missions.stopped == 1 and rec["results"] == ["stopped following"]


@pytest.mark.parametrize("said,skill,expected,phrase", [
    ("Keep watch while I'm out", act("sentry"), ("sentry", {}), "keeping watch"),
    ("Do a detective round", act("detective", 0, ""), ("detective", {}), "doing a detective round"),
    ("Let's play hide and seek", act("hide_and_seek"), ("hide_and_seek", {}), "playing hide and seek"),
])
def test_the_newer_missions_start_by_voice(make_core, scripted, body, said, skill, expected, phrase):
    scripted.plan = [[skill]]
    rec = turn(make_core(), said)
    assert body.missions.started == [expected] and rec["results"][0].startswith(f"I'm now {phrase}")


@pytest.mark.parametrize("said", ["Okay, that's enough.", "Never mind, stay where you are.", "You can stop now, thanks."])
def test_enough_stops_a_running_mission_whatever_the_planner_picked(make_core, scripted, body, said):
    body.missions.running = [{"name": "patrol"}]
    scripted.plan = [[act("patrol", 0, "")]]             # the model's pick: start it again
    rec = turn(make_core(), said)
    assert body.missions.stopped == 1 and body.missions.started == []
    assert rec["results"] == ["stopped the patrol"]


def test_enough_with_nothing_running_stops_nothing(make_core, scripted, body):
    scripted.plan = [[]]
    turn(make_core(), "That's enough about the weather, thanks.")
    assert body.missions.stopped == 0


def test_cancel_that_means_the_mission_when_no_timer_is_running(make_core, scripted, body):
    core = make_core()
    scripted.plan = [[act("go_home")], [act("cancel_timer", 0, "")]]
    turn(core, "Head home.")
    rec = turn(core, "Wait, cancel that.")
    assert rec["results"] == ["stopped going home"]


def test_cancel_mission_preserves_an_unrelated_timer(make_core, scripted, body):
    core = make_core()
    core.timers.set(600, "tea")
    body.missions.running = [{"name": "go_home"}]
    scripted.plan = [[act("go_home"), act("cancel_timer", 0, "home")]]
    turn(core, "Wait, cancel that, stay there.")
    assert body.missions.stopped == 1 and body.missions.started == []
    assert [timer.label for timer in core.timers.active()] == ["tea"]


def test_cancel_timer_only_during_a_mission(make_core, scripted, body):
    core = make_core()
    core.timers.set(600, "tea")
    body.missions.running = [{"name": "patrol"}]
    scripted.plan = [[act("stop_mission"), act("cancel_timer", 0, "tea")]]
    turn(core, "Please cancel my tea timer.")
    assert body.missions.stopped == 0 and not core.timers.active()


def test_explicit_cancel_of_mission_and_timer(make_core, scripted, body):
    core = make_core()
    core.timers.set(600, "tea")
    body.missions.running = [{"name": "follow"}]
    scripted.plan = [[act("stop_mission"), act("cancel_timer", 0, "tea")]]
    turn(core, "Stop following me and cancel the tea timer.")
    assert body.missions.stopped == 1 and not core.timers.active()


def test_the_planner_is_told_what_is_running(make_core, scripted, body):
    body.missions.running = [{"name": "follow"}]
    turn(make_core(), "How are you?")
    skills = next(c for c in scripted.calls if c.get("which") == "skills")
    assert skills["messages"][-1]["content"] == "(Running now: follow.) How are you?"
    wheels = next(c for c in scripted.calls if c.get("which") == "wheels")
    assert wheels["messages"][-1]["content"] == "How are you?"


def test_casual_check_in_and_rephrasing_report_actual_activity(make_core, scripted, body):
    core = make_core()
    body.robot.state.charging = True
    scripted.plan = [[act("go_home")], [act("remember", 0, "the user is asking")]]
    scripted.speak = [say("Go on."), say("Duly noted.")] * 2
    replies = [turn(core, t) for t in ("whats up?", "I am asking you whats up with you?")]
    assert all(r["results"] == ["I'm charging on the dock"] and "charg" in r["say"].lower() for r in replies)
    assert not body.missions.started and not core.facts.facts


def test_status_reads_current_mission_and_named_route(make_core, scripted, body):
    core = make_core()
    body.missions.running = [{"name": "patrol", "params": {"route": "Evening round"}}]
    rec = turn(core, "What are you up to right now?")
    assert rec["results"] == ["I'm currently patrolling along Evening round"]
    assert "patrol" in rec["say"].lower() or "round" in rec["say"].lower()
    assert not body.missions.started


def test_recent_move_comes_from_the_receipt_and_survives_a_chat_turn(make_core, scripted, body):
    core = make_core()
    scripted.plan = [[act("forward", 1)], [], [act("forward", 1)]]
    body.motion.results = [MoveResult(ok=False, done=0.2, asked=1, unit="m", reason="blocked")]
    turn(core, "Drive forward a metre.")
    turn(core, "Hello.")
    rec = turn(core, "How far did you just go?")
    assert rec["results"] == ["drove forward 0.2 of 1 m and stopped: something is in the way"]
    assert len(body.motion.moves()) == 1 and not rec["did"]
    core.reset()
    assert "haven't recorded" in turn(core, "How far did you just go?")["results"][0]


@pytest.mark.parametrize("pick", [[], [act("patrol", 0, "your rounds")], [act("look_around")]])
def test_do_your_rounds_uses_the_default_route(make_core, scripted, body, pick):
    scripted.plan = [pick]
    rec = turn(make_core(), "Could you please do your rounds?")
    assert body.missions.started == [("patrol", {})] and not rec["did"]


@pytest.mark.parametrize("text", ["Don't do your rounds.", "Did you do your rounds?", 'I said "do your rounds".'])
def test_mention_of_rounds_cannot_start_a_patrol(make_core, scripted, body, text):
    scripted.plan = [[act("patrol")]]
    turn(make_core(), text)
    assert not body.missions.started


# ── Stop: the fast path ─────────────────────────────────────────────────────

@pytest.mark.parametrize("text", ["stop", "Stop!", "Noir, stop!", "STOP STOP", "halt", "whoa", "stop moving",
                                  "hey noir stop now", "freeze", "emergency stop"])
def test_stop_words_stop_at_once_without_the_model(make_core, scripted, body, text):
    core = make_core()
    core.submit(text)
    assert ("stop", True) in body.motion.calls and body.missions.stopped == 1   # before any thread ran
    assert wait_for(lambda: core.rec.of("turn.say"))
    assert core.rec.of("turn.say")[0]["text"] == "Stopped."
    assert scripted.calls == []


@pytest.mark.parametrize("text", ["Don't stop believing", "Stop by the kitchen later", "bus stop", "Stop the timer"])
def test_not_a_stop(make_core, text):
    from src.core import STOP_WORDS
    assert not STOP_WORDS.match(text)


def test_stop_ends_a_move_in_progress(make_core, scripted, body):
    body.motion.hold = threading.Event()
    scripted.plan = [[act("forward", 2)]]
    scripted.speak = [say("Should never be said.")]
    core = make_core()
    first = core.submit("Drive forward two metres")
    assert wait_for(body.motion.started.is_set)
    core.submit("Noir, stop!")
    assert wait_for(lambda: any(e["text"] == "Stopped." for e in core.rec.of("turn.say")))
    assert core.turn(first)["say"] == ""                        # the cut-off turn says nothing
    assert body.motion.moves() == [("move", "noir", 2.0, 0.0)]
    assert [e["id"] for e in core.rec.of("turn.end")][0] == first


def test_stop_heard_by_voice_needs_no_wake_word(make_core, scripted, body):
    core = make_core()
    core.ear = FakeEar("stop!")
    core._on_utterance(np.zeros(8000, np.float32), {})
    assert wait_for(lambda: ("stop", True) in body.motion.calls)
    assert body.missions.stopped == 1


# ── Background work waits for him ───────────────────────────────────────────

def test_background_waits_until_the_line_is_spoken(make_core, scripted):
    seen = []
    core = make_core()
    core.voice._synth = lambda text, v: seen.append(core.brain.background_ok()) or (16000, np.zeros(160, np.float32))
    core.voice.attach(lambda payload: True)
    real = scripted.__call__
    core.brain.chat = lambda *a: seen.append(core.brain.background_ok()) or real(*a)
    assert core.brain.background_ok()
    turn(core, "Hi")
    assert seen and not any(seen)
    assert core.brain.background_ok()


# ── The voice out ───────────────────────────────────────────────────────────

def test_his_line_goes_to_the_speaker(make_core, scripted):
    scripted.speak = [say("First part. Second part.")]
    core = make_core()
    sent = []
    core.attach_audio(lambda payload: sent.append(payload) or True)
    rec = turn(core, "Talk to me")
    controls = [p for p in sent if isinstance(p, dict)]
    assert [c["type"] for c in controls] == ["audio", "audio", "audio_end"]
    assert [c["seq"] for c in controls[:2]] == [0, 1] and all(c["id"] == rec["id"] for c in controls)
    assert sum(isinstance(p, bytes) and p[:4] == b"RIFF" for p in sent) == 2
    assert rec["first_sound_ms"] is not None


def test_voice_states(make_core, scripted):
    core = make_core()
    core.attach_audio(lambda payload: True)
    turn(core, "Hi")
    states = [e["state"] for e in core.rec.of("voice")]
    assert states[:2] == ["thinking", "speaking"]


# ── Tools and sensor facts ──────────────────────────────────────────────────

def test_tool_result_goes_into_the_line(make_core, scripted):
    scripted.plan = [[act("calculate", 0, "17*23")]]
    scripted.speak = [say("391.")]
    rec = turn(make_core(), "What's 17 times 23?")
    assert rec["results"] == ["17*23 = 391"] and rec["say"] == "391."


def test_timer_set_check_cancel(make_core, scripted):
    core = make_core()
    scripted.plan = [[act("set_timer", 300, "pasta")]]
    turn(core, "Set a pasta timer for five minutes")
    assert [t.label for t in core.timers.active()] == ["pasta"]
    assert "Timers running: pasta" in core._context()
    scripted.plan = [[act("cancel_timer", 0, "pasta")]]
    rec = turn(core, "Cancel it")
    assert core.timers.active() == [] and rec["results"] == ["cancelled the pasta timer"]


def test_timer_pronoun_uses_completed_check_even_when_planners_choose_stop_mission(make_core, scripted, body):
    core = make_core()
    scripted.plan = [[act("set_timer", 120, "eggs")], [act("check_timers")], [act("stop_mission")]]
    turn(core, "Set a two minute timer for the eggs.")
    turn(core, "How long is left on it?")
    # A new timer and running mission are unrelated to the previously reported eggs timer.
    core.timers.set(600, "tea")
    body.missions.running = [{"name": "patrol"}]
    rec = turn(core, "Cancel it.")
    assert rec["results"] == ["cancelled the eggs timer"]
    assert [t.label for t in core.timers.active()] == ["tea"] and body.missions.stopped == 0


@pytest.mark.parametrize("request_text", ["Please cancel that.", "Cancel it for me, please.", "Cancel."])
def test_ambiguous_cancel_preserves_registered_actions(make_core, scripted, body, request_text):
    core = make_core()
    core.timers.set(600, "tea")
    body.missions.running = [{"name": "patrol"}]
    scripted.plan = [[], [act("stop_mission"), act("cancel_timer", 0, "all"), act("forward", 1)]]
    turn(core, "Hello!")
    rec = turn(core, request_text)
    assert "cancel" in rec["say"].lower() and rec["say"].endswith("?")
    assert body.missions.stopped == 0 and not body.motion.moves() and len(core.timers.active()) == 1


def test_identical_timer_labels_cannot_redirect_cancellation(make_core, scripted):
    core = make_core()
    scripted.plan = [[act("set_timer", 120, "tea")], []]
    turn(core, "Set a two minute tea timer.")
    original = core.timers.active()[0]
    core.timers.cancel(timer_id=original.id)
    replacement, _ = core.timers.set(600, "tea")
    rec = turn(core, "Cancel it.")
    assert rec["results"] == ["that timer is no longer running"]
    assert core.timers.active() == [replacement]


def test_asking_about_multiple_timers_has_no_single_referent(make_core, scripted):
    core = make_core()
    core.timers.set(600, "tea")
    core.timers.set(900, "eggs")
    scripted.plan = [[act("check_timers")], [act("cancel_timer", 0, "all")]]
    turn(core, "How long is left on my timers?")
    rec = turn(core, "Cancel it.")
    assert len(core.timers.active()) == 2 and rec["results"] == ["What would you like me to cancel?"]


def test_timer_rings_out_loud(make_core):
    core = make_core()
    core.timers.set(0.2, "tea")
    assert wait_for(lambda: core.rec.of("turn.say"), 3)
    assert "tea" in core.rec.of("turn.say")[0]["text"] or "Time's up" in core.rec.of("turn.say")[0]["text"]


def test_facts_remembered_and_forgotten_on_disk(make_core, scripted, tmp_path):
    core = make_core()
    scripted.plan = [[act("remember", 0, "Their name is Sam")]]
    turn(core, "My name is Sam, remember it")
    assert (tmp_path / "facts.json").read_text().count("Their name is Sam") == 1
    turn(core, "What's my name?")
    assert any("Their name is Sam" in m["content"] for m in scripted.speaks()[-1]["messages"] if m["role"] == "system")
    scripted.plan = [[act("forget", 0, "name")]]
    turn(core, "Forget my name")
    assert core.facts.facts == []


@pytest.mark.parametrize("do,said,expected", [
    ("flip_coin", "flip a coin", "the coin landed on"), ("roll_dice", "roll a die", "on a 6-sided die"),
    ("pick_number", "pick a number up to 100", "(from 1 to 100)")])
def test_chance_tools_use_the_users_numbers(make_core, scripted, do, said, expected):
    scripted.plan = [[act(do, 42)]] if "100" in said else [[act(do)]]
    assert expected in turn(make_core(), said)["results"][0]


def test_volume(make_core, scripted):
    core = make_core()
    scripted.plan = [[act("volume_up")]]
    turn(core, "Louder")
    assert core.settings.volume == 1.0 and core.voice.volume == 1.0
    scripted.plan = [[act("volume_down")]]
    turn(core, "Quieter")
    assert core.settings.volume == 0.75


@pytest.mark.parametrize("said,expected", [
    ("How far is the wall?", "the nearest thing ahead is 1.2 m away"),
    ("How far away is the thing in front of you?", "the nearest thing ahead is 1.2 m away"),
    ("What's your battery?", "battery is at 80%"),
])
def test_sensor_facts_without_the_model(make_core, scripted, said, expected):
    assert expected in turn(make_core(), said)["results"]


def test_no_range_reading_is_said_as_such(make_core, scripted, body):
    body.robot.state.range_m = None
    scripted.speak = [say("About a metre."), say("Not far.")]
    rec = turn(make_core(), "How far is the wall?")
    assert rec["results"] == ["no range reading right now"] and "no range reading" in rec["say"].lower()


def test_distance_driven_from_odometry(make_core, scripted, body):
    from src.contracts import Sensors
    core = make_core()
    core._driven, core._last_xy = 0.0, None
    for x, y in ((0, 0), (0.2, 0), (0.4, 0), (0.4, 0.3), (5.0, 5.0), (5.1, 5.0)):   # the jump to 5, 5 is ignored
        core._odometer_tick(Sensors(x=x, y=y, odom_ok=True))
    body.robot.state.x, body.robot.state.y = 5.1, 5.0
    rec = turn(core, "How far have you driven?")
    assert rec["results"][0].startswith("driven 0.8 m since I started") and "from where I started" in rec["results"][0]


def test_time_is_the_real_clock(make_core, scripted):
    from datetime import datetime
    from src.tools import clock
    rec = turn(make_core(), "What time is it?")
    assert rec["results"] == [f"the time is {clock(datetime.now())}"]


def test_context_tells_him_about_his_body(make_core, scripted, body):
    body.robot.state.battery_pct = 12
    turn(make_core(), "Hello there")
    content = scripted.speaks()[0]["messages"][-2]["content"]
    assert "Battery 12%" in content and "LOW" in content and "1.2 m away" in content


def test_say_that_again_with_nothing_said_moves_nothing(make_core, scripted, body):
    scripted.plan = [[act("turn_left", 90)]]             # what the model made of "again"
    rec = turn(make_core(), "Say that again?")
    assert rec["say"] == "I haven't said anything yet." and body.motion.moves() == []
    assert scripted.calls == []


def test_say_that_again_repeats_exactly_without_the_model(make_core, scripted):
    scripted.speak = [say("Nothing moved in the hall.")]
    core = make_core()
    turn(core, "Anything new?")
    calls = len(scripted.calls)
    rec = turn(core, "Sorry, can you say that again?")
    assert rec["say"] == "Nothing moved in the hall." and len(scripted.calls) == calls


def test_reset_forgets_the_conversation(make_core, scripted):
    core = make_core()
    turn(core, "Hi")
    core.reset()
    assert core.agent.history == [] and core.agent.last is None


# ── The worker ──────────────────────────────────────────────────────────────

def test_submit_returns_an_id_and_runs_on_the_worker(make_core, scripted):
    core = make_core()
    turn_id = core.submit("Hi")
    assert isinstance(turn_id, str) and turn_id
    assert wait_for(lambda: core.turn(turn_id) and core.rec.of("turn.end"))
    assert core.turns[-1]["id"] == turn_id


def test_a_crashing_turn_does_not_kill_the_worker(make_core, scripted):
    core = make_core()
    real = core.agent.plan
    boom = {"n": 0}

    def flaky(*a, **k):
        boom["n"] += 1
        if boom["n"] == 1:
            raise RuntimeError("bug")
        return real(*a, **k)

    core.agent.plan = flaky
    core.submit("one")
    assert wait_for(lambda: core.rec.of("notice"))
    core.submit("two")
    assert wait_for(lambda: core.turns and core.turns[-1]["text"] == "two" and core.turns[-1]["say"])


def test_say_for_missions(make_core):
    core = make_core()
    core.say("Found Alice in the hall.")
    assert core.rec.of("turn.say")[-1]["text"] == "Found Alice in the hall."
    core.say("Patrol done.", wait=False)
    assert wait_for(lambda: core.rec.of("turn.say")[-1]["text"] == "Patrol done.")


def test_settings_apply_live(make_core, tmp_path):
    core = make_core()
    changed = core.apply_settings({"wake_word": "Rover", "volume": 0.3, "voice": "female-british-english"})
    assert set(changed) == {"wake_word", "volume", "voice"}
    assert core.voice.volume == 0.3 and core.voice.voice == "female-british-english"
    assert core._gate("Rover, turn left", {}) == "turn left"
    assert (tmp_path / "settings.json").exists()


# ── Ears and the wake gate ──────────────────────────────────────────────────

class FakeEar:
    def __init__(self, text):
        self.text = text

    def transcribe(self, audio):
        return self.text


def test_utterance_to_turn(make_core, scripted):
    core = make_core()
    core.ear = FakeEar("Hey Noir, turn left")
    scripted.plan = [[act("turn_left", 90)]]
    core._on_utterance(np.zeros(8000, np.float32), {"ended_at": time.time()})
    assert wait_for(lambda: core.turns and core.turns[-1]["text"] == "turn left" and core.rec.of("turn.end"))
    rec = core.turns[-1]
    assert rec["source"] == "voice" and rec["steps"][0]["key"] == "ear"


def test_not_addressed_is_ignored(make_core, scripted):
    core = make_core()
    core.ear = FakeEar("so anyway the meeting is at noon")
    core._on_utterance(np.zeros(8000, np.float32), {})
    assert wait_for(lambda: core.ignored)
    time.sleep(0.1)
    assert core.turns == [] and core.voice_state["state"] == "idle"


def test_bare_name_is_a_summons_without_the_model(make_core, scripted):
    core = make_core()
    core.ear = FakeEar("Noir?")
    core._on_utterance(np.zeros(8000, np.float32), {})
    assert wait_for(lambda: core.rec.of("turn.say"))
    assert scripted.calls == []


def test_gate(make_core):
    core = make_core()
    assert core._gate("Noir, turn left", {}) == "turn left"
    assert core._gate("turn left", {}) is None and core.ignored[-1]["text"] == "turn left"
    assert core._gate("turn left", {"push_to_talk": True}) == "turn left"
    assert core._gate("Noir, turn left", {"push_to_talk": True}) == "turn left"
    core.follow_until = time.time() + 5
    assert core._gate("and now the other way", {}) == "and now the other way"
    assert core._gate("   ", {"push_to_talk": True}) is None


def test_ignored_list_is_capped_and_flags_near_misses(make_core):
    core = make_core()
    for i in range(20):
        core._gate(f"random chatter {i}", {})
    core._gate("I asked noire yesterday", {})
    assert len(core.ignored) == 12 and core.ignored[-1]["near"] >= 0.8


def test_mic_closed_only_while_speaking(make_core, scripted):
    core = make_core()
    seen = []
    core.voice._synth = lambda text, v: seen.append(core.listener.enabled) or (16000, np.zeros(160, np.float32))
    core.attach_audio(lambda payload: True)
    turn(core, "Hi")
    assert seen == [False] and core.listener.enabled

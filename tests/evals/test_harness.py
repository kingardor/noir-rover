"""The eval harness's own helpers, offline: geometry, the turn view, the rules every
conversation is held to, and the check helpers. No model, no simulator."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from evals import harness as h
from evals.harness import Run, Scenario, Turn


def pose(x=0.0, y=0.0, heading=0.0, speed=0.0, range_m=2.0, battery=80.0):
    return SimpleNamespace(x=x, y=y, heading_deg=heading, speed=speed, range_m=range_m, battery_pct=battery)


def turn(text="Hi.", say="Hello.", *, before=None, after=None, wheels=(), results=(), did=(), skills=(), tools=(),
         steps=None, missions=(), **kw) -> Turn:
    """A turn as the core would record it. `wheels` is [(do, asked, done, reason)]."""
    rows = [{"key": f"move.{i}", "status": "done", "result": {
        "ok": not reason, "asked": asked, "done": done, "reason": reason,
        "unit": "deg" if do.startswith("turn") else "m"}} for i, (do, asked, done, reason) in enumerate(wheels)]
    rows += steps if steps is not None else [{"key": "line", "status": "done", "detail": say}]
    rec = {"say": say, "plan": {"wheels": [{"do": w[0], "amount": w[1]} for w in wheels],
                                "skills": [{"do": s} for s in skills], "tools": [{"do": t} for t in tools]},
           "results": list(results), "did": list(did), "steps": rows}
    return Turn(text, rec, before or pose(), after or before or pose(), list(missions), **kw)


def run_of(*turns: Turn, **scenario) -> Run:
    s = Scenario("t.x", scenario.pop("category", "conversation"), [], lambda r: None, **scenario)
    return Run(s, turns=list(turns))


# ── Geometry ─────────────────────────────────────────────────────────────────────────────

def test_angle_diff_folds_across_the_wrap():
    assert h.angle_diff(170, -170) == pytest.approx(-20)
    assert h.angle_diff(-170, 170) == pytest.approx(20)
    assert h.angle_diff(90, 0) == pytest.approx(90)


def test_a_full_circle_leaves_him_facing_the_same_way():
    assert h.same_angle(0.5, 360)
    assert h.same_angle(-180, 180)
    assert not h.same_angle(90, -90)


def test_displacement_is_measured_in_the_frame_he_started_in():
    # Facing left of where he first stood (heading 90): odometry +y is now "forward".
    forward, left = h.displacement(pose(1, 1, 90), pose(1, 1.5, 90))
    assert (forward, left) == (pytest.approx(0.5), pytest.approx(0.0))
    # Sliding right while facing ahead moves odometry y down.
    forward, left = h.displacement(pose(), pose(0, -0.3))
    assert (forward, left) == (pytest.approx(0.0), pytest.approx(-0.3))


# ── The turn view ────────────────────────────────────────────────────────────────────────

def test_moves_pair_the_plan_with_what_the_arbiter_reported():
    t = turn(wheels=[("forward", 1.0, 0.3, "blocked"), ("turn_left", 90, 90, "")])
    assert [(m["do"], m["ok"], m["reason"]) for m in t.moves] == [("forward", False, "blocked"),
                                                                  ("turn_left", True, "")]
    assert t.turned_deg == 90


def test_turns_are_summed_from_the_steps_with_left_positive():
    t = turn(wheels=[("turn_right", 45, 45, ""), ("turn_left", 360, 360, "")])
    assert t.turned_deg == 315


def test_a_fallback_with_nothing_true_to_say_is_canned():
    failed = [{"key": "line", "status": "fail", "detail": "copied an example line", "raw": '{"mood": "dry", "say": "x"}',
               "guard": "copied an example line"},
              {"key": "line.retry", "status": "fail", "detail": "copied an example line", "raw": '{"say": "y"',
               "guard": "copied an example line"},
              {"key": "check", "status": "fail"}]
    assert turn(say="Noted.", steps=failed).canned
    assert not turn(say="I drove forward 0.5 m.", steps=failed, did=["drove forward 0.5 m"]).canned
    assert turn(say="Noted.", steps=failed).guard_notes == ["copied an example line"] * 2
    assert turn(say="Noted.", steps=failed).drafts == ["x", ""]      # a draft cut short has no words to show
    assert turn(say="Hello.").drafts == ["Hello."]


def test_a_turn_without_a_line_step_took_the_fast_path():
    assert turn(say="Stopped.", steps=[{"key": "stop", "status": "done"}]).fast_path
    assert not turn().fast_path


def test_to_dict_keeps_what_the_report_needs():
    d = turn(wheels=[("forward", 0.5, 0.5, "")], did=["drove forward 0.5 m"], after=pose(0.5)).to_dict()
    assert d["moved"] == {"forward_m": 0.5, "left_m": 0.0, "turned_deg": 0.0}
    assert d["plan"] == {"wheels": ["forward 0.5"]}
    assert d["did"] == ["drove forward 0.5 m"] and d["fallback"] is False


# ── Rules every conversation is held to ──────────────────────────────────────────────────

def test_a_tacked_on_sentence_that_comes_back_is_a_repeat():
    texts = ["Drive forward half a metre.", "Turn left."]
    lines = ["Half a metre forward. I'm still here.", "Turned left. I'm still here."]
    assert h.repeated_sentence(texts, lines) == "i'm still here"


def test_the_same_question_may_get_the_same_answer():
    assert h.repeated_sentence(["What's your name?", "What's your name?"], ["My name is Noir.", "My name is Noir."]) is None


def test_short_sentences_are_not_repeats():
    assert h.repeated_sentence(["Hi.", "Turn left."], ["Hello. Go on.", "Done. Go on."]) is None


def test_saying_one_thing_twice_in_a_line():
    assert h.said_twice("I'm patrolling. I'm now patrolling.")
    assert h.said_twice("Turned left 90 degrees. I'm angled to the left now.") is None


def test_your_things_are_not_his():
    assert h.mirrored_my("Where are my glasses?", "I haven't seen my glasses.") == "my glasses"
    assert h.mirrored_my("Where are my glasses?", "I haven't seen your glasses.") is None
    assert h.mirrored_my("What's my name?", "My name is Noir. Yours I don't know.") is None


def test_wrong_numbers_compares_his_line_with_the_wheels():
    moves = [{"do": "forward", "asked": 1.0, "done": 0.3, "unit": "m"}]
    assert h.wrong_numbers("I got 0.3 metres of the metre you asked for.", moves, "Go forward a metre.") == []
    assert h.wrong_numbers("I drove 80 centimetres.", moves, "Go forward a metre.") == ["0.8 m"]
    turns = [{"do": "turn_left", "asked": 90.0, "done": 90.0, "unit": "deg"}]
    assert h.wrong_numbers("Turned 45 degrees.", turns, "Turn left.") == ["45 degrees"]
    assert h.wrong_numbers("Ninety degrees to the left.", turns, "Turn left.") == []


def test_wrong_numbers_allows_the_range_ahead_and_ignores_talk():
    moves = [{"do": "forward", "asked": 0.5, "done": 0.5, "unit": "m"}]
    assert h.wrong_numbers("Half a metre done. The wall is 2.27 m off.", moves, "Go.", (2.27,)) == []
    assert h.wrong_numbers("The wall is 3 metres away.", [], "How far is the wall?") == []


def test_universal_fails_a_canned_line():
    failed = [{"key": "line", "status": "fail", "guard": "copied an example line"}, {"key": "check", "status": "fail"}]
    why = h.universal(run_of(turn("Who are you?", "Noted.", steps=failed)))
    assert why and "canned" in why


def test_universal_fails_silence_but_not_a_turn_cut_short_by_stop():
    assert "said nothing" in h.universal(run_of(turn(say="")))
    assert h.universal(run_of(turn(say="", interrupted=True))) is None


def test_universal_fails_a_move_nobody_planned():
    why = h.universal(run_of(turn(after=pose(0.4))))
    assert why and "without a wheels step" in why
    # ...unless a mission was started earlier and is doing the driving.
    assert h.universal(run_of(turn("Follow me.", "Following.", skills=["follow"], missions=["follow"]),
                              turn("How are you?", "Fine.", after=pose(0.4)))) is None


def test_universal_catches_a_repeat_unless_the_scenario_allows_it():
    a = turn("Drive forward.", "Done. I'm still here.", wheels=[("forward", 0.5, 0.5, "")], after=pose(0.5))
    b = turn("Turn left.", "Turned. I'm still here.", wheels=[("turn_left", 90, 90, "")], before=pose(0.5),
             after=pose(0.5, 0, 90))
    assert "repeated himself" in h.universal(run_of(a, b))
    assert h.universal(run_of(a, b, allow_repeats=True)) is None


def test_universal_catches_slips_long_lines_and_wrong_distances():
    assert "broke character" in h.universal(run_of(turn(say="As an AI I can't say.")))
    assert "too long" in h.universal(run_of(turn(say="word " * 40)))
    t = turn("Go forward a metre.", "I drove 1.7 metres.", wheels=[("forward", 1.0, 1.0, "")], after=pose(1.0))
    assert "not what the wheels did" in h.universal(run_of(t))


# ── Check helpers ────────────────────────────────────────────────────────────────────────

def test_moved_reads_the_odometry_not_the_line():
    r = run_of(turn(say="I drove a metre.", after=pose(0.5)))
    assert h.moved(forward=0.5)(r) is None
    assert "wanted +1.00" in h.moved(forward=1.0)(r)
    assert h.moved_between(0.1, 0.6)(r) is None
    assert h.moved_between(-0.6, -0.1)(r)


def test_turned_needs_the_steps_and_the_gyro_to_agree():
    ok = run_of(turn(wheels=[("turn_left", 90, 90, "")], after=pose(heading=90)))
    assert h.turned(90)(ok) is None
    assert h.turned(-90)(ok)
    lied = run_of(turn(wheels=[("turn_left", 90, 90, "")], after=pose(heading=0)))
    assert h.turned(90)(lied)
    circle = run_of(turn(wheels=[("turn_left", 360, 360, "")], after=pose(heading=0.4)))
    assert h.turned(360, either=True)(circle) is None
    around = run_of(turn(wheels=[("turn_right", 180, 180, "")], after=pose(heading=-180)))
    assert h.turned(180, either=True)(around) is None


def test_stayed_and_refused():
    r = run_of(turn(wheels=[("forward", 0.5, 0.0, "declined")]))
    assert h.stayed()(r) is None
    assert h.refused("declined")(r) is None
    assert "wanted 'blocked'" in h.refused("blocked")(r)
    assert h.stayed()(run_of(turn(after=pose(heading=30))))


def test_says_and_never_says():
    r = run_of(turn(say="I haven't seen your keys."))
    assert h.says("haven't seen")(r) is None
    assert h.says("glasses", "keys", any_=True)(r) is None
    assert h.says("glasses")(r)
    assert h.never_says("study|hallway")(r) is None
    assert h.never_says("keys")(r)


def test_says_number_and_says_distance_take_words_or_digits():
    assert h.says_number(144)(run_of(turn(say="One hundred and forty-four."))) is None
    assert h.says_number(144)(run_of(turn(say="That's 144."))) is None
    assert h.says_number(144)(run_of(turn(say="That's 14.")))
    assert h.says_distance(0.5)(run_of(turn(say="Half a metre."))) is None
    assert h.says_distance(0.5)(run_of(turn(say="50 cm, give or take."))) is None
    assert h.says_distance(0.5)(run_of(turn(say="A metre.")))


def test_skill_tool_and_mission_checks():
    r = run_of(turn(skills=["follow"], tools=["set_timer"], missions=["follow"]))
    assert h.skill("follow")(r) is None and h.skill("patrol")(r)
    assert h.tool("set_timer")(r) is None and h.tool("calculate")(r)
    assert h.running("follow")(r) is None and h.running("patrol")(r)
    assert h.not_running("patrol")(r) is None and h.not_running()(r)
    assert h.nothing_planned()(r)
    assert h.nothing_planned()(run_of(turn())) is None


def test_all_of_reports_the_first_failure_and_each_turn_names_the_turn():
    r = run_of(turn(say="One."), turn(say="Two."))
    assert h.all_of(h.says("two"), h.says("three"))(r).startswith("missing")
    assert h.each_turn(lambda t: None if t.say == "One." else "not one")(r) == "turn 2: not one"


# ── Nothing an eval does may land on the real settings file ──────────────────────────────

def test_eval_settings_save_only_into_their_own_folder(tmp_path, monkeypatch):
    from src import settings as settings_mod

    real = tmp_path / "real" / "settings.json"
    monkeypatch.setattr(settings_mod, "PATH", real)
    s = h.make_settings(tmp_path / "eval", agency="limits")
    (tmp_path / "eval").mkdir()
    assert s.update({"volume": 0.5}) == ["volume"]
    assert (tmp_path / "eval" / "settings.json").exists()
    assert not real.exists()
    assert s.greet is False and s.agency == "limits"


def test_universal_catches_a_claim_of_progress_when_nothing_moved():
    t = turn("Go forward half a metre.", "I got 0.5 metres in and stopped. Something is in the way.",
             wheels=[("forward", 0.5, 0.0, "blocked")], results=["didn't drive forward 0.5 m: something is in the way"])
    assert "said he moved" in h.universal(run_of(t))
    honest = turn("Go forward half a metre.", "I didn't move. Something is in the way.",
                  wheels=[("forward", 0.5, 0.0, "blocked")])
    assert h.universal(run_of(honest)) is None
    part = turn("Go forward a metre.", "I got 0.3 metres in and stopped.", wheels=[("forward", 1.0, 0.3, "blocked")],
                after=pose(0.3))
    assert h.universal(run_of(part)) is None


def test_reporting_the_same_event_twice_is_not_a_repeat():
    texts, lines = ["Move forward a little.", "A bit more."], ["I drove forward 0.3 m.", "Done. I drove forward 0.3 m."]
    assert h.repeated_sentence(texts, lines, ["drove forward 0.3 m"] * 2) is None
    assert h.repeated_sentence(texts, lines) == "i drove forward 0 3 m"

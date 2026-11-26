"""Timers, facts, arithmetic, chance, the clock, and the user's distances and angles (src/tools.py)."""

from __future__ import annotations

import time
from datetime import datetime

import pytest

from src import tools
from src.contracts import MoveResult


# ── Arithmetic ──────────────────────────────────────────────────────────────

@pytest.mark.parametrize("expr,result", [
    ("17*23", "391"), ("15% of 80", "12"), ("2^10", "1,024"), ("sqrt(144)", "12"), ("1,200 / 4", "300"),
    ("12 x 3", "36"), ("100 divided by 8", "12.5"), ("what is 5 plus 7", "12"), ("(3+4)*2", "14"),
    ("10 - 15", "-5"), ("7 % 3", "1"), ("0.1 + 0.2", "0.3"), ("1/3", "0.3333"), ("2 ** 0.5", "1.4142"),
    ("12345678 * 9", "111,111,102"), ("pi * 2", "6.2832"), ("round(2.567, 1)", "2.6"),
])
def test_calculate(expr, result):
    assert tools.calculate(expr).endswith(f"= {result}")


@pytest.mark.parametrize("expr", ["__import__('os').system('ls')", "open('/etc/passwd')", "9**99999",
                                  "lambda: 1", "[1,2,3]", "x + 1", "", "hello", "True + 1"])
def test_calculate_refuses_anything_but_arithmetic(expr):
    assert tools.calculate(expr).startswith("couldn't work out")


def test_divide_by_zero():
    assert tools.calculate("5/0") == "can't divide by zero"


# ── Chance ──────────────────────────────────────────────────────────────────

def test_coin_is_fair_ish():
    heads = sum("heads" in tools.flip_coin() for _ in range(400))
    assert 140 < heads < 260


@pytest.mark.parametrize("sides", [6, 20, 2])
def test_dice_in_range(sides):
    for _ in range(100):
        assert 1 <= int(tools.roll_dice(sides).split()[2]) <= sides


def test_dice_bad_sides_default_to_six():
    assert "6-sided" in tools.roll_dice(0) and "6-sided" in tools.roll_dice(99999)


def test_pick_number():
    for _ in range(50):
        assert 1 <= int(tools.pick_number(5).split()[1]) <= 5


# ── Clock ───────────────────────────────────────────────────────────────────

def test_now_phrase():
    assert tools.now_phrase(datetime(2026, 11, 26, 19, 5)) == "It is Thursday 26 November 2026, 7:05 pm."
    assert tools.now_phrase(datetime(2026, 1, 1, 0, 30)).endswith("12:30 am.")


@pytest.mark.parametrize("then,expected", [
    (datetime(2026, 11, 26, 19, 4, 30), "just now"),
    (datetime(2026, 11, 26, 15, 14), "today at 3:14 pm"),
    (datetime(2026, 11, 25, 9, 2), "yesterday at 9:02 am"),
    (datetime(2026, 11, 23, 18, 40), "on Monday at 6:40 pm"),
    (datetime(2026, 11, 12, 8, 0), "on 12 November at 8:00 am"),
])
def test_when_phrase(then, expected):
    assert tools.when_phrase(then.timestamp(), datetime(2026, 11, 26, 19, 5)) == expected


@pytest.mark.parametrize("s,text", [(5, "5 seconds"), (60, "1 minute"), (90, "1 minute 30 seconds"),
                                    (3600, "1 hour"), (3725, "1 hour 2 minutes 5 seconds"), (0.4, "0 seconds")])
def test_say_duration(s, text):
    assert tools.say_duration(s) == text


def test_parse_duration_with_words():
    assert tools.parse_duration("set a timer for ten minutes") == 600
    assert tools.parse_duration("1 hour 30 minutes") == 5400


# ── Distances and angles the user said ──────────────────────────────────────

@pytest.mark.parametrize("text,metres", [
    ("drive forward half a metre", [0.5]),
    ("go 30 cm", [0.3]),
    ("forward one metre then back twenty centimetres", [1.0, 0.2]),
    ("move a meter and a half", [1.5]),
    ("one and a half metres", [1.5]),
    ("zero point five metres", [0.5]),
    ("two feet", [0.61]),
    ("go 2 m", [2.0]),
    ("turn left", []),
    ("wait 5 minutes", []),
])
def test_said_distances(text, metres):
    assert tools.said_distances(text) == pytest.approx(metres, abs=0.01)


@pytest.mark.parametrize("text,degrees", [
    ("turn 45 degrees", [45.0]), ("rotate forty five degrees", [45.0]), ("turn around", [180.0]),
    ("spin a full circle", [360.0]), ("a quarter turn", [90.0]), ("turn left", []), ("turn 30° then 60°", [30, 60]),
])
def test_said_angles(text, degrees):
    assert tools.said_angles(text) == degrees


# ── Moves in words ──────────────────────────────────────────────────────────

@pytest.mark.parametrize("do,amount,result,phrase", [
    ("forward", 0.5, MoveResult(ok=True, done=0.5, asked=0.5), "drove forward 0.5 m"),
    ("turn_left", 90, MoveResult(ok=True, done=88, asked=90, unit="deg"), "turned left 88 degrees"),
    ("forward", 0.5, MoveResult(ok=False, done=0.2, asked=0.5, reason="blocked"),
     "drove forward 0.2 of 0.5 m and stopped: something is in the way"),
    ("forward", 0.5, MoveResult(ok=False, done=0.0, asked=0.5, reason="blocked"),
     "didn't drive forward 0.5 m: something is in the way"),
    ("back", 1, MoveResult(ok=False, done=0.4, asked=1, reason="stopped"),
     "backed up 0.4 of 1 m and stopped because Stop was pressed"),
    ("slide_left", 0.3, MoveResult(ok=False, done=0.1, asked=0.3, reason="taken"),
     "slid left 0.1 of 0.3 m and stopped: you took the wheel"),
    ("turn_right", 90, MoveResult(ok=False, done=0, asked=90, unit="deg", reason="declined"),
     "didn't turn right 90 degrees: you said no"),
    ("forward", 0.5, MoveResult(ok=False, reason="not allowed"),
     "didn't drive forward 0.5 m: I'm not allowed to drive on my own right now"),
    ("turn_left", 90, MoveResult(ok=False, done=10, unit="deg", reason="failed"),
     "tried to turn left 90 degrees but the move failed after 10 degrees"),
])
def test_move_phrase(do, amount, result, phrase):
    assert tools.move_phrase(do, amount, result) == phrase


# ── Timers ──────────────────────────────────────────────────────────────────

@pytest.fixture
def timers():
    rang = []
    t = tools.Timers(on_done=rang.append)
    yield t, rang
    t.close()


def test_timer_rings(timers):
    t, rang = timers
    timer, err = t.set(0.1, "tea")
    assert timer and not err and t.active() == [timer]
    end = time.time() + 2
    while not rang and time.time() < end:
        time.sleep(0.02)
    assert [r.label for r in rang] == ["tea"] and t.active() == []


@pytest.mark.parametrize("seconds,err", [(0, "no duration given"), (-5, "no duration given"),
                                         (90000, "longer than a day")])
def test_timer_limits(timers, seconds, err):
    assert timers[0].set(seconds, "x") == (None, err)


def test_timer_count_limit(timers):
    t, _ = timers
    for i in range(tools.MAX_TIMERS):
        t.set(600, f"t{i}")
    assert t.set(600, "one too many")[0] is None


def test_cancel_by_label_only_and_all(timers):
    t, _ = timers
    t.set(600, "pasta"), t.set(900, "laundry")
    assert t.cancel("") == []                                   # ambiguous: nothing
    assert [g.label for g in t.cancel("the pasta one")] == ["pasta"]
    assert len(t.cancel("")) == 1                               # the only one left
    t.set(600, "a"), t.set(900, "b")
    assert len(t.cancel("all")) == 2 and t.active() == []


def test_describe(timers):
    t, _ = timers
    assert t.describe() == "no timers running"
    t.set(125, "eggs")
    assert t.describe().startswith("eggs: 2 minutes")


# ── Facts ───────────────────────────────────────────────────────────────────

def test_facts_persist(tmp_path):
    f = tools.Facts(tmp_path / "data" / "facts.json")
    f.remember("Their name is Sam")
    f.remember("They like green tea.")
    assert tools.Facts(tmp_path / "data" / "facts.json").facts == ["Their name is Sam", "They like green tea"]


def test_newer_fact_on_same_subject_replaces(tmp_path):
    f = tools.Facts(tmp_path / "f.json")
    f.remember("My name is Sam")
    f.remember("My name is Alex")
    assert f.facts == ["My name is Alex"]


def test_forget(tmp_path):
    f = tools.Facts(tmp_path / "f.json")
    f.remember("Their dog is called Biscuit")
    f.remember("They work as a nurse")
    assert "Biscuit" in f.forget("my dog") and f.facts == ["They work as a nurse"]
    assert f.forget("quantum physics").startswith("nothing matching")
    assert f.forget("everything") == "forgot all 1 facts" and f.facts == []


def test_corrupt_facts_file_starts_empty(tmp_path):
    (tmp_path / "f.json").write_text("{not json")
    assert tools.Facts(tmp_path / "f.json").facts == []

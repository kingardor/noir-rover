"""The arbiter, one rule at a time, against a recording body and against the simulator."""

from __future__ import annotations

import math
import threading
import time

import pytest

from src.contracts import GEARS, MAX_LINEAR, MAX_TURN, STEP_M
from src.motion import Arbiter, Limits

from .conftest import RecordingBus, RecordingRobot, wait_until


def twists(robot: RecordingRobot) -> list[tuple[float, float, float]]:
    return [c[1:4] for c in robot.named("twist")]


def in_thread(fn, *args, **kwargs) -> tuple[threading.Thread, dict]:
    out: dict = {}
    t = threading.Thread(target=lambda: out.setdefault("r", fn(*args, **kwargs)), daemon=True)
    t.start()
    return t, out


# ── 1. Priority and the 1.5 s yield ───────────────────────────────────────────────────────

def test_a_lower_source_waits_while_a_higher_one_drove_recently(arb, fake, clock):
    assert arb.drive("you", 0.5, 0, 0)
    clock.advance(1.0)
    assert not arb.drive("noir", 1, 0, 0)
    assert not arb.drive("mission", 1, 0, 0)
    assert arb.state().wheel == "you"
    clock.advance(0.6)                                  # 1.6 s since you let go
    assert arb.drive("noir", 1, 0, 0)
    assert not arb.drive("mission", 1, 0, 0)            # Noir outranks a mission too
    assert arb.drive("you", 1, 0, 0)                    # and you outrank Noir at once
    assert arb.state().wheel == "you"


def test_a_lower_source_cannot_start_a_precise_move_either(arb, fake, clock):
    arb.drive("you", 0, 0, 0.5)
    clock.advance(1.0)
    r = arb.move("noir", 0.5)
    assert not r.ok and r.reason == "taken"
    assert arb.turn("mission", 30).reason == "taken"
    assert fake.named("move_precise") == [] and fake.named("turn_precise") == []
    clock.advance(0.6)
    assert arb.move("noir", 0.5).ok


def test_the_wheel_comes_free_after_the_yield(arb, clock):
    arb.drive("mission", 1, 0, 0)
    assert arb.state().wheel == "mission"
    clock.advance(1.6)
    assert arb.state().wheel is None


def test_a_new_move_waits_for_the_wheel_once_you_let_go(fake, bus, clock):
    """Hand-drive, let go, ask him to move: the move waits out the rest of the yield and runs."""
    waited = []
    arb = Arbiter(fake, bus, Limits(agency="limits"), clock=clock,
                  sleep=lambda s: (waited.append(s), clock.advance(s)))
    arb.drive("you", 0, 0, 0.5)
    clock.advance(1.0)                                  # 0.5 s of the yield left
    r = arb.move("noir", 0.3)
    assert r.ok and waited and 0.5 <= waited[0] <= 0.6
    assert fake.named("move_precise")


def test_a_new_move_is_still_refused_while_you_keep_driving(fake, bus, clock):
    arb = Arbiter(fake, bus, Limits(agency="limits"), clock=clock)

    def keep_driving(s):                                # you are still on the keys during the wait
        clock.advance(s)
        arb.drive("you", 0, 0, 0.5)

    arb.sleep = keep_driving
    arb.drive("you", 0, 0, 0.5)
    assert arb.move("noir", 0.3).reason == "taken"
    assert fake.named("move_precise") == []


# ── 2. Stop ───────────────────────────────────────────────────────────────────────────────

def test_stop_latches_until_release(arb, fake):
    arb.stop()
    assert fake.named("halt")
    assert arb.state().latched
    for source in ("you", "noir", "mission"):
        assert not arb.drive(source, 1, 0, 0)
        assert arb.move(source, 0.3).reason == "stopped"
        assert arb.turn(source, 20).reason == "stopped"
    assert twists(fake) == [] and fake.named("move_precise") == []
    arb.release()
    assert not arb.state().latched
    assert arb.drive("you", 1, 0, 0)


def test_stop_ends_a_running_move_with_stopped(fake, bus, clock):
    fake.step_s = 2.0
    arb = Arbiter(fake, bus, Limits(agency="limits"), clock=clock)
    t, out = in_thread(arb.move, "noir", 1.0)
    assert fake.in_step.wait(1.0)
    started = time.monotonic()
    arb.stop()
    t.join(1.0)
    assert time.monotonic() - started < 0.5
    r = out["r"]
    assert not r.ok and r.reason == "stopped" and r.done == 0.0
    assert len(fake.named("move_precise")) == 1         # no step after the stop


def test_stop_without_latch_halts_but_does_not_latch(fake, bus, clock):
    fake.step_s = 2.0
    arb = Arbiter(fake, bus, Limits(agency="limits"), clock=clock)
    t, out = in_thread(arb.turn, "mission", 90)
    assert fake.in_step.wait(1.0)
    arb.stop(latch=False)
    t.join(1.0)
    assert out["r"].reason == "stopped"
    assert not arb.state().latched
    assert arb.drive("mission", 0, 0, 1)


def test_stop_and_release_are_published(arb, bus):
    arb.stop()
    arb.release()
    latched = [s["latched"] for s in bus.motion()]
    assert latched[-2:] == [True, False]
    assert set(bus.motion()[-1]) >= {"wheel", "latched", "blocked", "range_m", "gear", "agency",
                                     "action", "asking"}


# ── 3. You take the wheel at once ─────────────────────────────────────────────────────────

@pytest.mark.parametrize("source", ["noir", "mission"])
def test_any_input_from_you_takes_a_running_move(fake, bus, clock, source):
    fake.step_s = 2.0
    arb = Arbiter(fake, bus, Limits(agency="limits"), clock=clock)
    t, out = in_thread(arb.move, source, 1.0)
    assert fake.in_step.wait(1.0)
    assert arb.state().wheel == source
    started = time.monotonic()
    assert arb.drive("you", 0, 0, 0.3)
    t.join(1.0)
    assert time.monotonic() - started < 0.5
    assert out["r"].reason == "taken"
    names = [c[0] for c in fake.calls]
    assert names.index("halt") < names.index("twist")   # his move ends before yours begins
    assert arb.state().wheel == "you"


def test_you_take_the_wheel_from_a_mission_on_the_simulator(sim):
    arb = Arbiter(sim, RecordingBus(), Limits())
    sim.set_room("hallway")
    t, out = in_thread(arb.move, "mission", 1.5)
    assert wait_until(lambda: sim.sensors().speed > 0)
    assert arb.drive("you", 0, 0, -0.5)
    t.join(2.0)
    r = out["r"]
    assert r.reason == "taken" and 0 < r.done < 1.5


# ── 4. Gears and top speed ────────────────────────────────────────────────────────────────

def test_drive_scales_by_the_gear(arb, fake, clock):
    for gear in ("fine", "cruise", "boost"):
        arb.limits.gear = gear
        arb.drive("you", 1, 0, 0)
        arb.drive("you", 0, 0, -1)
    lin = [GEARS[g][0] for g in ("fine", "cruise", "boost")]
    rot = [GEARS[g][1] for g in ("fine", "cruise", "boost")]
    sent = twists(fake)
    assert [s[0] for s in sent[0::2]] == pytest.approx(lin)
    assert [s[2] for s in sent[1::2]] == pytest.approx([-r for r in rot])


@pytest.mark.parametrize("source", ["noir", "mission"])
def test_noir_and_missions_never_go_past_cruise(arb, fake, clock, source):
    arb.limits.gear = "boost"
    assert arb.drive(source, 1, 0, 1)
    f, _, t = twists(fake)[-1]
    assert abs(f) <= GEARS["cruise"][0] + 1e-9 and abs(t) <= GEARS["cruise"][1] + 1e-9


def test_top_speed_caps_every_source(arb, fake):
    arb.limits.gear = "boost"
    arb.limits.top_speed = 0.5
    arb.drive("you", 1, -1, 0)
    f, r, _ = twists(fake)[-1]
    assert f == pytest.approx(0.5) and r == pytest.approx(-0.5)


def test_stick_values_are_clamped(arb, fake):
    arb.limits.gear = "cruise"
    arb.drive("you", 7, 0, 0)
    assert twists(fake)[-1][0] == pytest.approx(GEARS["cruise"][0])


# ── 5. Wheel budget, hard limits, finite numbers ──────────────────────────────────────────

def test_wheel_budget_scales_all_three_together(arb, fake):
    arb.limits.gear = "boost"
    arb.drive("you", 1, 0.5, 1)
    f, r, t = twists(fake)[-1]
    assert max(abs(f), abs(r)) / MAX_LINEAR + abs(t) / MAX_TURN == pytest.approx(1.0)
    lin, rot = GEARS["boost"]
    assert f / lin == pytest.approx(t / rot) and r / f == pytest.approx(0.5)


def test_inside_the_budget_nothing_is_scaled(arb, fake):
    arb.drive("you", 1, 0, 1)                           # cruise: 0.25/1.5 + 4/12 < 1
    assert twists(fake)[-1] == pytest.approx((0.25, 0.0, 4.0))


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf, None, "fast"])
def test_non_finite_numbers_are_refused(arb, fake, bad):
    assert not arb.drive("you", bad, 0, 0)
    assert not arb.drive("you", 0, 0, bad)
    assert not arb.move("you", bad).ok
    assert not arb.turn("you", bad).ok
    assert fake.calls == []


def test_an_unknown_source_is_refused(arb, fake):
    assert not arb.drive("someone", 1, 0, 0)
    assert arb.move("someone", 1).reason == "not allowed"
    assert fake.calls == []


# ── 6. The stop distance ──────────────────────────────────────────────────────────────────

def test_inside_the_stop_distance_forward_is_removed(arb, fake):
    fake.range_m = 0.2
    arb.drive("you", 1, 0, 0)
    assert twists(fake) == []                           # nothing to send: forward was all of it
    assert arb.state().blocked
    arb.drive("you", -1, 0, 0)                          # reversing still works
    arb.drive("you", 1, 1, 0)                           # sliding still works, forward still gone
    arb.drive("you", 0, 0, 1)                           # turning still works
    sent = twists(fake)
    assert sent[0][0] < 0
    assert sent[1][0] == 0 and sent[1][1] > 0
    assert sent[2][2] > 0


def test_no_reading_means_unknown_not_blocked(arb, fake):
    fake.range_m = None
    arb.drive("you", 1, 0, 0)
    assert twists(fake)[-1][0] == pytest.approx(GEARS["cruise"][0])
    assert not arb.state().blocked and arb.state().range_m is None


def test_near_the_stop_distance_he_slows_so_the_hold_cannot_carry_him_in(arb, fake):
    arb.limits.gear = "boost"
    fake.range_m = 0.4                                  # 10 cm of room, 0.4 s hold
    arb.drive("you", 1, 0, 0)
    assert twists(fake)[-1][0] == pytest.approx(0.25)


def test_the_stop_distance_follows_the_setting(arb, fake):
    fake.range_m = 0.5
    arb.limits.stop_distance = 0.6
    arb.drive("you", 1, 0, 0)
    assert arb.state().blocked and twists(fake) == []


def test_blocked_on_the_simulator(sim):
    arb = Arbiter(sim, RecordingBus(), Limits())
    sim.set_room("study")                               # room behind him to back away
    sim.place_obstacle(0.2)
    assert arb.state().blocked
    x0 = sim.world()["pose"]["x"]
    for _ in range(20):
        arb.drive("you", 1, 0, 0)
        time.sleep(0.002)
    assert sim.world()["pose"]["x"] == x0
    for _ in range(20):
        arb.drive("you", -1, 0, 0)
        time.sleep(0.002)
    assert wait_until(lambda: sim.world()["pose"]["x"] > x0 + 0.1)   # facing -x: backing is +x
    assert not arb.state().blocked


# ── 7. Precise moves in steps ─────────────────────────────────────────────────────────────

def test_moves_run_in_steps_no_longer_than_step_m(arb, fake):
    r = arb.move("you", 1.0)
    assert r.ok and r.done == pytest.approx(1.0) and r.unit == "m"
    steps = [c[1] for c in fake.named("move_precise")]
    assert all(0 < s <= STEP_M + 1e-9 for s in steps) and sum(steps) == pytest.approx(1.0)
    assert len(steps) == math.ceil(1.0 / STEP_M)


def test_a_step_is_shortened_so_he_never_enters_the_stop_distance(arb, fake):
    fake.range_m = 0.5
    r = arb.move("you", 1.0)
    assert not r.ok and r.reason == "blocked"
    assert r.done == pytest.approx(0.2)
    assert fake.range_m == pytest.approx(0.3)
    assert [c[1] for c in fake.named("move_precise")] == pytest.approx([0.2])


def test_nothing_left_to_do_is_blocked(arb, fake):
    fake.range_m = 0.25
    r = arb.move("mission", 0.5)
    assert r.reason == "blocked" and r.done == 0 and fake.named("move_precise") == []


def test_back_and_sideways_are_stepped_but_not_range_checked(arb, fake):
    fake.range_m = 0.1
    assert arb.move("you", -0.7).ok
    assert arb.move("you", 0.0, 0.4).ok
    calls = fake.named("move_precise")
    assert [c[1] for c in calls[:3]] == pytest.approx([-0.3, -0.3, -0.1])
    assert [c[2] for c in calls[3:]] == pytest.approx([0.3, 0.1])


def test_a_cancel_event_ends_the_move_between_steps(arb, fake):
    cancel = threading.Event()
    calls = 0
    original = fake.move_precise

    def counting(*args):
        nonlocal calls
        calls += 1
        if calls == 2:
            cancel.set()
        return original(*args)

    fake.move_precise = counting
    r = arb.move("you", 1.2, cancel=cancel)
    assert r.reason == "cancelled" and r.done == pytest.approx(0.6)


def test_cancel_ends_a_running_move(fake, bus, clock):
    fake.step_s = 2.0
    arb = Arbiter(fake, bus, Limits(agency="limits"), clock=clock)
    t, out = in_thread(arb.move, "noir", 1.0)
    assert fake.in_step.wait(1.0)
    arb.cancel()
    t.join(1.0)
    assert out["r"].reason == "cancelled"
    assert not arb.state().latched


def test_progress_is_kept_and_published(arb, bus):
    arb.move("you", 0.9, label="Go to the desk")
    actions = [s["action"] for s in bus.motion() if s["action"]]
    progress = [a["progress"] for a in actions]
    assert progress == sorted(progress) and progress[-1] == pytest.approx(1.0)
    assert actions[0]["label"] == "Go to the desk" and actions[0]["source"] == "you"
    assert actions[0]["unit"] == "m" and actions[0]["asked"] == pytest.approx(0.9)
    assert arb.state().action is None


def test_only_one_precise_move_at_a_time(fake, bus, clock):
    fake.step_s = 2.0
    arb = Arbiter(fake, bus, Limits(agency="limits"), clock=clock)
    t, out = in_thread(arb.move, "noir", 1.0)
    assert fake.in_step.wait(1.0)
    assert arb.move("mission", 1.0).reason == "taken"   # lower: refused
    assert arb.move("noir", 1.0).reason == "taken"      # same: refused
    fake.step_s = 0.0
    assert arb.move("you", 0.2).ok                      # higher: takes it
    t.join(1.0)
    assert out["r"].reason == "taken"


# ── 8. Turns in steps ─────────────────────────────────────────────────────────────────────

def test_turns_run_in_steps_of_at_most_45_degrees(arb, fake):
    r = arb.turn("you", 100)
    assert r.ok and r.done == pytest.approx(100) and r.unit == "deg"
    assert [c[1] for c in fake.named("turn_precise")] == pytest.approx([45, 45, 10])
    arb.turn("you", -50)
    assert [c[1] for c in fake.named("turn_precise")[3:]] == pytest.approx([-45, -5])


def test_a_turn_is_checked_between_steps(arb, fake):
    original = fake.turn_precise

    def stop_after_first(deg):
        result = original(deg)
        arb.stop()
        return result

    fake.turn_precise = stop_after_first
    r = arb.turn("you", 180)
    assert r.reason == "stopped" and r.done == pytest.approx(45)


def test_turn_on_the_simulator(sim):
    arb = Arbiter(sim, RecordingBus(), Limits())
    r = arb.turn("you", -120)
    assert r.ok and sim.sensors().heading_deg == pytest.approx(-120, abs=0.1)


# ── 9. Agency ─────────────────────────────────────────────────────────────────────────────

def test_never_refuses_noir(fake, bus, clock):
    arb = Arbiter(fake, bus, Limits(agency="never"), clock=clock)
    assert arb.move("noir", 0.3).reason == "not allowed"
    assert arb.turn("noir", 30).reason == "not allowed"
    assert not arb.drive("noir", 1, 0, 0)
    assert fake.calls == []
    assert arb.move("mission", 0.3).ok                  # missions are yours: never asked
    assert arb.move("you", 0.3).ok


def asking_arbiter(fake, bus, clock) -> Arbiter:
    return Arbiter(fake, bus, Limits(agency="ask"), clock=clock)


def test_ask_waits_for_a_yes(fake, bus, clock):
    arb = asking_arbiter(fake, bus, clock)
    t, out = in_thread(arb.move, "noir", 0.3, label="Go to the mug")
    assert wait_until(lambda: arb.state().asking is not None)
    ask = arb.state().asking
    assert ask["text"] == "Noir wants to go to the mug." and ask["id"]
    assert fake.named("move_precise") == []
    assert any(s["asking"] for s in bus.motion())
    arb.answer("wrong-id", True)
    assert arb.state().asking is not None
    arb.answer(ask["id"], True)
    t.join(1.0)
    assert out["r"].ok and arb.state().asking is None


def test_ask_no_is_declined(fake, bus, clock):
    arb = asking_arbiter(fake, bus, clock)
    t, out = in_thread(arb.turn, "noir", 90)
    assert wait_until(lambda: arb.state().asking is not None)
    arb.answer(arb.state().asking["id"], False)
    t.join(1.0)
    assert out["r"].reason == "declined" and fake.named("turn_precise") == []


def test_ask_without_an_answer_is_declined(fake, bus, clock):
    arb = asking_arbiter(fake, bus, clock)
    arb.ask_timeout_s = 0.1
    r = arb.move("noir", 0.3)
    assert r.reason == "declined" and fake.calls == []


def test_always_allows_the_rest_of_the_session(fake, bus, clock):
    arb = asking_arbiter(fake, bus, clock)
    assert not arb.drive("noir", 1, 0, 0)               # driving can't wait for a yes
    t, out = in_thread(arb.move, "noir", 0.3)
    assert wait_until(lambda: arb.state().asking is not None)
    arb.answer(arb.state().asking["id"], True, always=True)
    t.join(1.0)
    assert out["r"].ok
    assert arb.turn("noir", 30).ok                      # no second question
    assert arb.drive("noir", 1, 0, 0)


def test_limits_never_asks(arb, bus):
    assert arb.move("noir", 0.3).ok
    assert not any(s["asking"] for s in bus.motion())


def test_missions_and_you_are_never_asked(fake, bus, clock):
    arb = asking_arbiter(fake, bus, clock)
    assert arb.turn("you", 30).ok and arb.move("mission", 0.3).ok is False   # you just drove
    clock.advance(2.0)
    assert arb.move("mission", 0.3).ok
    assert arb.drive("mission", 1, 0, 0)
    assert not any(s["asking"] for s in bus.motion())


def test_stop_while_asking_ends_the_question(fake, bus, clock):
    arb = asking_arbiter(fake, bus, clock)
    t, out = in_thread(arb.move, "noir", 0.3)
    assert wait_until(lambda: arb.state().asking is not None)
    arb.stop()
    t.join(1.0)
    assert out["r"].reason == "stopped" and arb.state().asking is None


# ── 10. Never stream zeros ────────────────────────────────────────────────────────────────

def test_nothing_is_sent_while_idle(fake, bus):
    arb = Arbiter(fake, bus, Limits())
    arb.start(period=0.01)
    time.sleep(0.1)
    arb.close()
    assert fake.named("twist") == [] and fake.named("halt") == []


def test_letting_go_sends_nothing_more(arb, fake):
    for _ in range(5):
        assert arb.drive("you", 1, 0, 0)
    n = len(fake.named("twist"))
    time.sleep(0.05)
    assert len(fake.named("twist")) == n                # the body's hold stops him, not us


def test_zeros_from_a_source_become_one_zero_then_silence(fake, bus):
    arb = Arbiter(fake, bus, Limits())                  # real clock: the hold is 0.4 s
    arb.drive("you", 1, 0, 0)
    for _ in range(10):
        arb.drive("you", 0, 0, 0)
    sent = twists(fake)
    assert sent[1:] == [(0.0, 0.0, 0.0)]
    for _ in range(10):
        arb.drive("you", 0, 0, 0)
    assert len(twists(fake)) == 2


def test_after_the_hold_expires_no_zero_is_needed(arb, fake, clock):
    arb.drive("you", 1, 0, 0)
    clock.advance(0.5)
    arb.drive("you", 0, 0, 0)
    assert len(twists(fake)) == 1


# ── Into a wall, under every source ───────────────────────────────────────────────────────

@pytest.mark.parametrize("source", ["you", "noir", "mission"])
def test_driving_into_a_wall_stops_short_of_it(sim, source):
    arb = Arbiter(sim, RecordingBus(), Limits(agency="limits", gear="boost"))
    closest = math.inf
    for _ in range(150):                                # about 30 simulated seconds
        arb.drive(source, 1, 0, 0)
        time.sleep(0.001)
        closest = min(closest, sim.sensors().range_m)
    wait_until(lambda: sim.sensors().speed == 0.0)
    final = sim.sensors().range_m
    assert closest >= arb.limits.stop_distance - 0.01
    assert final == pytest.approx(arb.limits.stop_distance, abs=0.05)
    assert sim.world()["pose"]["y"] > 2.0               # he really did drive up to it


@pytest.mark.parametrize("source", ["you", "noir", "mission"])
def test_a_precise_move_into_a_wall_stops_short_of_it(sim, source):
    arb = Arbiter(sim, RecordingBus(), Limits(agency="limits"))
    r = arb.move(source, 5.0)
    assert not r.ok and r.reason == "blocked"
    assert r.done == pytest.approx(2.77 - 0.30, abs=0.02)
    assert sim.sensors().range_m == pytest.approx(0.30, abs=0.01)


# ── The raw path for the pad driver ───────────────────────────────────────────────────────

def test_drive_raw_sends_real_units_without_the_gear(arb, fake):
    arb.limits.gear = "fine"                            # ignored: the pad does its own gears
    assert arb.drive_raw("you", 0.8, -0.3, 2.0)
    assert twists(fake)[-1] == pytest.approx((0.8, -0.3, 2.0))
    assert fake.named("twist")[-1][4] == pytest.approx(0.4)


def test_drive_raw_caps_the_hold(arb, fake):
    arb.drive_raw("you", 0.2, 0, 0, hold_s=5.0)
    assert fake.named("twist")[-1][4] == pytest.approx(1.0)
    arb.drive_raw("you", 0.2, 0, 0, hold_s=0.15)
    assert fake.named("twist")[-1][4] == pytest.approx(0.15)


def test_drive_raw_keeps_the_budget_limits_and_top_speed(arb, fake):
    arb.drive_raw("you", 9.0, 0, 30.0)
    f, _, t = twists(fake)[-1]
    assert f / MAX_LINEAR + t / MAX_TURN == pytest.approx(1.0)
    used = 1.4 / MAX_LINEAR + 1.0                       # clamped to top speed and 12 units first
    assert f == pytest.approx(1.4 / used) and t == pytest.approx(MAX_TURN / used)
    arb.limits.top_speed = 0.6
    arb.drive_raw("you", -1.2, 1.2, 0)
    assert twists(fake)[-1][:2] == pytest.approx((-0.6, 0.6))


@pytest.mark.parametrize("source", ["noir", "mission"])
def test_drive_raw_keeps_noir_and_missions_at_cruise(arb, fake, source):
    arb.drive_raw(source, 1.0, 0, -9.0)
    f, _, t = twists(fake)[-1]
    assert f == pytest.approx(GEARS["cruise"][0]) and t == pytest.approx(-GEARS["cruise"][1])


@pytest.mark.parametrize("bad", [math.nan, math.inf, None, "fast"])
def test_drive_raw_refuses_non_finite_numbers(arb, fake, bad):
    assert not arb.drive_raw("you", bad, 0, 0)
    assert not arb.drive_raw("you", 0.2, 0, 0, hold_s=bad)
    assert fake.calls == []


def test_drive_raw_obeys_priority_latch_and_stop_distance(arb, fake, clock):
    assert arb.drive_raw("you", 0, 0, 1.0)
    assert not arb.drive_raw("mission", 0.2, 0, 0)      # you drove just now
    clock.advance(1.6)
    fake.range_m = 0.2
    assert arb.drive_raw("mission", 0.2, 0, 0)          # accepted, but forward removed
    assert arb.state().blocked
    fake.range_m = 0.4
    arb.drive_raw("you", 1.0, 0, 0, hold_s=0.2)         # 10 cm of room over a 0.2 s hold
    assert twists(fake)[-1][0] == pytest.approx(0.5)
    arb.stop()
    assert not arb.drive_raw("you", 0.2, 0, 0)


def test_drive_raw_into_a_wall_stops_short_of_it(sim):
    arb = Arbiter(sim, RecordingBus(), Limits())
    for _ in range(150):
        arb.drive_raw("you", 1.5, 0, 0)
        time.sleep(0.001)
    wait_until(lambda: sim.sensors().speed == 0.0)
    assert sim.sensors().range_m == pytest.approx(arb.limits.stop_distance, abs=0.05)
    assert sim.sensors().range_m >= arb.limits.stop_distance - 0.01

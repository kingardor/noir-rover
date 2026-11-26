"""The arbiter: the only thing allowed to move the wheels.

Every source of motion (you on keys, pad or phone; Noir; a mission) asks here, and every rule
lives here so it cannot be skipped: Stop first, then you, then Noir, then a mission; the gears
and the hard limits; the wheel budget that keeps the real motor node from faulting; the stop
distance in front of him; and whether Noir may move on his own at all.

It never streams zeros. A drive command is held by the body for 0.4 s and then stops by
itself, so when a source stops calling `drive()` the arbiter simply goes quiet.
"""

from __future__ import annotations

import math
import threading
import time
import uuid
from dataclasses import dataclass
from typing import Any, Callable

from .contracts import (
    GEARS,
    HOLD_MAX_S,
    HOLD_S,
    MAX_LINEAR,
    MAX_TURN,
    PRECISE_SPEED,
    STEP_M,
    STOP_DISTANCE_M,
    MotionState,
    MoveResult,
)

PRIORITY = {"you": 3, "noir": 2, "mission": 1}
YIELD_S = 1.5            # a lower source waits this long after a higher one last drove
ASK_TIMEOUT_S = 30.0     # how long "Noir wants to move" waits for an answer
TURN_STEP_DEG = 45.0
BLOCK_EPS_M = 0.01       # closer to the stop distance than this and there is no step left
DONE_EPS = {"m": 0.01, "deg": 1.0}
AGENT_TOP_GEAR = "cruise"
_UNSET = object()


@dataclass
class Limits:
    """What the app's settings may change at any time."""

    top_speed: float = 1.4             # m/s
    stop_distance: float = STOP_DISTANCE_M
    agency: str = "ask"                # never | ask | limits
    gear: str = "cruise"


class _Run:
    """One precise move or turn in progress."""

    def __init__(self, source: str, unit: str, asked: float, label: str) -> None:
        self.source, self.unit, self.asked, self.label = source, unit, asked, label
        self.done = 0.0
        self.mode = ""                 # how the body did it, from its reply
        self.end: str | None = None    # set by whoever ends it early: stopped | taken | cancelled


class Arbiter:
    """Implements `contracts.Motion`. `clock` is for tests; the yield rule runs on it."""

    def __init__(self, robot: Any, bus: Any = None, limits: Any = None,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] | None = None) -> None:
        self.robot = robot
        self.bus = bus
        self.limits = limits if limits is not None else Limits()
        self.clock = clock
        # Waiting for the wheel really waits only on the real clock; a test's clock is its own.
        self.sleep = sleep or (time.sleep if clock is time.monotonic else (lambda _s: None))
        self.yield_s = YIELD_S
        self.ask_timeout_s = ASK_TIMEOUT_S
        self._lock = threading.RLock()
        self._last: dict[str, float] = {}      # source -> when it last drove
        self._latched = False
        self._run: _Run | None = None
        self._move_lock = threading.Lock()     # one precise move at a time
        self._asking: dict | None = None
        self._noir_always = False              # "always" was said: no more questions this session
        self._sent_until: float | None = None  # when the last non-zero twist's hold runs out
        self._published: dict | None = None
        self._watch_stop = threading.Event()
        self._watcher: threading.Thread | None = None

    # ── Continuous driving ────────────────────────────────────────────────────────────

    def drive(self, source: str, forward: float, right: float, turn_left: float) -> bool:
        """Stick values, -1..1 per axis, scaled by the gear."""
        axes = _numbers(forward, right, turn_left)
        if axes is None or source not in PRIORITY:
            return False
        return self._send(source, self._shape(source, *axes), HOLD_S)

    def drive_raw(self, source: str, forward_mps: float, right_mps: float, turn_units: float,
                  hold_s: float = HOLD_S) -> bool:
        """Real units, for the pad driver (which does its own gears) and follow's tuning. Every
        rule of `drive()` applies except the gear scaling; `hold_s` is capped at HOLD_MAX_S."""
        axes = _numbers(forward_mps, right_mps, turn_units, hold_s)
        if axes is None or source not in PRIORITY:
            return False
        f, r, t, hold = axes
        hold = max(0.0, min(HOLD_MAX_S, hold))
        if hold <= 0:
            return False
        lin, rot = MAX_LINEAR, MAX_TURN
        if source != "you":                      # Noir and missions never go past cruise
            lin, rot = GEARS[AGENT_TOP_GEAR]
        cap = min(lin, self._top_speed())
        return self._send(source, _budget(_clamp(f, cap), _clamp(r, cap), _clamp(t, rot)), hold)

    def _send(self, source: str, command: tuple[float, float, float], hold: float) -> bool:
        """The checks every continuous command goes through, then the body."""
        take = False
        with self._lock:
            now = self.clock()
            if self._latched or self._outranked(source, now):
                return False
            if source == "noir" and not self._noir_may_drive():
                return False
            run = self._run
            if run is not None:
                if PRIORITY[source] < PRIORITY[run.source]:
                    return False
                if run.end is None:
                    run.end, take = "taken", True
            self._last[source] = now
        if take:
            self._halt()

        f, r, t = command
        rng = self._read_range()
        f = self._guard_forward(f, rng, hold)
        moving = abs(f) > 1e-6 or abs(r) > 1e-6 or abs(t) > 1e-6
        ok = True
        # Sent under the lock and checked again, so a Stop pressed while this command was being
        # shaped always lands after it, never before.
        with self._lock:
            now = self.clock()
            if self._latched or self._outranked(source, now):
                return False
            held = self._sent_until is not None and now < self._sent_until
            send = moving or held             # one zero to stop a held command, then silence
            if send:
                self._sent_until = now + hold if moving else None
                ok = bool(self._call(self.robot.twist, f, r, t, hold))
        self._publish_if_changed(rng)
        return ok

    def _shape(self, source: str, forward: float, right: float, turn: float) -> tuple[float, float, float]:
        """Stick (-1..1) to a command: gear, top speed, wheel budget, hard limits."""
        gear = getattr(self.limits, "gear", "cruise")
        if gear not in GEARS:
            gear = "cruise"
        if source != "you" and GEARS[gear][0] > GEARS[AGENT_TOP_GEAR][0]:
            gear = AGENT_TOP_GEAR
        lin, rot = GEARS[gear]
        cap = self._top_speed()
        f = _clamp(_clamp(forward, 1.0) * lin, cap)
        r = _clamp(_clamp(right, 1.0) * lin, cap)
        t = _clamp(turn, 1.0) * rot
        return _budget(f, r, t)

    def _top_speed(self) -> float:
        top = _finite(getattr(self.limits, "top_speed", MAX_LINEAR), MAX_LINEAR)
        return max(0.0, min(top, MAX_LINEAR))

    def _guard_forward(self, forward: float, rng: float | None, hold: float = HOLD_S) -> float:
        """The stop distance. Inside it, no forward at all. Outside it, no faster than lets the
        hold carry him up to its edge, so letting go never coasts him into it."""
        if forward <= 0 or rng is None:
            return forward
        room = rng - self._stop_distance()
        if room <= 0:
            return 0.0
        return min(forward, room / max(hold, 1e-3))

    # ── Stop ──────────────────────────────────────────────────────────────────────────

    def stop(self, latch: bool = True) -> None:
        with self._lock:
            if latch:
                self._latched = True
            if self._run is not None and self._run.end is None:
                self._run.end = "stopped"
            if self._asking is not None:
                self._asking["end"] = "stopped"
                self._asking["event"].set()
            self._last.clear()
            self._sent_until = None
            stepping = self._run is not None
        self._halt(again=stepping)
        self._publish_if_changed()

    def release(self) -> None:
        with self._lock:
            self._latched = False
        self._publish_if_changed()

    def cancel(self) -> None:
        halt = False
        with self._lock:
            if self._run is not None and self._run.end is None:
                self._run.end, halt = "cancelled", True
            if self._asking is not None:
                self._asking["end"] = "cancelled"
                self._asking["event"].set()
        if halt:
            self._halt(again=True)
        self._publish_if_changed()

    # ── Precise moves ─────────────────────────────────────────────────────────────────

    def move(self, source: str, forward_m: float = 0.0, right_m: float = 0.0, label: str = "",
             cancel: threading.Event | None = None) -> MoveResult:
        try:
            f, r = float(forward_m), float(right_m)
        except (TypeError, ValueError):
            f = r = math.nan
        if not (math.isfinite(f) and math.isfinite(r)):
            return MoveResult(ok=False, unit="m", reason="failed")
        asked = math.hypot(f, r)
        uf, ur = (f / asked, r / asked) if asked > 0 else (0.0, 0.0)
        label = label or _describe_move(f, r)

        def step(run: _Run) -> str | None:
            length = min(STEP_M, asked - run.done)
            sf, sr = uf * length, ur * length
            if sf > 1e-9:                       # only forward has a sensor
                rng = self._read_range()
                if rng is not None:
                    room = rng - self._stop_distance()
                    if room < BLOCK_EPS_M:
                        return "blocked"
                    if sf > room:
                        scale = room / sf
                        sf, sr, length = sf * scale, sr * scale, length * scale
            speed = min(PRECISE_SPEED, max(0.01, _finite(getattr(self.limits, "top_speed", 1.4), 1.4)))
            res = self._call(self.robot.move_precise, sf, sr, speed) or {}
            ok = bool(res.get("ok"))
            run.done += max(0.0, float(res.get("done_m", length if ok else 0.0)))
            run.mode = str(res.get("mode") or run.mode)
            if not ok:
                return "blocked" if res.get("reason") == "blocked" else "failed"
            return None

        return self._precise(source, "m", asked, label, cancel, step)

    def turn(self, source: str, left_deg: float, label: str = "",
             cancel: threading.Event | None = None) -> MoveResult:
        try:
            a = float(left_deg)
        except (TypeError, ValueError):
            a = math.nan
        if not math.isfinite(a):
            return MoveResult(ok=False, unit="deg", reason="failed")
        sign = 1.0 if a >= 0 else -1.0
        label = label or _describe_turn(a)

        def step(run: _Run) -> str | None:
            piece = min(TURN_STEP_DEG, abs(a) - run.done)
            res = self._call(self.robot.turn_precise, sign * piece) or {}
            ok = bool(res.get("ok"))
            got = res.get("achieved_deg", sign * piece if ok else 0.0)
            run.done += abs(float(got or 0.0))
            run.mode = str(res.get("mode") or run.mode)
            return None if ok else "failed"

        return self._precise(source, "deg", abs(a), label, cancel, step)

    def _precise(self, source: str, unit: str, asked: float, label: str,
                 cancel: threading.Event | None, step: Callable[[_Run], str | None]) -> MoveResult:
        def result(ok: bool, done: float = 0.0, reason: str = "", mode: str = "") -> MoveResult:
            return MoveResult(ok=ok, done=round(done, 4), asked=round(asked, 4), unit=unit,
                              reason=reason, mode=mode)

        if source not in PRIORITY:
            return result(False, reason="not allowed")
        self._wait_for_wheel(source, cancel)
        refusal = self._may_start(source)
        if refusal:
            return result(False, reason=refusal)
        if asked < DONE_EPS[unit] / 10:
            return result(True)
        if source == "noir":
            verdict = self._permission(label, cancel)
            if verdict:
                return result(False, reason=verdict)

        run = _Run(source, unit, asked, label)
        taken = None
        with self._lock:
            refusal = self._may_start(source)
            if refusal:
                return result(False, reason=refusal)
            if self._run is not None:                  # a lower source's move gives way
                taken = self._run
                if taken.end is None:
                    taken.end = "taken"
        if taken is not None:
            self._halt()
        if not self._move_lock.acquire(timeout=5.0):
            return result(False, reason="failed")
        try:
            with self._lock:
                refusal = self._may_start(source)
                if refusal or (cancel is not None and cancel.is_set()):
                    return result(False, reason=refusal or "cancelled")
                self._run = run
                self._last[source] = self.clock()
            self._publish_if_changed()
            reason = None
            steps_left = math.ceil(asked / (STEP_M if unit == "m" else TURN_STEP_DEG)) + 3
            while asked - run.done > DONE_EPS[unit] and steps_left > 0:
                reason = self._interrupted(run, cancel)
                if reason:
                    break
                outcome = step(run)
                with self._lock:
                    self._last[source] = self.clock()
                reason = run.end or outcome            # being ended by Stop or you explains it
                self._publish_if_changed()
                if reason:
                    break
                steps_left -= 1
            if reason is None and asked - run.done > DONE_EPS[unit]:
                reason = "failed"
            return result(reason is None, min(run.done, asked) if reason is None else run.done,
                          reason or "", run.mode)
        finally:
            with self._lock:
                if self._run is run:
                    self._run = None
            self._move_lock.release()
            self._publish_if_changed()

    def _wait_for_wheel(self, source: str, cancel: threading.Event | None) -> None:
        """You drive by hand, let go, and ask him to move: that is a request, not a clash. A new
        move waits out what is left of the yield, once. If the higher source is still driving
        when the wait ends, the move is refused as before; a move already under way is still
        taken from him at once."""
        mine = PRIORITY[source]
        with self._lock:
            if self._latched or self._run is not None:
                return
            now = self.clock()
            left = max((self.yield_s - (now - at) for other, at in self._last.items()
                        if PRIORITY[other] > mine), default=0.0)
        if left <= 0:
            return
        if cancel is not None and self.sleep is time.sleep:
            cancel.wait(left + 0.05)
        else:
            self.sleep(left + 0.05)

    def _may_start(self, source: str) -> str | None:
        with self._lock:
            if self._latched:
                return "stopped"
            if self._outranked(source, self.clock()):
                return "taken"
            if self._run is not None and PRIORITY[self._run.source] >= PRIORITY[source]:
                return "taken"
        return None

    def _interrupted(self, run: _Run, cancel: threading.Event | None) -> str | None:
        with self._lock:
            if run.end:
                return run.end
            if self._latched:
                return "stopped"
            if cancel is not None and cancel.is_set():
                return "cancelled"
            if self._outranked(run.source, self.clock(), ignore_run=True):
                return "taken"
        return None

    # ── Agency: may Noir move on his own? ─────────────────────────────────────────────

    def _agency(self) -> str:
        agency = getattr(self.limits, "agency", "ask")
        return agency if agency in ("never", "ask", "limits") else "never"

    def _noir_may_drive(self) -> bool:
        # Continuous driving cannot wait 30 s for an answer, so under "ask" Noir drives only
        # after you said "always"; his precise moves ask each time.
        agency = self._agency()
        return agency == "limits" or (agency == "ask" and self._noir_always)

    def _permission(self, label: str, cancel: threading.Event | None) -> str | None:
        agency = self._agency()
        if agency == "never":
            return "not allowed"
        if agency == "limits" or self._noir_always:
            return None
        ask = {"id": uuid.uuid4().hex[:8], "text": f"Noir wants to {label[:1].lower() + label[1:]}.",
               "event": threading.Event(), "allow": None, "end": None}
        with self._lock:
            old = self._asking
            if old is not None:                        # only one question at a time
                old["end"] = "declined"
                old["event"].set()
            self._asking = ask
        self._publish_if_changed()
        deadline = time.monotonic() + self.ask_timeout_s
        while not ask["event"].is_set() and time.monotonic() < deadline:
            if cancel is not None and cancel.is_set():
                ask["end"] = "cancelled"
                break
            ask["event"].wait(min(0.1, max(0.0, deadline - time.monotonic())))
        with self._lock:
            if self._asking is ask:
                self._asking = None
        self._publish_if_changed()
        if ask["end"]:
            return ask["end"]
        return None if ask["allow"] else "declined"

    def answer(self, ask_id: str, allow: bool, always: bool = False) -> None:
        with self._lock:
            ask = self._asking
            if ask is None or ask["id"] != ask_id:
                return
            ask["allow"] = bool(allow)
            if allow and always:
                self._noir_always = True
            ask["event"].set()

    # ── State ─────────────────────────────────────────────────────────────────────────

    def state(self) -> MotionState:
        return self._state(self._read_range())

    def _state(self, rng: float | None) -> MotionState:
        with self._lock:
            run = self._run
            action = None
            if run is not None:
                action = {"label": run.label, "source": run.source, "unit": run.unit,
                          "progress": round(min(1.0, run.done / run.asked) if run.asked else 1.0, 3),
                          "done": round(run.done, 3), "asked": round(run.asked, 3)}
            asking = {"id": self._asking["id"], "text": self._asking["text"]} if self._asking else None
            stop_distance = self._stop_distance()
            return MotionState(
                wheel=self._wheel(self.clock()),
                latched=self._latched,
                blocked=rng is not None and rng < stop_distance,
                range_m=rng,
                gear=str(getattr(self.limits, "gear", "cruise")),
                agency=self._agency(),
                action=action,
                asking=asking,
            )

    def poll(self) -> None:
        """Publish if the state changed by itself (the wheel came free, a wall came close, a
        setting changed). The app's telemetry loop calls this, or use `start()`."""
        self._publish_if_changed(self._read_range())

    def start(self, period: float = 0.2) -> None:
        if self._watcher is not None:
            return
        self._watch_stop.clear()

        def loop() -> None:
            while not self._watch_stop.wait(period):
                self.poll()

        self._watcher = threading.Thread(target=loop, name="motion-watch", daemon=True)
        self._watcher.start()

    def close(self) -> None:
        self._watch_stop.set()
        if self._watcher is not None:
            self._watcher.join(timeout=1.0)
            self._watcher = None

    # ── Helpers ───────────────────────────────────────────────────────────────────────

    def _outranked(self, source: str, now: float, ignore_run: bool = False) -> bool:
        """A higher source drove in the last 1.5 s, or holds a precise move."""
        mine = PRIORITY[source]
        for other, at in self._last.items():
            if PRIORITY[other] > mine and now - at < self.yield_s:
                return True
        run = self._run
        return not ignore_run and run is not None and PRIORITY[run.source] > mine

    def _wheel(self, now: float) -> str | None:
        if self._run is not None:
            return self._run.source
        recent = [s for s, at in self._last.items() if now - at < self.yield_s]
        return max(recent, key=PRIORITY.__getitem__) if recent else None

    def _stop_distance(self) -> float:
        return max(0.0, _finite(getattr(self.limits, "stop_distance", STOP_DISTANCE_M), STOP_DISTANCE_M))

    def _read_range(self) -> float | None:
        s = self._call(self.robot.sensors)
        rng = getattr(s, "range_m", None) if s is not None else None
        return rng if isinstance(rng, (int, float)) and math.isfinite(rng) else None

    def _halt(self, again: bool = False) -> None:
        """Halt the body. With `again`, once more a moment later: a precise step that was just
        being sent when Stop came in could otherwise start after the first halt."""
        with self._lock:
            self._sent_until = None
        self._call(self.robot.halt)
        if again:
            timer = threading.Timer(0.1, self._call, (self.robot.halt,))
            timer.daemon = True
            timer.start()

    @staticmethod
    def _call(fn: Callable, *args: Any) -> Any:
        try:
            return fn(*args)
        except Exception:  # noqa: BLE001 — a body hiccup must never leave the arbiter broken
            return None

    def _publish_if_changed(self, rng: Any = _UNSET) -> None:
        if rng is _UNSET:
            rng = self._read_range()
        state = self._state(rng).to_dict()
        key = {k: v for k, v in state.items() if k != "range_m"}   # range alone is telemetry
        with self._lock:
            if key == self._published:
                return
            self._published = key
        if self.bus is not None:
            try:
                self.bus.publish("motion", state=state)
            except Exception:  # noqa: BLE001
                pass


# ── Pure helpers ──────────────────────────────────────────────────────────────────────────

def _clamp(v: float, limit: float) -> float:
    return max(-limit, min(limit, v))


def _numbers(*values: Any) -> list[float] | None:
    """The values as floats, or None if any is missing, not a number or not finite."""
    try:
        out = [float(v) for v in values]
    except (TypeError, ValueError):
        return None
    return out if all(math.isfinite(v) for v in out) else None


def _finite(v: Any, default: float) -> float:
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _budget(forward: float, right: float, turn: float) -> tuple[float, float, float]:
    """The wheel budget: max(|forward|, |right|)/1.5 + |turn|/12 must stay <= 1, or the real
    motor node faults. Over it, scale all three together; then the hard limits."""
    used = max(abs(forward), abs(right)) / MAX_LINEAR + abs(turn) / MAX_TURN
    if used > 1.0:
        forward, right, turn = forward / used, right / used, turn / used
    return _clamp(forward, MAX_LINEAR), _clamp(right, MAX_LINEAR), _clamp(turn, MAX_TURN)


def _describe_move(forward: float, right: float) -> str:
    parts = []
    if abs(forward) >= 0.005:
        parts.append(f"{'move forward' if forward > 0 else 'back up'} {abs(forward):.2f} m")
    if abs(right) >= 0.005:
        parts.append(f"slide {'right' if right > 0 else 'left'} {abs(right):.2f} m")
    return " and ".join(parts) or "move"


def _describe_turn(left: float) -> str:
    return f"turn {'left' if left >= 0 else 'right'} {abs(left):.0f}°"

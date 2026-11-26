"""Shared pieces for the body tests: a fast simulator, a recording body, a clock, a bus."""

from __future__ import annotations

import threading
import time

import pytest

from src.contracts import Link, Sensors
from src.motion import Arbiter, Limits
from src.robot.sim import SimRobot

FAST = 200.0   # simulated seconds per real second


@pytest.fixture
def sim():
    robot = SimRobot(camera="off", time_scale=FAST)
    robot.start()
    yield robot
    robot.close()


@pytest.fixture
def camera_sim():
    robot = SimRobot(camera="render", time_scale=FAST)
    robot.start()
    yield robot
    robot.close()


class FakeClock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class RecordingBus:
    def __init__(self) -> None:
        self.events: list[dict] = []

    def publish(self, type: str, **data) -> None:
        self.events.append({"type": type, **data})

    def subscribe(self, callback):
        return lambda: None

    def motion(self) -> list[dict]:
        return [e["state"] for e in self.events if e["type"] == "motion"]


class RecordingRobot:
    """A body that only writes down what reached it. Precise steps take `step_s` of real time
    unless `halt()` ends them, which is how the tests catch a move mid-step."""

    kind = "fake"

    def __init__(self, range_m: float | None = None, step_s: float = 0.0) -> None:
        self.calls: list[tuple] = []
        self.range_m = range_m
        self.step_s = step_s
        self._halted = threading.Event()
        self.in_step = threading.Event()
        self.lock = threading.Lock()

    def _log(self, *call) -> None:
        with self.lock:
            self.calls.append(call)

    def named(self, name: str) -> list[tuple]:
        with self.lock:
            return [c for c in self.calls if c[0] == name]

    def start(self) -> None: ...
    def close(self) -> None: ...

    def twist(self, forward, right, turn_left, hold_s=0.4) -> bool:
        self._log("twist", forward, right, turn_left, hold_s)
        return True

    def halt(self) -> None:
        self._log("halt")
        self._halted.set()

    def _wait_step(self) -> bool:
        """True if the step ran to the end, False if halt() cut it short."""
        self._halted.clear()
        self.in_step.set()
        try:
            return not self._halted.wait(self.step_s) if self.step_s else True
        finally:
            self.in_step.clear()

    def move_precise(self, forward_m, right_m, speed=0.25) -> dict:
        self._log("move_precise", forward_m, right_m, speed)
        if self._wait_step():
            if self.range_m is not None:               # the wall ahead comes closer
                self.range_m -= forward_m
            return {"ok": True, "mode": "fake", "done_m": (forward_m ** 2 + right_m ** 2) ** 0.5}
        return {"ok": False, "mode": "fake", "reason": "halted", "done_m": 0.0}

    def turn_precise(self, left_deg) -> dict:
        self._log("turn_precise", left_deg)
        if self._wait_step():
            return {"ok": True, "mode": "fake", "achieved_deg": left_deg}
        return {"ok": False, "mode": "fake", "reason": "halted", "achieved_deg": 0.0}

    def sensors(self) -> Sensors:
        return Sensors(range_m=self.range_m, odom_ok=True, ts=time.time())

    def link(self) -> Link:
        return Link(kind="fake", connected=True, camera=False)

    def frame(self):
        return None

    def on_frame(self, callback) -> None: ...
    def routes(self):
        return []

    def patrol_start(self, name):
        return {"ok": False}

    def patrol_stop(self):
        return {"ok": True}

    def patrol_status(self):
        return {"running": False, "name": None}

    def route_save(self, name):
        return {"ok": False}


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def bus():
    return RecordingBus()


@pytest.fixture
def fake():
    return RecordingRobot()


@pytest.fixture
def arb(fake, bus, clock):
    """An arbiter over the recording body, with Noir allowed to act within limits."""
    return Arbiter(fake, bus, Limits(agency="limits"), clock=clock)


def wait_until(predicate, timeout: float = 2.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.002)
    return predicate()

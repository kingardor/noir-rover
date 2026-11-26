"""A whole body for the mission tests: the simulator, the real arbiter, real eyes with SimFaces,
a real Store with the memory tests' scripted model, and a speaker that only writes down.

Everything that waits runs on one scaled clock, so a mission's minutes take moments: the
simulator's physics, the arbiter's 1.5 s yield and the missions' own sleeps all agree.
"""

from __future__ import annotations

import io
import threading
import time

import pytest
from PIL import Image

from src import eyes as eyes_mod
from src.contracts import Scene
from src.eyes import Eyes
from src.faces import SimFaces
from src.memory import Store
from src.missions import Manager
from src.motion import Arbiter, Limits
from src.robot import sim as sim_mod
from src.robot.sim import SimRobot
from tests.memory.conftest import FakeBus, FakeModel

SCALE = 100.0


class ScaledTime:
    def __init__(self, scale: float) -> None:
        self.scale = scale
        self.r0 = time.monotonic()
        self.t0 = 1_764_000_000.0

    def clock(self) -> float:
        return self.t0 + (time.monotonic() - self.r0) * self.scale

    def sleep(self, seconds: float) -> None:
        time.sleep(max(0.0, seconds) / self.scale)


class RecordingSpeaker:
    def __init__(self) -> None:
        self.lines: list[str] = []
        self.lock = threading.Lock()

    def say(self, text: str, wait: bool = True) -> None:
        with self.lock:
            self.lines.append(text)


def scene_from(sim: SimRobot):
    """A model that reports exactly what the simulator shows: its things, by their labels."""

    def scene(_jpeg: bytes) -> Scene:
        labels = [label for label, _ in sim.visible_things()]
        people = len(sim.visible_people())
        caption = (f"{', '.join(labels).capitalize()} in view." if labels else "A bare wall.")
        return Scene(caption=caption, objects=labels, people=people)

    return scene


def _picture() -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", (480, 270), (80, 80, 80)).save(buf, "JPEG")
    return buf.getvalue()


@pytest.fixture
def rig(tmp_path, monkeypatch):
    # Fresh frames and faces at the simulator's pace, not the wall clock's.
    monkeypatch.setattr(sim_mod, "CAMERA_FPS", 100)
    monkeypatch.setattr(eyes_mod, "FACES_FRESH_S", 0.003)
    t = ScaledTime(SCALE)
    sim = SimRobot(camera="off", time_scale=SCALE)
    sim.start()
    sim.push_frame(_picture())
    # This 100x fixture supplies both face and scene observations from the world model.
    # Drawn-frame provenance is exercised separately at camera speed in the body tests.
    monkeypatch.setattr(sim, "people_in", lambda jpeg: sim.visible_people())
    model = FakeModel(scene_from(sim))
    store = Store(tmp_path / "memory.db", model=model)
    store.ensure_person("Alice")
    bus = FakeBus()
    arb = Arbiter(sim, bus, Limits(agency="limits"), clock=t.clock)
    faces = SimFaces(sim, store)
    eyes = Eyes(sim, model, store, faces, bus)
    speaker = RecordingSpeaker()
    settings = {"notify_url": ""}
    mgr = Manager(sim, arb, eyes, store, speaker, bus, settings, clock=t.clock, sleep=t.sleep)
    rig = {"sim": sim, "arb": arb, "eyes": eyes, "store": store, "bus": bus, "speaker": speaker,
           "mgr": mgr, "time": t, "model": model, "settings": settings}
    yield rig
    mgr.stop()
    eyes.close()
    sim.close()
    store.close()


def running(mgr: Manager) -> list[str]:
    return [r["name"] for r in mgr.state()["running"]]


def wait_until(predicate, timeout: float = 3.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.002)
    return predicate()


def ended(rig, name: str, timeout: float = 3.0) -> dict:
    """Wait for mission `name` to end; its last `mission` event's `ended` part."""
    # The worker removes the run before it publishes the completion event.
    # Waiting on the run list can leave the assertion a thread switch too early.
    def completion():
        for event in reversed(rig["bus"].of("mission")):
            if event.get("ended", {}).get("name") == name:
                return event["ended"]
        return None

    assert wait_until(completion, timeout), f"{name} did not report completion"
    return completion()


def short_route(sim: SimRobot, name: str = "Desk loop") -> str:
    """Drive a short L from the dock, save it, and go back to the dock."""
    sim.move_precise(2.0, 0.0)
    sim.turn_precise(-90)
    sim.move_precise(1.0, 0.0)
    assert sim.route_save(name)["ok"]
    sim.reset()
    return name

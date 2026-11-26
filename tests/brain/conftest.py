"""Fixtures for the brain's tests. Nothing here needs a robot, a microphone or Ollama."""

from __future__ import annotations

import time

import numpy as np
import pytest

from src.events import EventBus
from tests.brain.fakes import FakeEyes, FakeMemory, FakeMissions, FakeMotion, FakeRobot, Recorder, ScriptedChat


@pytest.fixture
def scripted():
    return ScriptedChat()


@pytest.fixture
def body():
    """The fakes a Core is built around, as one bundle."""
    class Body:
        def __init__(self) -> None:
            self.robot, self.motion, self.eyes = FakeRobot(), FakeMotion(), FakeEyes()
            self.memory, self.missions = FakeMemory(), FakeMissions()
            self.introduced: list[str] = []
            self.reply = {"ok": True, "person": "x", "captured": 1, "wanted": 3}

        def introduce(self, name):
            self.introduced.append(name)
            return dict(self.reply)

    return Body()


@pytest.fixture
def make_core(tmp_path, scripted, body):
    """Build a Core around the fakes, with settings and facts in a temp folder, no speaker,
    and the brain answering from `scripted`. Events land in core.rec."""
    from src.audio.voice import Voice
    from src.brain import Brain
    from src.core import Core
    from src.settings import Settings

    made = []

    def build(**overrides):
        s = Settings(**overrides)
        s.path = tmp_path / "settings.json"
        bus = EventBus()
        rec = Recorder(bus)
        brain = Brain(client=object())
        brain.chat = scripted
        voice = Voice(synth=lambda text, v: (16000, np.zeros(160, np.float32)))
        voice.tail_s = 0.0
        core = Core(body.robot, body.motion, body.eyes, body.memory, body.missions, bus, s,
                    introduce=body.introduce, brain=brain, voice=voice, data_dir=tmp_path)
        core.rec = rec
        made.append(core)
        return core

    yield build
    for core in made:
        core.close()


def wait_for(cond, timeout=3.0):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def turn(core, text, source="typed", meta=None):
    """Run one turn synchronously and return its record."""
    turn_id = core._new_id()
    core._run_turn(turn_id, text, source, meta or {})
    return core.turn(turn_id)

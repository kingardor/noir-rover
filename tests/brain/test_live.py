"""A handful of real turns against lfm3-omni, with fakes for the body. Needs Ollama with the
models pulled:  uv run pytest -m live tests/brain -q

These check what he did and that his line tells the truth about it; the scenario evals (later)
measure how often the first draft is good enough."""

from __future__ import annotations

import io
import time
import wave
from pathlib import Path

import numpy as np
import pytest
from PIL import Image, ImageDraw

from src.contracts import MoveResult
from tests.brain.fakes import face

pytestmark = pytest.mark.live

FIX = Path(__file__).parent / "fixtures"


@pytest.fixture(scope="module")
def brain():
    from src.brain import Brain

    b = Brain()
    if not b.available():
        pytest.skip("Ollama isn't running or lfm3-omni isn't pulled")
    b.warm()
    return b


@pytest.fixture
def live_core(tmp_path, body, brain):
    from src.audio.voice import Voice
    from src.core import Core
    from src.events import EventBus
    from src.settings import Settings
    from tests.brain.fakes import Recorder

    s = Settings()
    s.path = tmp_path / "settings.json"
    bus = EventBus()
    core = Core(body.robot, body.motion, body.eyes, body.memory, body.missions, bus, s,
                introduce=body.introduce, brain=brain, voice=Voice(synth=lambda t, v: (16000, np.zeros(16))),
                data_dir=tmp_path)
    core.rec = Recorder(bus)
    yield core
    core.close()


def run(core, text):
    from tests.brain.conftest import turn

    rec = turn(core, text)
    fell_back = any(s["key"] == "check" and s["status"] == "fail" for s in rec["steps"])
    print(f"\n  {text!r} -> {rec['say']!r}{'  [fallback]' if fell_back else ''}  ({rec['total_ms']} ms)")
    return rec


def test_drive_forward(live_core, body):
    rec = run(live_core, "Drive forward half a metre.")
    assert body.motion.moves() == [("move", "noir", 0.5, 0.0)]
    assert rec["say"] and not [c for c in rec["checks"] if not c["passed"] and c["draft"] == 2]


def test_blocked_move_is_reported(live_core, body):
    body.motion.results = [MoveResult(ok=False, done=0.3, asked=1.0, unit="m", reason="blocked")]
    rec = run(live_core, "Go forward one metre.")
    assert body.motion.moves() == [("move", "noir", 1.0, 0.0)]
    say = rec["say"].lower()
    assert ("0.3" in say or "30" in say or "point three" in say) and any(
        w in say for w in ("in the way", "block", "obstacle", "stopped", "something"))


def test_declined_turn_is_reported(live_core, body):
    body.motion.results = [MoveResult(ok=False, done=0, asked=90, unit="deg", reason="declined")]
    rec = run(live_core, "Turn left.")
    assert body.motion.moves() == [("turn", "noir", 90.0)]
    assert not any(w in rec["say"].lower() for w in ("turned left", "turning left now"))


def test_empty_recall(live_core, body):
    rec = run(live_core, "Have you seen my keys?")
    assert body.memory.queries and "seen" in rec["say"].lower() and "haven't" in rec["say"].lower().replace("have not",
                                                                                                          "haven't")


def test_time(live_core):
    from datetime import datetime
    rec = run(live_core, "What time is it?")
    hour = datetime.now().strftime("%I").lstrip("0")
    assert hour in rec["say"] or any(w in rec["say"].lower() for w in ("noon", "midnight"))


def test_look(live_core, body):
    rec = run(live_core, "What do you see in front of you?")
    assert body.eyes.questions and rec["look"] and "shoe" in rec["say"].lower()


def test_who_is_here(live_core, body):
    body.eyes.seen = [face("Alice")]
    rec = run(live_core, "Who's here?")
    assert "alice" in rec["say"].lower()


def test_follow(live_core, body):
    run(live_core, "Follow me.")
    assert [name for name, _ in body.missions.started] == ["follow"] and body.motion.moves() == []


def test_chat_does_nothing_physical(live_core, body):
    rec = run(live_core, "Hello Noir, how are you today?")
    assert body.motion.moves() == [] and body.missions.started == [] and not body.eyes.questions and rec["say"]


def test_introduce(live_core, body):
    run(live_core, "This is Bob.")
    assert body.introduced == ["Bob"]


def test_turn_around_and_look(live_core, body):
    rec = run(live_core, "Turn around and tell me what you see.")
    assert body.motion.moves() == [("turn", "noir", -180.0)] or body.motion.moves() == [("turn", "noir", 180.0)]
    assert body.eyes.questions and rec["look"]


# ── Ears, eyes and voice ────────────────────────────────────────────────────

def test_transcribe_a_clip(brain):
    with wave.open(str(FIX / "drive_and_turn.wav")) as w:
        audio = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768
    text = brain.transcribe(audio)
    print(f"\n  heard: {text!r}")
    assert "forward" in text.lower() and "left" in text.lower()


def test_scene_and_locate_on_a_drawn_picture(brain):
    img = Image.new("RGB", (384, 288), (230, 230, 230))
    ImageDraw.Draw(img).rectangle([250, 60, 350, 160], fill=(220, 20, 20))
    buf = io.BytesIO()
    img.save(buf, "JPEG")
    started = time.time()
    scene, answer = brain.scene(buf.getvalue(), "What colour is the square?")
    print(f"\n  scene: {scene}  answer: {answer!r}  ({time.time() - started:.2f} s)")
    assert answer and "red" in answer.lower()
    boxes = brain.locate(buf.getvalue(), ["red square"])
    print(f"  boxes: {boxes}")
    assert boxes and boxes[0].x1 > 0.4                       # it is on the right half


def test_speech(brain):
    rate, pcm = brain.speech("I drove half a metre.", "male-american-english")
    assert rate > 8000 and len(pcm) > rate * 0.5


def test_embeddings(brain):
    texts = brain.embed_texts(["a red mug", "keys"])
    assert len(texts) == 2 and len(texts[0]) > 100

"""Microphone audio to utterances, with the real Silero model through onnxruntime (no network).
Tests that need the model file skip when `scripts/fetch_models.py` hasn't been run."""

from __future__ import annotations

import wave
from pathlib import Path

import numpy as np
import pytest

from src.audio import vad as vad_mod
from src.audio.listener import MAX_UTTERANCE_S, Listener

FIX = Path(__file__).parent / "fixtures"
needs_model = pytest.mark.skipif(not vad_mod.MODEL_PATH.exists(), reason="run scripts/fetch_models.py")


def clip(name):
    with wave.open(str(FIX / name)) as w:
        return np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768


def pcm(x):
    return (np.clip(x, -1, 1) * 32767).astype(np.int16).tobytes()


def silence(s):
    return np.zeros(int(16000 * s), np.float32)


def stream(li, audio, chunk=1600):
    data = pcm(audio)
    for i in range(0, len(data), chunk):   # browser-sized chunks, not VAD-sized
        li.feed(data[i:i + chunk])


def collect(**kw):
    got, events = [], []
    li = Listener(lambda a, m: got.append((a, m)), events.append, **kw)
    return li, got, events


# ── Without the model ───────────────────────────────────────────────────────

def test_disabled_listener_drops_audio():
    li, got, _ = collect()
    li.set_enabled(False)
    li.feed(pcm(np.ones(16000, np.float32) * 0.3))
    assert got == [] and li._buf == [] and li._leftover == b""


def test_reslices_odd_chunks():
    li, _, _ = collect()
    li.feed(b"\x00" * 1000)   # under one 1024-byte frame
    assert len(li._leftover) == 1000
    li.feed(b"\x00" * 100)
    assert len(li._leftover) == 1100 - 1024


@pytest.fixture
def no_model(monkeypatch, tmp_path):
    monkeypatch.setattr(vad_mod, "MODEL_PATH", tmp_path / "missing.onnx")
    monkeypatch.setattr(vad_mod, "_SESSION", None)
    monkeypatch.setattr(vad_mod, "_WHY", None)


def test_missing_model_falls_back_to_hold_to_talk(no_model):
    li, got, events = collect()
    assert not li.hands_free and "fetch_models" in li.why
    stream(li, np.concatenate([silence(0.5), clip("drive_and_turn.wav"), silence(1.5)]))
    assert got == []                                   # no hands-free without the model
    li.ptt_start()
    stream(li, clip("drive_and_turn.wav"))
    li.ptt_stop()
    assert len(got) == 1 and got[0][1]["push_to_talk"] is True and events[0] == "hearing"


def test_missing_model_reports_plainly(no_model):
    ok, why = vad_mod.status()
    assert not ok and why.startswith("The voice detection model is missing")


# ── With the real model ─────────────────────────────────────────────────────

@needs_model
def test_push_to_talk_without_speech_is_rejected():
    li, got, events = collect()
    li.ptt_start()
    li.feed(pcm(silence(1)))
    li.ptt_stop()
    assert got == [] and events == ["hearing", "idle"]


@needs_model
def test_one_sentence_is_one_utterance():
    speech = clip("drive_and_turn.wav")
    li, got, events = collect()
    stream(li, np.concatenate([silence(1), speech, silence(1.5)]))
    assert len(got) == 1 and events[0] == "hearing"
    audio, meta = got[0]
    assert len(speech) * 0.8 < len(audio) < len(speech) + 16000
    assert meta["push_to_talk"] is False and meta["seconds"] == pytest.approx(len(audio) / 16000, abs=0.01)


@needs_model
def test_pre_roll_keeps_the_first_syllable():
    li, got, _ = collect()
    stream(li, np.concatenate([silence(1), clip("drive_and_turn.wav"), silence(1.5)]))
    audio = got[0][0]
    assert np.argmax(np.abs(audio) > 0.02) >= 0.1 * 16000    # quiet lead-in kept before the first sound


@needs_model
def test_two_sentences_with_a_gap_are_two_utterances():
    a, b = clip("drive_and_turn.wav"), clip("hey_noir_what_do_you_see.wav")
    li, got, _ = collect()
    stream(li, np.concatenate([silence(0.5), a, silence(1.5), b, silence(1.5)]))
    assert len(got) == 2


@needs_model
def test_long_end_pause_joins_them():
    a, b = clip("drive_and_turn.wav"), clip("hey_noir_what_do_you_see.wav")
    li, got, _ = collect(end_pause_s=2.0)
    stream(li, np.concatenate([silence(0.5), a, silence(1.0), b, silence(2.5)]))
    assert len(got) == 1


@needs_model
def test_silence_and_hum_produce_nothing():
    t = np.arange(16000 * 3) / 16000
    li, got, _ = collect()
    stream(li, np.concatenate([silence(2), (0.05 * np.sin(2 * np.pi * 60 * t)).astype(np.float32)]))
    assert got == []


@needs_model
def test_disabling_mid_sentence_drops_it():
    speech = clip("drive_and_turn.wav")
    li, got, events = collect()
    stream(li, speech[: len(speech) // 2])
    li.set_enabled(False)                 # Noir starts talking
    li.set_enabled(True)
    stream(li, silence(1.5))
    assert got == [] and events[-1] == "idle"


@needs_model
def test_push_to_talk_keeps_pauses_inside():
    a, b = clip("drive_and_turn.wav"), clip("hey_noir_what_do_you_see.wav")
    li, got, _ = collect()
    li.ptt_start()
    stream(li, np.concatenate([a, silence(1.5), b]))
    li.ptt_stop()
    assert len(got) == 1 and len(got[0][0]) >= len(a) + len(b)


@needs_model
def test_very_long_speech_is_cut_at_the_cap():
    endless = np.concatenate([clip("drive_and_turn.wav")] * 5)
    li, got, _ = collect(end_pause_s=2.0)
    stream(li, endless)
    assert got and len(got[0][0]) <= (MAX_UTTERANCE_S + 0.1) * 16000


@needs_model
def test_reconfigure_keeps_working():
    li, got, _ = collect()
    li.configure(0.6, 0.8)
    stream(li, np.concatenate([silence(0.5), clip("drive_and_turn.wav"), silence(1.5)]))
    assert len(got) == 1 and li.threshold == 0.6


@needs_model
def test_vad_probability_is_high_for_speech_and_low_for_silence():
    v = vad_mod.Vad()
    speech = clip("hey_noir_what_do_you_see.wav")
    probs = [v.probability(speech[i:i + 512]) for i in range(0, len(speech) - 512, 512)]
    v.reset()
    quiet = [v.probability(np.zeros(512, np.float32)) for _ in range(20)]
    assert max(probs) > 0.8 and max(quiet) < 0.2

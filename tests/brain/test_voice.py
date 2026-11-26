"""His voice: sentence by sentence to the audio socket, as WAV chunks, and every failure as a
reported error rather than an exception."""

from __future__ import annotations

import io
import threading
import wave

import numpy as np
import pytest

from src.audio import voice as voice_mod
from src.audio.voice import Voice, parse_wav


@pytest.fixture
def synth():
    """0.1 s of tone per sentence at 24 kHz, recording each request."""
    asked = []

    def fake(text, voice):
        asked.append((text, voice))
        return 24000, (0.5 * np.sin(np.arange(240) / 10)).astype(np.float32)

    return asked, fake


@pytest.fixture(autouse=True)
def no_tail(monkeypatch):
    real = Voice.__init__

    def init(self, *a, **k):
        real(self, *a, **k)
        self.tail_s = 0.0

    monkeypatch.setattr(Voice, "__init__", init)


def sink():
    sent = []
    return sent, (lambda payload: sent.append(payload) or True)


def test_sentence_by_sentence_as_wav_chunks(synth):
    asked, fake = synth
    sent, send = sink()
    v = Voice(synth=fake)
    v.attach(send)
    sp = v.speak("First one. Second one! Third?", "t1")
    controls = [p for p in sent if isinstance(p, dict)]
    assert [c["type"] for c in controls] == ["audio", "audio", "audio", "audio_end"]
    assert [c.get("seq") for c in controls[:3]] == [0, 1, 2] and controls[0]["sample_rate"] == 24000
    assert all(c["id"] == "t1" for c in controls)
    assert [a for a, _ in asked] == ["First one.", "Second one!", "Third?"]
    wavs = [p for p in sent if isinstance(p, bytes)]
    with wave.open(io.BytesIO(wavs[0])) as w:
        assert (w.getframerate(), w.getnchannels(), w.getsampwidth(), w.getnframes()) == (24000, 1, 2, 240)
    assert sp.audio_s == pytest.approx(0.03) and sp.first_audio_s is not None and sp.sentences == 3


def test_playback_is_waited_out(synth):
    import time
    _, fake = synth
    v = Voice(synth=fake)
    v.attach(sink()[1])
    started = time.time()
    v.tail_s = 0.1
    v.speak("One. Two.", "t")
    assert time.time() - started >= 0.12


def test_volume_scales_the_samples(synth):
    _, fake = synth
    sent, send = sink()
    v = Voice(synth=fake)
    v.attach(send)
    v.volume = 0.5
    v.speak("Hi.", "t")
    _, pcm = parse_wav(next(p for p in sent if isinstance(p, bytes)))
    assert np.abs(pcm).max() == pytest.approx(0.25, abs=0.01)


def test_abort_stops_between_sentences(synth):
    asked, fake = synth
    abort = threading.Event()
    sent = []

    def send(payload):
        if isinstance(payload, bytes):
            abort.set()
        sent.append(payload)
        return True

    v = Voice(synth=fake)
    v.attach(send)
    v.speak("One. Two. Three.", "t", abort)
    assert sum(isinstance(p, bytes) for p in sent) == 1 and sent[-1] == {"type": "audio_end", "id": "t"}


def test_no_speaker_is_reported_and_nothing_is_made(synth):
    asked, fake = synth
    sp = Voice(synth=fake).speak("Hello.", "t")
    assert sp.error == "no speaker connected" and asked == []


def test_newest_socket_wins_and_detach(synth):
    _, fake = synth
    a, send_a = sink()
    b, send_b = sink()
    v = Voice(synth=fake)
    detach_a = v.attach(send_a)
    detach_b = v.attach(send_b)
    detach_a()                                   # an old socket closing doesn't unplug the new one
    v.speak("Hi.", "t")
    assert a == [] and b
    detach_b()
    assert not v.connected


def test_engine_failure_does_not_raise():
    def boom(text, voice):
        raise ConnectionError("ollama down")
    v = Voice(synth=boom)
    sent, send = sink()
    v.attach(send)
    sp = v.speak("Hi.", "t")
    assert "ollama down" in sp.error and sent == [{"type": "audio_end", "id": "t"}]


def test_omni_wav_parsing(monkeypatch):
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(24000)
        w.writeframes((np.ones(2400) * 1000).astype(np.int16).tobytes())
    raw = bytearray(buf.getvalue())
    raw[40:44] = b"\xff\xff\xff\xff"      # streamed WAV: bogus length, as Ollama sends it

    class Resp:
        content = bytes(raw)

        def raise_for_status(self):
            pass

    monkeypatch.setattr(voice_mod.httpx, "post", lambda *a, **k: Resp())
    rate, pcm = voice_mod.synthesise("x", "male-american-english")
    assert rate == 24000 and len(pcm) == 2400 and pcm[0] == pytest.approx(1000 / 32768)


def test_engaged_speaker_survives_idle_tab_and_falls_back_on_close(synth):
    _, fake = synth
    v = Voice(synth=fake)
    a, send_a = sink()
    b, send_b = sink()
    detach_a = v.attach(send_a)
    v.prefer(send_a)
    v.attach(send_b)
    assert v.speak("First.", "a").sentences == 1 and a and not b
    detach_a()
    assert v.speak("Second.", "b").sentences == 1 and b


def test_switching_speaker_mid_line_never_separates_header_and_wav(synth):
    _, fake = synth
    v = Voice(synth=fake)
    a, b = [], []
    send_b = lambda message: b.append(message) or True

    def send_a(message):
        a.append(message)
        if isinstance(message, dict) and message["type"] == "audio":
            v.prefer(send_b)
        return True

    v.attach(send_a)
    v.attach(send_b)
    v.prefer(send_a)
    assert v.speak("First. Next.", "a").sentences == 2
    assert len(a) == 5 and not b
    assert v.speak("From B.", "b").sentences == 1 and b

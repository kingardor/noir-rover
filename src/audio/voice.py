"""Noir's voice: lfm3-omni's speech through Ollama (`/v1/audio/speech`), sentence by sentence,
sent to the browser over `/ws/audio` as one WAV chunk per sentence.

The first sentence starts playing while the rest are still being made. The browser plays the
chunks back to back, so `speak` waits out the playback before it returns: the turn (and the
half-duplex mic) know when he has actually finished talking.

Nothing here raises: no browser connected, or Ollama down, comes back as `Spoken.error`, and
the line still shows as text.
"""

from __future__ import annotations

import logging
import os
import re
import threading
import time
from dataclasses import dataclass
from typing import Callable

import httpx
import numpy as np

from .asr import wav_bytes

log = logging.getLogger("voice")

HOST = os.environ.get("OLLAMA_HOST", "http://127.0.0.1:11434").rstrip("/")
if not HOST.startswith("http"):
    HOST = "http://" + HOST
MODEL = os.environ.get("NOIR_MODEL", "lfm3-omni")
#: A sink takes a JSON-able dict (a control message) or bytes (a WAV chunk). False = gone.
Sink = Callable[[object], bool]


@dataclass
class Spoken:
    first_audio_s: float | None = None
    audio_s: float = 0.0
    total_s: float = 0.0
    sentences: int = 0
    error: str | None = None

    def to_dict(self) -> dict:
        return {"first_audio_s": self.first_audio_s, "audio_s": self.audio_s, "total_s": self.total_s,
                "sentences": self.sentences, "error": self.error}


def sentences(text: str) -> list[str]:
    return [x for x in re.split(r"(?<=[.!?])\s+", " ".join(text.split())) if x.strip()]


def synthesise(text: str, voice: str, model: str = MODEL, host: str = HOST) -> tuple[int, np.ndarray]:
    """One sentence → (sample rate, float32 samples). Raises on failure; `Voice` catches."""
    r = httpx.post(f"{host}/v1/audio/speech", json={"model": model, "input": text, "voice": voice,
                                                     "response_format": "wav"}, timeout=60)
    r.raise_for_status()
    return parse_wav(r.content)


def parse_wav(raw: bytes) -> tuple[int, np.ndarray]:
    # Streamed WAV: the header's length fields are placeholders, so trust the bytes instead.
    rate = int.from_bytes(raw[24:28], "little") or 24000
    pcm = np.frombuffer(raw[44: 44 + (len(raw) - 44) // 2 * 2], dtype=np.int16).astype(np.float32) / 32768
    return rate, pcm


class Voice:
    def __init__(self, synth: Callable[[str, str], tuple[int, np.ndarray]] | None = None) -> None:
        self._synth = synth or (lambda text, voice: synthesise(text, voice))
        self.voice = "male-american-english"
        self.volume = 0.75
        #: Waited after the audio's own length: the browser's scheduling slack.
        self.tail_s = 0.15
        self._sinks: list[Sink] = []
        self._preferred: Sink | None = None
        self._sink_lock = threading.Lock()
        self._lock = threading.Lock()          # one line at a time

    # ── Where the sound goes ────────────────────────────────────────────────

    def attach(self, sink: Sink) -> Callable[[], None]:
        """Register a speaker, retaining the others for when this browser disconnects."""
        with self._sink_lock:
            self._sinks.append(sink)

        def detach() -> None:
            with self._sink_lock:
                if sink in self._sinks:
                    self._sinks.remove(sink)
                if self._preferred is sink:
                    self._preferred = None

        return detach

    def prefer(self, sink: Sink) -> None:
        with self._sink_lock:
            if sink in self._sinks:
                self._sinks.remove(sink)
                self._sinks.append(sink)
                self._preferred = sink

    def _speaker(self) -> Sink | None:
        with self._sink_lock:
            return self._preferred or (self._sinks[-1] if self._sinks else None)

    @property
    def connected(self) -> bool:
        return self._speaker() is not None

    def _send(self, sink: Sink, payload) -> bool:
        with self._sink_lock:
            if sink not in self._sinks:
                return False
        try:
            return bool(sink(payload))
        except Exception:  # noqa: BLE001 — a closed socket underneath us
            return False

    # ── Speaking ────────────────────────────────────────────────────────────

    def warm(self) -> None:
        self._synth("Ready.", self.voice)

    def speak(self, text: str, line_id: str, abort: threading.Event | None = None) -> Spoken:
        abort = abort or threading.Event()
        started = time.time()
        parts = sentences(text)
        spoken = Spoken()
        if not parts:
            return spoken
        sink = self._speaker()
        if sink is None:
            spoken.error = "no speaker connected"
            return spoken
        play_start = None
        with self._lock:
            try:
                for seq, sentence in enumerate(parts):
                    if abort.is_set():
                        break
                    rate, pcm = self._synth(sentence, self.voice)
                    if abort.is_set():
                        break
                    wav = wav_bytes(pcm * self.volume, rate)
                    if not (self._send(sink, {"type": "audio", "id": line_id, "seq": seq, "sample_rate": rate})
                            and self._send(sink, wav)):
                        spoken.error = "the speaker went away"
                        break
                    if spoken.first_audio_s is None:
                        spoken.first_audio_s = round(time.time() - started, 3)
                        play_start = time.time()
                    spoken.audio_s += len(pcm) / rate
                    spoken.sentences += 1
            except Exception as e:  # noqa: BLE001 — a voice failure must not lose the line
                spoken.error = f"{type(e).__name__}: {e}"[:160]
                log.warning("voice failed: %s", e)
            self._send(sink, {"type": "audio_end", "id": line_id})
            if play_start is not None:
                # The browser plays the chunks back to back from the first one's arrival.
                abort.wait(max(0.0, play_start + spoken.audio_s + self.tail_s - time.time()))
        spoken.audio_s = round(spoken.audio_s, 2)
        spoken.total_s = round(time.time() - started, 2)
        return spoken

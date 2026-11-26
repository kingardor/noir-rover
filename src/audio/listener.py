"""Turns a stream of microphone audio into utterances.

The browser sends 16 kHz mono int16 PCM in whatever chunk size it likes; this re-slices it
into Silero's 512-sample windows, keeps a short pre-roll so the first syllable isn't clipped
(an endpointer that starts the clip at the VAD trigger loses the "N" of "Noir"), and hands a
finished utterance to `on_utterance`.

Two ways in: hands-free (voice detection decides where speech starts and ends) and
hold-to-talk (the user's key or button decides; voice detection is only used to reject a
press with nobody talking). Without the voice detection model only hold-to-talk works, and a
press is taken as speech. While Noir is speaking, or the mic is muted, audio is dropped on the
floor, not queued, so nothing stale is waiting when listening resumes.
"""

from __future__ import annotations

import collections
import threading
import time
from typing import Callable

import numpy as np

from .vad import FRAME_SAMPLES, SAMPLE_RATE, Vad

FRAME_BYTES = FRAME_SAMPLES * 2
PREROLL_FRAMES = 10                 # 320 ms
MIN_SPEECH_S = 0.3
MAX_UTTERANCE_S = 15.0


class Listener:
    def __init__(
        self,
        on_utterance: Callable[[np.ndarray, dict], None],
        on_event: Callable[[str], None],
        threshold: float = 0.5,
        end_pause_s: float = 0.6,
    ) -> None:
        self._on_utterance = on_utterance
        self._on_event = on_event
        self._lock = threading.RLock()
        self.configure(threshold, end_pause_s)
        self._leftover = b""
        self._preroll: collections.deque[np.ndarray] = collections.deque(maxlen=PREROLL_FRAMES)
        self._buf: list[np.ndarray] = []
        self._collecting = False
        self._ptt = False
        self._speech_seen = False
        self.enabled = True          # false while muted or while Noir talks

    @property
    def hands_free(self) -> bool:
        """Can he hear without a button? Not without the voice detection model."""
        return self._vad.ok

    @property
    def why(self) -> str:
        return self._vad.why

    def configure(self, threshold: float, end_pause_s: float) -> None:
        with self._lock:
            self.threshold = threshold
            self.end_pause_s = end_pause_s
            self._vad = Vad(threshold=threshold, min_silence_ms=int(end_pause_s * 1000))

    def set_enabled(self, enabled: bool) -> None:
        with self._lock:
            if enabled == self.enabled:
                return
            self.enabled = enabled
            if not enabled:
                self._drop()

    def reset_capture(self) -> None:
        """Discard the previous microphone's partial utterance, pre-roll and VAD state."""
        with self._lock:
            self._drop()

    def _drop(self) -> None:
        self._vad.reset()
        self._leftover = b""
        self._preroll.clear()
        self._buf = []
        if self._collecting:
            self._on_event("idle")
        self._collecting = False
        self._ptt = False

    # ── Hold-to-talk ────────────────────────────────────────────────────────

    def ptt_start(self) -> None:
        with self._lock:
            if not self.enabled:
                return
            self._vad.reset()
            self._ptt = True
            self._collecting = True
            self._speech_seen = not self._vad.ok      # no model: the button is the only judge
            self._buf = list(self._preroll)
            self._on_event("hearing")

    def ptt_stop(self) -> None:
        with self._lock:
            if not self._ptt:
                return
            self._ptt = False
            self._finish(push_to_talk=True)

    # ── Audio in ────────────────────────────────────────────────────────────

    def feed(self, chunk: bytes) -> None:
        with self._lock:
            if not self.enabled:
                return
            data = self._leftover + chunk
            n = len(data) - len(data) % FRAME_BYTES
            self._leftover = data[n:]
            for i in range(0, n, FRAME_BYTES):
                frame = np.frombuffer(data[i: i + FRAME_BYTES], dtype=np.int16).astype(np.float32) / 32768.0
                self._frame(frame)

    def _frame(self, frame: np.ndarray) -> None:
        if self._ptt:
            self._buf.append(frame)
            result = self._vad.process(frame)
            if result and "start" in result:
                self._speech_seen = True
            if len(self._buf) * FRAME_SAMPLES > MAX_UTTERANCE_S * SAMPLE_RATE:
                self.ptt_stop()
            return
        if not self._vad.ok:
            self._preroll.append(frame)       # kept for a press that comes next
            return

        result = self._vad.process(frame)
        if not self._collecting:
            self._preroll.append(frame)
            if result and "start" in result:
                self._collecting = True
                self._speech_seen = True
                self._buf = list(self._preroll)
                self._on_event("hearing")
            return

        self._buf.append(frame)
        too_long = len(self._buf) * FRAME_SAMPLES > MAX_UTTERANCE_S * SAMPLE_RATE
        if (result and "end" in result) or too_long:
            self._finish(push_to_talk=False)

    def _finish(self, push_to_talk: bool) -> None:
        audio = np.concatenate(self._buf) if self._buf else np.zeros(0, np.float32)
        speech = self._speech_seen
        self._buf = []
        self._collecting = False
        self._preroll.clear()
        self._vad.reset()
        if not speech or len(audio) < MIN_SPEECH_S * SAMPLE_RATE:
            self._on_event("idle")
            return
        self._on_utterance(audio, {"ended_at": time.time(), "push_to_talk": push_to_talk,
                                   "seconds": round(len(audio) / SAMPLE_RATE, 2)})

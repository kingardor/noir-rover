"""Silero VAD (voice detection) run directly through onnxruntime.

The desk robot used the `silero-vad` package, which pulls in torch. This is the same model
and the same streaming rules (its `VADIterator`) in a few lines of numpy: 512-sample windows
at 16 kHz, each fed with the last 64 samples of the one before, and a recurrent state.

One ONNX session per process, shared: the session is stateless, and each `Vad` keeps its own
state and context, so two streams never interleave each other's history.

The model file is downloaded by `scripts/fetch_models.py` into `models/`. If it is missing or
will not load, `Vad.ok` is False, `why` says what to do, and `process` reports no speech:
hands-free listening is off, hold-to-talk still works.
"""

from __future__ import annotations

import logging
import threading
from pathlib import Path

import numpy as np

log = logging.getLogger("vad")

ROOT = Path(__file__).resolve().parents[2]
MODEL_PATH = ROOT / "models" / "silero_vad.onnx"
FRAME_SAMPLES = 512  # Silero's native window at 16 kHz (32 ms)
CONTEXT_SAMPLES = 64
SAMPLE_RATE = 16000

_SESSION = None
_WHY: str | None = None
_LOCK = threading.Lock()


def _session():
    """The shared session, loaded once. None (and `_WHY` set) if it can't be."""
    global _SESSION, _WHY
    with _LOCK:
        if _SESSION is None and _WHY is None:
            if not MODEL_PATH.exists():
                _WHY = ("The voice detection model is missing, so only hold-to-talk works. "
                        "Run: uv run python scripts/fetch_models.py")
            else:
                try:
                    import onnxruntime

                    opts = onnxruntime.SessionOptions()
                    opts.inter_op_num_threads = 1
                    opts.intra_op_num_threads = 1
                    _SESSION = onnxruntime.InferenceSession(str(MODEL_PATH), sess_options=opts,
                                                            providers=["CPUExecutionProvider"])
                except Exception as e:  # noqa: BLE001 — a broken download, a bad runtime
                    _WHY = f"The voice detection model would not load ({e}), so only hold-to-talk works."
            if _WHY:
                log.warning(_WHY)
        return _SESSION


def status() -> tuple[bool, str]:
    """(usable, why not)."""
    return _session() is not None, _WHY or ""


class Vad:
    def __init__(self, threshold: float = 0.5, min_silence_ms: int = 600, speech_pad_ms: int = 30) -> None:
        self._session = _session()
        self.ok = self._session is not None
        self.why = _WHY or ""
        self.threshold = threshold
        self.neg_threshold = max(threshold - 0.15, 0.01)
        self.min_silence_samples = SAMPLE_RATE * min_silence_ms / 1000
        self.speech_pad_samples = SAMPLE_RATE * speech_pad_ms / 1000
        self._sr = np.array(SAMPLE_RATE, dtype=np.int64)
        self.reset()

    def reset(self) -> None:
        self._state = np.zeros((2, 1, 128), dtype=np.float32)
        self._context = np.zeros((1, CONTEXT_SAMPLES), dtype=np.float32)
        self.triggered = False
        self.temp_end = 0
        self.current_sample = 0
        self.last_speech_end = 0
        self.in_speech = False

    def probability(self, frame: np.ndarray) -> float:
        """Speech probability of one 512-sample float32 frame (0 when the model is missing)."""
        if not self.ok:
            return 0.0
        x = np.concatenate([self._context, frame.reshape(1, -1).astype(np.float32)], axis=1)
        out, self._state = self._session.run(None, {"input": x, "state": self._state, "sr": self._sr})
        self._context = x[:, -CONTEXT_SAMPLES:]
        return float(out[0][0])

    def process(self, frame: np.ndarray) -> dict | None:
        """One 512-sample float32 frame. Returns {'start': n} / {'end': n} on a boundary."""
        n = len(frame)
        self.current_sample += n
        p = self.probability(frame)
        if p >= self.threshold and self.temp_end:
            self.temp_end = 0
        if p >= self.threshold and not self.triggered:
            self.triggered = self.in_speech = True
            start = max(self.last_speech_end, self.current_sample - self.speech_pad_samples - n)
            return {"start": int(start)}
        if p < self.neg_threshold and self.triggered:
            if not self.temp_end:
                self.temp_end = self.current_sample
            if self.current_sample - self.temp_end < self.min_silence_samples:
                return None
            end = self.temp_end + self.speech_pad_samples - n
            self.temp_end = 0
            self.triggered = self.in_speech = False
            self.last_speech_end = end
            return {"end": int(end)}
        return None

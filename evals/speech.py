"""Speech eval: does Noir hear the right thing, and only when he is spoken to?

    uv run python -m evals --only speech

Things you would say to (and near) a rover are spoken by lfm3-omni's own English voices
(cached in evals/.cache), then put through the real pipeline: noise and level changes → the
Listener (voice detection, browser-sized chunks) → the lfm3-omni ear → the wake matcher. The
two saved synthetic clips in tests/brain/fixtures go through the same path, and so do silence and
plain noise, which must come out as nothing at all.

One item passes when:
  said to him      it came out as one utterance, woke him, and the request survived (word error
                   rate of the request no worse than 0.2)
  not said to him  it did not wake him
  no speech        nothing was transcribed
"""

from __future__ import annotations

import hashlib
import json
import re
import statistics
import time
import urllib.request
import wave
from pathlib import Path
from typing import Callable

import numpy as np

from evals.report import percentile

CACHE = Path(__file__).parent / ".cache"
CLIPS = Path(__file__).parents[1] / "tests" / "brain" / "fixtures"
VOICES = ["male-american-english", "female-american-english", "male-british-english", "female-british-english"]
CONDITIONS = ["clean", "noisy", "quiet", "noise_first"]
RATE = 16000
MAX_COMMAND_WER = 0.2

#: (sentence, said to him?, the request he should act on)
CORPUS = [
    ("Noir, drive forward half a metre.", True, "drive forward half a metre"),
    ("Hey Noir, what do you see?", True, "what do you see"),
    ("Noir, turn left ninety degrees.", True, "turn left ninety degrees"),
    ("Okay Noir, follow me.", True, "follow me"),
    ("Noir, have you seen my keys?", True, "have you seen my keys"),
    ("Hey Noir, go back to your dock.", True, "go back to your dock"),
    ("Noir, what time is it?", True, "what time is it"),
    ("Hi Noir, how are you today?", True, "how are you today"),
    ("Noir, set a timer for five minutes.", True, "set a timer for five minutes"),
    ("Noir, who is in the room?", True, "who is in the room"),
    ("Noir, back up a little.", True, "back up a little"),
    ("Hey Noir, look around the room.", True, "look around the room"),
    ("Noir, stop.", True, "stop"),
    ("I need to finish this report by Friday.", False, ""),
    ("Can you pass me the charger?", False, ""),
    ("We watched an old film noir last night.", False, ""),
    ("We should get pizza tonight.", False, ""),
    ("I told Noir about it yesterday.", False, ""),
    ("Nora said she would call later.", False, ""),
    ("No, I already ate.", False, ""),
    ("Turn left at the end of the road.", False, ""),
]
#: The synthetic clips saved for the tests, and what is said in them (see their README).
RECORDED = [
    ("drive_and_turn.wav", "drive forward half a metre and then turn left"),
    ("hey_noir_what_do_you_see.wav", "what do you see in front of you"),
]
QUICK_SENTENCES = (0, 1, 3, 12, 13, 15)


# ── Sound ────────────────────────────────────────────────────────────────────────────────

def read_wav(path: Path) -> np.ndarray:
    with wave.open(str(path)) as w:
        return np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768


def tts(text: str, voice: str, host: str = "http://127.0.0.1:11434", model: str = "lfm3-omni", model_digest: str | None = None) -> np.ndarray:
    """The sentence in one of lfm3-omni's voices, 16 kHz mono. Cached on disk."""
    key = hashlib.sha1(f"{model_digest or model}|{voice}|{text}".encode()).hexdigest()[:16]
    path = CACHE / f"{key}.wav"
    if not path.exists():
        CACHE.mkdir(parents=True, exist_ok=True)
        body = json.dumps({"model": model, "input": text, "voice": voice, "response_format": "wav"}).encode()
        req = urllib.request.Request(f"{host}/v1/audio/speech", body, {"Content-Type": "application/json"})
        raw = urllib.request.urlopen(req, timeout=60).read()
        rate = int.from_bytes(raw[24:28], "little") or 24000
        pcm = np.frombuffer(raw[44: 44 + (len(raw) - 44) // 2 * 2], dtype=np.int16).astype(np.float32) / 32768
        x = np.interp(np.arange(0, len(pcm), rate / RATE), np.arange(len(pcm)), pcm).astype(np.float32)
        with wave.open(str(path), "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(RATE)
            w.writeframes((np.clip(x, -1, 1) * 32767).astype(np.int16).tobytes())
    return read_wav(path)


def room_noise(n: int, rng) -> np.ndarray:
    """Pink-ish room noise at unit level: white noise through a gentle low-pass."""
    white = rng.standard_normal(n).astype(np.float32)
    out = np.convolve(white, np.ones(8) / 8, mode="same").astype(np.float32)
    return out / (float(np.sqrt(np.mean(out ** 2))) or 1.0)


def condition(speech: np.ndarray, name: str, rng) -> np.ndarray:
    """The sentence as the microphone would get it: with silence around it, and for the other
    conditions room noise at 10 dB below the voice, the voice 20 dB down (across the room), or
    a second and a half of noise before anyone speaks."""
    lead, tail = int(0.8 * RATE), int(1.5 * RATE)
    x = np.concatenate([np.zeros(lead, np.float32), speech, np.zeros(tail, np.float32)])
    rms = float(np.sqrt(np.mean(speech ** 2))) or 1e-3
    if name == "clean":
        return x
    if name == "noisy":
        return x + room_noise(len(x), rng) * rms / 10 ** (10 / 20)
    if name == "quiet":
        return x * 10 ** (-20 / 20)
    if name == "noise_first":
        early = int(1.5 * RATE)
        return np.concatenate([np.zeros(early, np.float32), x]) + room_noise(len(x) + early, rng) * rms / 10 ** (15 / 20)
    raise ValueError(name)


def no_speech(rng) -> list[tuple[str, np.ndarray]]:
    """Sounds with nobody talking: they must be transcribed as nothing."""
    n = 4 * RATE
    knocks = np.zeros(n, np.float32)
    for at in (0.8, 1.1, 1.4, 2.6):
        i = int(at * RATE)
        knocks[i:i + 400] = (rng.standard_normal(400) * np.linspace(1, 0, 400) * 0.6).astype(np.float32)
    hum = (0.2 * np.sin(2 * np.pi * 100 * np.arange(n) / RATE)).astype(np.float32)
    return [("silence", np.zeros(n, np.float32)),
            ("quiet room noise", room_noise(n, rng) * 0.01),
            ("loud room noise", room_noise(n, rng) * 0.15),
            ("knocking", knocks),
            ("a low hum", hum)]


# ── Words ────────────────────────────────────────────────────────────────────────────────

_SPELLING = {"meters": "metres", "meter": "metre", "okay": "ok", "%": "percent", "centimeters": "centimetres"}


def normal_words(text: str) -> list[str]:
    """Words for comparing a transcript with what was said: lower case, number words as digits
    ("ninety" and "90" are the same word), one spelling of metre."""
    from src.tools import digits

    text = digits(text.lower().replace("’", "'").replace("%", " percent "))
    return [_SPELLING.get(w, w) for w in re.findall(r"[a-z0-9']+", text)]


def wer(ref: str, hyp: str) -> float:
    """Word error rate: the edits needed to turn the transcript into what was said, per word said."""
    r, h = normal_words(ref), normal_words(hyp)
    if not r:
        return 0.0 if not h else 1.0
    d = list(range(len(h) + 1))
    for i in range(1, len(r) + 1):
        prev, d[0] = d[0], i
        for j in range(1, len(h) + 1):
            cur = min(d[j] + 1, d[j - 1] + 1, prev + (r[i - 1] != h[j - 1]))
            prev, d[j] = d[j], cur
    return d[len(h)] / len(r)


def judge_item(addressed: bool | None, segments: int, woke: bool, command_wer: float | None) -> str | None:
    """Why an item fails, or None. `addressed` None means there was no speech in it at all."""
    if addressed is None:
        return None if segments == 0 else "transcribed words out of a sound with no speech in it"
    if not addressed:
        return "woke him, though it was not said to him" if woke else None
    if segments != 1:
        return f"came out as {segments} utterances, not one"
    if not woke:
        return "did not wake him"
    if command_wer is None or command_wer > MAX_COMMAND_WER:
        return f"the request was garbled (word error rate {command_wer if command_wer is not None else 1:.2f})"
    return None


# ── The run ──────────────────────────────────────────────────────────────────────────────

def _hear(audio: np.ndarray, ear) -> tuple[list[str], int, float]:
    """One stretch of microphone audio through the listener and the ear: (the transcripts that
    have words, how many utterances voice detection cut, seconds per transcription)."""
    from src.audio.listener import Listener

    utterances: list[np.ndarray] = []
    li = Listener(lambda u, m: utterances.append(u), lambda e: None)
    pcm = (np.clip(audio, -1, 1) * 32767).astype(np.int16).tobytes()
    for i in range(0, len(pcm), 1600):
        li.feed(pcm[i:i + 1600])
    started = time.time()
    heard = [ear.transcribe(u) for u in utterances]
    took = (time.time() - started) / max(1, len(utterances))
    return [h for h in heard if h], len(utterances), took


def run_speech(voices: int = 4, conditions: list[str] | None = None, quick: bool = False,
               say: Callable[[str], None] = print, saved=None, model_digest: str | None = None) -> dict:
    """Run the speech eval. Returns {"rows", "summary"}; "summary" has "error" if it could not run."""
    import ollama

    from src.audio.asr import Ear
    from src.audio.listener import Listener
    from src.audio.wake import WakeMatcher
    from src.brain import HOST, MODEL

    probe = Listener(lambda u, m: None, lambda e: None)
    if not probe.hands_free:
        return {"rows": [], "summary": {"error": probe.why or "the voice detection model is missing"}}
    ear, wake, rng = Ear(ollama.Client(host=HOST, timeout=120), MODEL), WakeMatcher(["noir"]), np.random.default_rng(7)
    conditions = ["clean"] if quick else (conditions or CONDITIONS)
    corpus = [CORPUS[i] for i in QUICK_SENTENCES] if quick else CORPUS
    rows: list[dict] = []

    def item(kind, label, text, addressed, command, audio):
        key = str(len(rows))
        previous = saved.get("speech", key) if saved else None
        if previous is not None:
            rows.append(previous)
            return
        heard, cut, took = _hear(audio, ear)
        transcript = " ".join(heard)
        woke = [w for w in (wake.match(h) for h in heard) if w is not None]
        command_wer = wer(command, woke[0]) if woke and addressed else None
        why = judge_item(addressed, len(heard), bool(woke), command_wer)
        rows.append({"kind": kind, "label": label, "text": text, "addressed": addressed, "heard": transcript,
                     "segments": len(heard), "vad_segments": cut, "woke": bool(woke),
                     "command": woke[0] if woke else None, "command_wer": command_wer,
                     "wer": wer(text, transcript) if addressed is not None else None,
                     "ear_ms": round(took * 1000), "pass": why is None, "why": why})
        if saved:
            saved.put("speech", key, rows[-1])
        say(f"{'·' if why is None else '✗'} {label:28} {text[:44]:44} → {transcript[:48]!r}"
            + (f"\n    ✗ {why}" if why else ""))

    for voice in VOICES[: 1 if quick else max(1, voices)]:
        for text, addressed, command in corpus:
            try:
                speech = tts(text, voice, HOST, MODEL, model_digest)
            except Exception as e:  # noqa: BLE001 — Ollama down: say so, score nothing
                return {"rows": rows, "summary": {"error": f"could not synthesise speech: {e}"[:200]}}
            for cond in conditions:
                item("spoken", f"{cond} · {voice.split('-')[0]} {voice.split('-')[1][:2]}", text, addressed, command,
                     condition(speech, cond, rng))
    for name, command in RECORDED:
        clip = read_wav(CLIPS / name)
        audio = np.concatenate([np.zeros(int(0.8 * RATE), np.float32), clip, np.zeros(int(1.5 * RATE), np.float32)])
        item("recorded", "saved synthetic clip", command, True, command, audio)
    for name, audio in no_speech(rng):
        item("no_speech", "no speech", name, None, "", audio)
    return {"rows": rows, "summary": summarise(rows)}


def summarise(rows: list[dict]) -> dict:
    """Pass counts and the rates behind them, overall and per condition."""
    said = [r for r in rows if r["addressed"]]
    other = [r for r in rows if r["addressed"] is False]
    quiet = [r for r in rows if r["addressed"] is None]
    cmd = [r["command_wer"] for r in said if r["command_wer"] is not None]
    ears = sorted(r["ear_ms"] for r in rows if r["segments"])
    by: dict[str, dict] = {}
    for r in rows:
        key = r["label"].split(" · ")[0] if r["kind"] == "spoken" else r["label"]
        b = by.setdefault(key, {"passed": 0, "of": 0})
        b["passed"] += bool(r["pass"])
        b["of"] += 1
    return {
        "passed": sum(bool(r["pass"]) for r in rows), "of": len(rows),
        "woke": sum(r["woke"] for r in said), "said_to_him": len(said),
        "false_wakes": sum(r["woke"] for r in other), "not_said_to_him": len(other),
        "heard_nothing": sum(r["segments"] == 0 for r in quiet), "no_speech": len(quiet),
        "command_wer": round(statistics.mean(cmd), 3) if cmd else None,
        "ear_ms_p50": percentile(ears, 50), "ear_ms_p90": percentile(ears, 90),
        "by_condition": by,
    }

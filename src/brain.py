"""Noir's model client: lfm3-omni through Ollama for thinking, seeing, hearing and speaking,
and embeddinggemma for memory search. Implements `contracts.Model`.

Every thinking call is constrained by Ollama's `format` to a JSON schema, so the shape of an
answer is guaranteed and only its content is the model's. A schema answer that comes back
broken (cut short mid-string) is asked for once more before anyone has to cope with it.

Nothing here raises for an ordinary failure: Ollama down or slow gives "" / an empty Scene /
[] and the reason in `last_error`, so a hiccup never ends a conversation.

The planners, guards and the spoken line live in `src/agent.py`; this file only talks to the
models. History is kept there too, as text: pictures are never resent.
"""

from __future__ import annotations

import base64
import json
import logging
import os
import re
import threading
from difflib import SequenceMatcher
from types import SimpleNamespace

import httpx
import ollama
import numpy as np

from src.contracts import Box, Scene

log = logging.getLogger("brain")

#: The one model. Overridable for experiments, but everything here is tuned for it.
MODEL = os.environ.get("NOIR_MODEL", "lfm3-omni")
EMBED_MODEL = os.environ.get("NOIR_EMBED_MODEL", "embeddinggemma-2:440m-nvfp4-text-vision")
HOST = os.environ.get("OLLAMA_HOST", "http://127.0.0.1:11434").rstrip("/")
if not HOST.startswith("http"):
    HOST = "http://" + HOST
KEEP_ALIVE = "60m"

HAZARDS = ("none", "drop", "stairs", "cable", "liquid", "glass", "pet", "clutter", "other")

SCENE_SYSTEM = (
    "You are the eyes of a small rover that drives on the floor. Report what is in the camera picture: "
    "a one-sentence caption, the things in it (short names without articles, at most four words each), "
    "how many people are in it, any hazard for a small rover on the floor (\"none\" if there is none), "
    "and how things relate to each other (thing, predicate, other thing). Report only what is actually "
    "in the picture.")
ANSWER_NOTE = "Also answer this question about the picture in \"answer\", in one short sentence, from the picture only: "

_RELATION = {"type": "object", "properties": {"thing": {"type": "string"}, "predicate": {"type": "string"},
                                              "other": {"type": "string"}},
             "required": ["thing", "predicate", "other"]}


def _scene_schema(question: bool) -> dict:
    # The answer comes first: with it last, a long list of relations used up the tokens and the
    # answer was cut off (measured on a simulator frame).
    props = {"answer": {"type": "string"}} if question else {}
    props |= {
        "caption": {"type": "string"},
        "objects": {"type": "array", "maxItems": 8, "items": {"type": "string"}},
        "people": {"type": "integer"},
        "hazard": {"type": "string", "enum": list(HAZARDS)},
        "relations": {"type": "array", "maxItems": 4, "items": _RELATION},
    }
    return {"type": "object", "properties": props, "required": list(props)}


#: lfm3-omni's own box format: 0..1000 on both axes. Measured against a drawn picture, this
#: shape was clearly closer than asking for fractions or x1/y1 fields.
LOCATE_SCHEMA = {"type": "array", "items": {"type": "object", "properties": {
    "bbox_2d": {"type": "array", "items": {"type": "integer"}, "minItems": 4, "maxItems": 4},
    "label": {"type": "string"}}, "required": ["bbox_2d", "label"]}}
PERSON_WORDS = {"person", "people", "man", "woman", "child", "kid", "face", "human", "someone", "somebody"}

_ARTICLE = re.compile(r"^(?:a|an|the|some|two|three|several|many)\s+", re.I)


def clean_label(label: str) -> str | None:
    """"A red mug." → "red mug". Labels over four words are a sentence, not a name: dropped."""
    label = " ".join(str(label).replace("_", " ").split()).strip(" .,;:!?\"'").lower()
    label = _ARTICLE.sub("", label)
    if not label or len(label.split()) > 4 or not re.search(r"[a-z]", label):
        return None
    return label


class Brain:
    """The model client. One instance is shared by the turn, the eyes, memory and the diary."""

    def __init__(self, model: str = MODEL, embed_model: str = EMBED_MODEL, host: str = HOST,
                 client=None) -> None:
        self.model = model
        self.embed_model = embed_model
        self.host = host
        self.client = client or ollama.Client(host=host, timeout=120)
        self.last_error: str | None = None
        self._turns = 0
        self._busy_lock = threading.Lock()
        self.ready = False

    # ── Turn gate ───────────────────────────────────────────────────────────

    def turn_started(self) -> None:
        with self._busy_lock:
            self._turns += 1

    def turn_done(self) -> None:
        with self._busy_lock:
            self._turns = max(0, self._turns - 1)

    def background_ok(self) -> bool:
        """False from the moment a turn starts until its line has been spoken."""
        with self._busy_lock:
            return self._turns == 0

    # ── Model ───────────────────────────────────────────────────────────────

    def available(self) -> bool:
        """Is the model pulled? False also when Ollama isn't running."""
        try:
            names = {m.model for m in self.client.list().models}
        except Exception:  # noqa: BLE001 — Ollama down
            return False
        return self.model in names or f"{self.model}:latest" in names

    def warm(self) -> bool:
        """Load both models into memory and keep them there."""
        try:
            self.client.generate(model=self.model, prompt="", keep_alive=KEEP_ALIVE)
            self.embed_texts(["warm"])
            self.ready = True
            self.last_error = None
        except Exception as e:  # noqa: BLE001
            self.ready = False
            self.last_error = f"{type(e).__name__}: {e}"[:200]
            log.warning("warm-up failed: %s", e)
        return self.ready

    def _call(self, messages: list[dict], schema: dict | None, temperature: float, num_predict: int):
        kwargs = dict(model=self.model, messages=messages, keep_alive=KEEP_ALIVE,
                      options={"temperature": temperature, "num_predict": num_predict})
        if schema is not None:
            kwargs["format"] = schema
        res = self.client.chat(**kwargs)
        return (res.message.content or "").strip(), res

    def chat(self, messages: list[dict], schema: dict | None, temperature: float, num_predict: int):
        """One constrained call: (raw text, response). The response has `eval_count`; it is a
        stand-in with `failed=True` when Ollama could not be reached. A schema answer that
        doesn't parse is asked for once more (the model sometimes cuts one short)."""
        try:
            raw, res = self._call(messages, schema, temperature, num_predict)
            if schema is not None and not _parses(raw):
                log.info("broken JSON from the model, asking once more: %.80s", raw)
                raw, res = self._call(messages, schema, temperature, num_predict)
            self.last_error = None
            return raw, res
        except Exception as e:  # noqa: BLE001 — Ollama down, model missing, timeout
            self.last_error = f"{type(e).__name__}: {e}"[:200]
            log.warning("model call failed: %s", e)
            return "", SimpleNamespace(eval_count=0, failed=True)

    def write(self, system: str, user: str, schema: dict | None = None,
              images: list[bytes] | None = None, max_tokens: int = 400) -> str:
        """One free-form or schema-constrained completion. "" on failure."""
        msg: dict = {"role": "user", "content": user}
        if images:
            msg["images"] = list(images)
        raw, res = self.chat([{"role": "system", "content": system}, msg], schema, 0.3, max_tokens)
        return "" if getattr(res, "failed", False) else raw

    # ── Seeing ──────────────────────────────────────────────────────────────

    def scene(self, jpeg: bytes, question: str | None = None) -> tuple[Scene, str | None]:
        """What is in the picture, and the answer if a question was asked. Never raises."""
        question = " ".join((question or "").split())[:300] or None
        user = {"role": "user", "content": (ANSWER_NOTE + question) if question else "Report the picture.",
                "images": [jpeg]}
        raw, res = self.chat([{"role": "system", "content": SCENE_SYSTEM}, user],
                             _scene_schema(bool(question)), 0.0, 480)
        try:
            data = json.loads(raw)
            if not isinstance(data, dict):
                raise TypeError
        except (json.JSONDecodeError, TypeError):
            data = salvage_scene(raw)          # cut short twice: keep what was written
        if not data:
            return Scene(), None
        return parse_scene(data), (_line(data.get("answer")) or None) if question else None

    def locate(self, jpeg: bytes, names: list[str]) -> list[Box]:
        """Boxes (fractions of the frame) for the named things that are actually in view."""
        names = [n for n in (clean_label(n) for n in names) if n][:6]
        if not names:
            return []
        raw, _ = self.chat([{"role": "user", "content": f"Detect {', '.join(names)}. Output JSON boxes.",
                             "images": [jpeg]}], LOCATE_SCHEMA, 0.0, 240)
        try:
            items = json.loads(raw)
        except json.JSONDecodeError:
            return []
        return parse_boxes(items, names)

    # ── Embeddings ──────────────────────────────────────────────────────────

    def embed_texts(self, texts: list[str]) -> list[list[float]]:
        return self._embed([str(t) for t in texts]) if texts else []

    def embed_images(self, jpegs: list[bytes]) -> list[list[float]]:
        return self._embed([{"image": base64.b64encode(j).decode()} for j in jpegs]) if jpegs else []

    def _embed(self, inputs: list) -> list[list[float]]:
        try:
            r = httpx.post(f"{self.host}/api/embed", json={"model": self.embed_model, "input": inputs,
                                                           "keep_alive": KEEP_ALIVE}, timeout=60)
            r.raise_for_status()
            out = r.json().get("embeddings") or []
            return out if len(out) == len(inputs) else []
        except Exception as e:  # noqa: BLE001
            self.last_error = f"embedding failed: {e}"[:200]
            log.warning("embedding failed: %s", e)
            return []

    # ── Hearing and speaking (the work is in src/audio) ─────────────────────

    def transcribe(self, audio: np.ndarray) -> str:
        from src.audio.asr import Ear

        return Ear(self.client, self.model).transcribe(audio)

    def speech(self, text: str, voice: str) -> tuple[int, np.ndarray]:
        from src.audio.voice import synthesise

        return synthesise(text, voice, self.model, self.host)


def _parses(raw: str) -> bool:
    try:
        json.loads(raw)
        return True
    except (json.JSONDecodeError, TypeError):
        return False


def _line(text) -> str:
    return " ".join(str(text or "").split())[:400]


def salvage_scene(raw: str) -> dict:
    """The fields of a scene answer that was cut off mid-way: the answer, the caption, the
    objects list if it closed, the people count. {} if there is nothing usable."""
    out: dict = {}
    for key in ("answer", "caption", "hazard"):
        m = re.search(rf'"{key}"\s*:\s*"((?:[^"\\]|\\.)*)"', raw)
        if m:
            out[key] = m.group(1)
    m = re.search(r'"objects"\s*:\s*(\[[^\]]*\])', raw)
    if m:
        try:
            out["objects"] = json.loads(m.group(1))
        except json.JSONDecodeError:
            pass
    m = re.search(r'"people"\s*:\s*(\d+)', raw)
    if m:
        out["people"] = int(m.group(1))
    return out


def parse_scene(data: dict) -> Scene:
    objects: list[str] = []
    for o in data.get("objects") or []:
        label = clean_label(o)
        if label and label not in objects:
            objects.append(label)
    try:
        people = max(0, min(50, int(data.get("people") or 0)))
    except (TypeError, ValueError):
        people = 0
    hazard = data.get("hazard") if data.get("hazard") in HAZARDS else "none"
    relations = []
    for r in data.get("relations") or []:
        if not isinstance(r, dict):
            continue
        a, b = clean_label(r.get("thing", "")), clean_label(r.get("other", ""))
        pred = " ".join(str(r.get("predicate", "")).lower().split())
        if a and b and pred and len(pred.split()) <= 4 and a != b:
            relations.append([a, pred, b])
    return Scene(caption=_line(data.get("caption")), objects=objects, people=people, hazard=hazard,
                 relations=relations[:6])


def parse_boxes(items, names: list[str]) -> list[Box]:
    """lfm3-omni's [x1, y1, x2, y2] on 0..1000 → fractions. Only labels that match a name asked
    for are kept: asked for a mug that isn't there, the model boxes the nearest round thing."""
    out: list[Box] = []
    if not isinstance(items, list):
        return out
    for item in items:
        if not isinstance(item, dict):
            continue
        coords = item.get("bbox_2d")
        label = clean_label(item.get("label", "")) or ""
        name = _matching_name(label, names)
        if name is None or not isinstance(coords, list) or len(coords) != 4:
            continue
        try:
            x1, y1, x2, y2 = (float(c) for c in coords)
        except (TypeError, ValueError):
            continue
        scale = 1000.0 if max(x1, y1, x2, y2) > 1.0 else 1.0
        x1, x2 = sorted((min(1.0, max(0.0, x1 / scale)), min(1.0, max(0.0, x2 / scale))))
        y1, y2 = sorted((min(1.0, max(0.0, y1 / scale)), min(1.0, max(0.0, y2 / scale))))
        if x2 - x1 < 0.01 or y2 - y1 < 0.01:
            continue
        kind = "person" if name in PERSON_WORDS else "thing"
        out.append(Box(label=name, x1=round(x1, 3), y1=round(y1, 3), x2=round(x2, 3), y2=round(y2, 3), kind=kind))
    return out


def _matching_name(label: str, names: list[str]) -> str | None:
    if not label:
        return None
    for n in names:
        if n == label or n in label or label in n:
            return n
    best = max(names, key=lambda n: SequenceMatcher(None, n, label).ratio())
    return best if SequenceMatcher(None, best, label).ratio() >= 0.75 else None

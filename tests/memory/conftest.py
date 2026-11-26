"""Shared pieces for the memory, eyes, faces and diary tests: a scripted model with
deterministic embeddings, a robot that hands over frames on demand, a bus that records, and a
clock that only moves when told."""

from __future__ import annotations

import hashlib
import io
import re
from typing import Callable

import numpy as np
import pytest
from PIL import Image, ImageDraw

from src.contracts import Box, Frame, Scene, Sensors
from src.memory import Store

DIM = 256

# The fake text embedding is a bag of concepts: words map to a concept (synonyms share one),
# template and filler words are ignored. So "mug" and "coffee mug" mean the same, while "red
# mug" and "red rug" share only "red".
_SYNONYMS = {"cup": "mug", "coffee": "mug", "mugs": "mug", "sofa": "couch", "shoes": "shoe",
             "pair": "shoe", "kitty": "cat", "sneakers": "shoe"}
_FILLER = {"a", "an", "the", "of", "photo", "task", "search", "result", "query", "on", "in", "is", "and",
           "with", "at", "near", "by", "some"}


_SLOTS: dict[str, int] = {}


def _slot(word: str) -> int:
    """One dimension per concept, never shared, so unrelated words are exactly orthogonal."""
    if word not in _SLOTS:
        _SLOTS[word] = len(_SLOTS) % DIM
    return _SLOTS[word]


def text_vec(text: str) -> list[float]:
    v = np.zeros(2 * DIM, np.float32)
    for w in re.findall(r"[a-z]+", text.lower()):
        if w in _FILLER:
            continue
        v[_slot(_SYNONYMS.get(w, w))] += 1.0
    if not v.any():
        v[_slot("<empty>")] = 1.0
    return v.tolist()


def pixel_vec(jpeg: bytes) -> list[float]:
    """A picture's own fingerprint, in different dimensions from text so the two never match."""
    img = Image.open(io.BytesIO(jpeg)).convert("L").resize((16, 16))
    a = np.asarray(img, np.float32).reshape(-1)
    a = a - a.mean()
    v = np.zeros(2 * DIM, np.float32)
    v[DIM:] = a if a.any() else 1.0
    return v.tolist()


def jpeg(color=(40, 40, 40), size=(640, 480), shapes: list[tuple] = ()) -> bytes:
    img = Image.new("RGB", size, color)
    d = ImageDraw.Draw(img)
    for kind, box, fill in shapes:
        (d.ellipse if kind == "circle" else d.rectangle)(box, fill=fill)
    out = io.BytesIO()
    img.save(out, "JPEG", quality=90)
    return out.getvalue()


class FakeModel:
    """Implements `contracts.Model` from a script. `scenes` is a list or a function of the
    jpeg; `pictures` maps a jpeg to words, so text-to-image search has something to find."""

    def __init__(self, scenes: list[Scene] | Callable[[bytes], Scene] | None = None, clock=None) -> None:
        self.scenes = scenes if scenes is not None else []
        self.pictures: dict[str, str] = {}
        self.calls: list[tuple] = []
        self.free = True
        self.answer = "an answer"
        self.boxes: list[Box] = []
        self.written = ""
        self.clock = clock
        self.scene_takes = 0.0
        self.sizes: list[tuple[int, int]] = []

    def picture(self, jpeg_bytes: bytes, words: str) -> None:
        self.pictures[hashlib.sha1(jpeg_bytes).hexdigest()] = words

    def scene(self, jpeg_bytes, question=None):
        self.calls.append(("scene", question))
        self.sizes.append(Image.open(io.BytesIO(jpeg_bytes)).size)
        if self.clock is not None:
            self.clock.advance(self.scene_takes)
        if callable(self.scenes):
            s = self.scenes(jpeg_bytes)
        elif self.scenes:
            s = self.scenes.pop(0) if len(self.scenes) > 1 else self.scenes[0]
        else:
            s = Scene()
        return s, (self.answer if question else None)

    def locate(self, jpeg_bytes, names):
        self.calls.append(("locate", tuple(names)))
        return list(self.boxes)

    def embed_texts(self, texts):
        self.calls.append(("embed_texts", len(texts)))
        return [text_vec(t) for t in texts]

    def embed_images(self, jpegs):
        self.calls.append(("embed_images", len(jpegs)))
        out = []
        for j in jpegs:
            words = self.pictures.get(hashlib.sha1(j).hexdigest())
            out.append(text_vec(words) if words else pixel_vec(j))
        return out

    def write(self, system, user, schema=None, images=None, max_tokens=400):
        self.calls.append(("write", user))
        if callable(self.written):
            return self.written(user)
        if isinstance(self.written, list):
            return self.written.pop(0) if self.written else ""
        return self.written

    def background_ok(self):
        return self.free

    def count(self, kind: str) -> int:
        return sum(1 for c in self.calls if c[0] == kind)


class Clock:
    def __init__(self, t: float = 1_764_000_000.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, s: float) -> None:
        self.t += s


class FakeRobot:
    kind = "fake"

    def __init__(self) -> None:
        self._cb = None
        self._frame: Frame | None = None
        self.state = Sensors(odom_ok=True, battery_pct=90.0)
        self._n = 0

    def on_frame(self, cb) -> None:
        self._cb = cb

    def show(self, data: bytes) -> Frame:
        self._n += 1
        self._frame = Frame(jpeg=data, ts=0.0, id=self._n)
        if self._cb:
            self._cb(self._frame)
        return self._frame

    def frame(self):
        return self._frame

    def sensors(self) -> Sensors:
        return self.state


class FakeBus:
    def __init__(self) -> None:
        self.events: list[dict] = []

    def publish(self, type: str, **data) -> None:
        self.events.append({"type": type, **data})

    def subscribe(self, cb):
        return lambda: None

    def of(self, type: str) -> list[dict]:
        return [e for e in self.events if e["type"] == type]


class FakeSim:
    def people_in(self, jpeg):
        return self.visible_people()

    """Stands in for `sim.visible_people()`."""

    def __init__(self) -> None:
        self.people: list[tuple[str | None, Box]] = []

    def visible_people(self):
        return list(self.people)


@pytest.fixture
def model():
    return FakeModel()


@pytest.fixture
def store(tmp_path, model):
    s = Store(tmp_path / "memory.db", model=model)
    yield s
    s.close()


@pytest.fixture
def clock():
    return Clock()

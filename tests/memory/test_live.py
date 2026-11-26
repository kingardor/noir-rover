"""Memory against the real embedding model, through Ollama directly. Run with
`uv run pytest tests/memory -m live`. Needs `embeddinggemma-2:440m-nvfp4-text-vision` pulled."""

from __future__ import annotations

import base64
import io

import httpx
import numpy as np
import pytest
from PIL import Image, ImageDraw

from src.contracts import Scene, Sensors
from src.eyes import SAME_SCENE, shrink
from src.memory import Store

pytestmark = pytest.mark.live

OLLAMA = "http://localhost:11434"
EMBED = "embeddinggemma-2:440m-nvfp4-text-vision"


class OllamaEmbeddings:
    """Just the embedding half of `contracts.Model`."""

    def _embed(self, inputs: list) -> list[list[float]]:
        r = httpx.post(f"{OLLAMA}/api/embed", json={"model": EMBED, "input": inputs}, timeout=120)
        r.raise_for_status()
        return r.json()["embeddings"]

    def embed_texts(self, texts):
        return self._embed(list(texts))

    def embed_images(self, jpegs):
        return self._embed([{"image": base64.b64encode(j).decode()} for j in jpegs])

    def background_ok(self):
        return True


def _jpeg(img: Image.Image) -> bytes:
    out = io.BytesIO()
    img.save(out, "JPEG", quality=85)
    return shrink(out.getvalue())


def sunny_field() -> bytes:
    img = Image.new("RGB", (1280, 720), (110, 170, 235))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 450, 1280, 720), fill=(60, 150, 50))
    d.ellipse((950, 80, 1150, 280), fill=(255, 215, 40))
    for x in range(0, 1280, 40):
        d.line((x, 450, x + 10, 420), fill=(40, 120, 30), width=4)
    return _jpeg(img)


def chessboard() -> bytes:
    img = Image.new("RGB", (1280, 720), (90, 60, 40))
    d = ImageDraw.Draw(img)
    s = 80
    for r in range(8):
        for c in range(8):
            fill = (235, 230, 215) if (r + c) % 2 == 0 else (25, 25, 25)
            d.rectangle((320 + c * s, 40 + r * s, 320 + (c + 1) * s, 40 + (r + 1) * s), fill=fill)
    return _jpeg(img)


@pytest.fixture(scope="module")
def model():
    m = OllamaEmbeddings()
    try:
        m.embed_texts(["ping"])
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"Ollama or the embedding model is not available: {e}")
    return m


def test_text_to_image_ranks_the_right_picture_first(tmp_path, model):
    store = Store(tmp_path / "m.db", model=model)
    here = Sensors(odom_ok=True)
    # labels that say nothing about the pictures, so only the images can answer
    field_id, _ = store.remember_look(sunny_field(), Scene(objects=["poster"]), here, 1000.0)
    board_id, _ = store.remember_look(chessboard(), Scene(objects=["box"]), here, 1001.0)
    assert field_id != board_id and len(store.things()) == 2
    assert store.recall("a chessboard")[0].frame_id == board_id
    assert store.recall("sunny day over a green field")[0].frame_id == field_id
    assert store.recall("an elephant") == []      # below the floor: never seen
    store.close()


def test_label_merging_with_real_embeddings(tmp_path, model):
    store = Store(tmp_path / "m.db", model=model)
    for i, label in enumerate(["red mug", "red rug", "mug", "coffee mug"]):
        store.remember_look(_jpeg(Image.new("RGB", (64, 64), (i * 40, 0, 0))), Scene(objects=[label]), None, 1000.0 + i)
    labels = sorted(t["label"] for t in store.things())
    assert labels == ["mug", "red mug", "red rug"]
    store.close()


def test_change_gate_threshold_on_drawn_frames(model):
    field, board = sunny_field(), chessboard()
    noisy = np.asarray(Image.open(io.BytesIO(field)), np.float32)
    noisy = noisy + np.random.default_rng(0).normal(0, 6, noisy.shape)
    noisy_jpeg = _jpeg(Image.fromarray(np.clip(noisy, 0, 255).astype("uint8")))
    a, b, c = (np.asarray(v) for v in model.embed_images([field, noisy_jpeg, board]))

    def cos(x, y):
        return float(x @ y / np.linalg.norm(x) / np.linalg.norm(y))

    assert cos(a, b) >= SAME_SCENE        # sensor noise: the same scene
    assert cos(a, c) < SAME_SCENE         # a different scene

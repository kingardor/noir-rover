"""Faces with OpenCV's YuNet and SFace. Needs models/ (scripts/fetch_face_models.py) for the
recognition tests; without the files those are skipped and the "missing" test still runs."""

from __future__ import annotations

import io
import shutil
from pathlib import Path

import pytest
from PIL import Image, ImageOps

from src.faces import SFACE, SFACE_THRESHOLD, YUNET, Faces
from src.memory import Store

from .conftest import jpeg

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / "models"
JAMES = ROOT / "faces" / "James.jpg"
have_models = (MODELS / YUNET).exists() and (MODELS / SFACE).exists() and JAMES.exists()
needs_models = pytest.mark.skipif(not have_models, reason="face models not downloaded")


def mirrored(path: Path) -> bytes:
    img = ImageOps.mirror(Image.open(path).convert("RGB"))
    out = io.BytesIO()
    img.save(out, "JPEG", quality=90)
    return out.getvalue()


@pytest.fixture
def store(tmp_path):
    s = Store(tmp_path / "m.db")
    yield s
    s.close()


def test_missing_models_find_nobody_and_say_why(tmp_path, store, capsys):
    faces = Faces(store, models_dir=tmp_path / "nothing", faces_dir=None)
    assert not faces.ready and "missing" in faces.why
    assert faces.detect(jpeg()) == []
    assert faces.introduce("Alice", jpeg())["ok"] is False
    assert capsys.readouterr().out.count("missing") == 1


@needs_models
def test_a_photo_matches_itself_and_not_a_blank(store):
    faces = Faces(store, models_dir=MODELS, faces_dir=None)
    pid = store.ensure_person("James")
    res = faces.introduce("James", JAMES.read_bytes())
    assert res["ok"] and res["captured"] == 1 and res["person"]["id"] == pid
    seen = faces.detect(JAMES.read_bytes())
    assert len(seen) == 1 and seen[0].name == "James" and seen[0].score > SFACE_THRESHOLD
    box = seen[0].box
    assert 0 <= box.x1 < box.x2 <= 1 and 0 <= box.y1 < box.y2 <= 1 and box.kind == "person"
    assert faces.detect(jpeg((255, 255, 255))) == []


@needs_models
def test_enrols_the_faces_folder_once(tmp_path, store):
    folder = tmp_path / "faces"
    folder.mkdir()
    shutil.copy(JAMES, folder / "James.jpg")
    faces = Faces(store, models_dir=MODELS, faces_dir=folder)
    assert store.known_names() == ["James"]
    assert faces.enrol_folder(folder) == []                # already there: not again
    assert len(store.face_refs()) == 1
    store.forget_person(store.person_id("James"))
    assert Faces(store, models_dir=MODELS, faces_dir=folder).enrol_folder(folder) == []   # forgotten stays forgotten


@needs_models
def test_introduce_wants_a_new_angle(store):
    faces = Faces(store, models_dir=MODELS, faces_dir=None)
    assert faces.introduce("James", JAMES.read_bytes())["captured"] == 1
    again = faces.introduce("James", JAMES.read_bytes())
    assert again["ok"] is False and "angle" in again["why"] and again["captured"] == 1
    assert faces.introduce("James", jpeg())["why"].startswith("I can't see a face")
    assert faces.introduce("", JAMES.read_bytes())["why"] == "I need a name."


@needs_models
def test_introduce_refuses_someone_else(store):
    faces = Faces(store, models_dir=MODELS, faces_dir=None)
    faces.introduce("James", JAMES.read_bytes())
    res = faces.introduce("Bob", mirrored(JAMES))
    assert res["ok"] is False and "James" in res["why"]


@needs_models
def test_an_unknown_face_becomes_a_stranger_after_a_few_looks(store):
    faces = Faces(store, models_dir=MODELS, faces_dir=None)
    data = JAMES.read_bytes()
    first = [faces.scan(data, ts=100.0 + i * 0.2) for i in range(3)]
    assert [r[0][1] for r in first[:2]] == [None, None]
    pid = first[2][0][1]
    assert pid is not None and store.person(pid)["known"] is False
    face, again = faces.scan(data, ts=101.0)[0]
    assert again == pid and face.name is None and face.score > SFACE_THRESHOLD
    res = faces.introduce("James", mirrored(JAMES))       # naming the stranger keeps them
    assert res["ok"] and res["person"]["id"] == pid and res["person"]["name"] == "James"
    assert faces.detect(data)[0].name == "James"

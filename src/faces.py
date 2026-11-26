"""Recognising people: OpenCV's YuNet finds faces, SFace turns each into 128 numbers, and a
face matches a person when it is close enough to one of their reference pictures.

Replaces InsightFace from the old build (about 40 MB of models instead of several hundred).
The models live in models/ (`scripts/fetch_face_models.py`); without them nobody is found and
the reason is said once. Everyone in faces/<Name>.jpg is enrolled at start, as before.

`SimFaces` gives the simulator the same interface from `sim.visible_people()`, so Follow and
People work without a real face.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

from src.contracts import Box, FaceSeen

MODELS_DIR = Path("models")
FACES_DIR = Path("faces")
YUNET = "face_detection_yunet_2023mar.onnx"
SFACE = "face_recognition_sface_2021dec.onnx"

# SFace's cosine threshold from the OpenCV model zoo. The old 0.35 belonged to InsightFace and
# does not carry over; re-check it on real faces from the robot's camera (see docs/ROBOT_DAY.md).
SFACE_THRESHOLD = 0.363
DETECT_SCORE = 0.8           # YuNet confidence below this is not a face
DETECT_LONG_SIDE = 640       # frames are scaled down to this before detection
WANTED_REFS = 5              # reference angles kept per person
SAME_ANGLE = 0.90            # a new reference this close to an old one adds nothing
LOOKS_LIKE_MARGIN = 0.10     # introduce refuses a face that is clearly someone else
STRANGER_HITS = 3            # an unknown face seen this many times in...
STRANGER_WINDOW_S = 4.0      # ...this window becomes a stranger worth remembering
STRANGER_MIN_PX = 40         # and only if it is at least this tall (pixels, after scaling)
STRANGER_SCORE = 0.85        # and clearly a face


def _unit(v: Any) -> np.ndarray:
    a = np.asarray(v, dtype=np.float32).reshape(-1)
    n = float(np.linalg.norm(a))
    return a / n if n else a


def _decode(jpeg: bytes):
    import cv2

    try:
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    except Exception:  # noqa: BLE001
        return None
    if img is None:
        return None
    h, w = img.shape[:2]
    s = DETECT_LONG_SIDE / max(h, w)
    if s < 1:
        img = cv2.resize(img, (max(1, int(w * s)), max(1, int(h * s))), interpolation=cv2.INTER_AREA)
    return img


def _crop_jpeg(img, row, margin: float = 0.25) -> bytes | None:
    import cv2

    h, w = img.shape[:2]
    x, y, bw, bh = (float(v) for v in row[:4])
    x1, y1 = int(max(0, x - bw * margin)), int(max(0, y - bh * margin))
    x2, y2 = int(min(w, x + bw * (1 + margin))), int(min(h, y + bh * (1 + margin)))
    if x2 <= x1 or y2 <= y1:
        return None
    ok, buf = cv2.imencode(".jpg", img[y1:y2, x1:x2], [cv2.IMWRITE_JPEG_QUALITY, 90])
    return buf.tobytes() if ok else None


class Faces:
    """`scan(jpeg)` → [(FaceSeen, person id or None)]; `detect(jpeg)` → [FaceSeen] (the contract
    shape: name None means a stranger). Strangers who stay in view long enough are remembered,
    so the next visit is the same stranger, and naming them later keeps their history."""

    def __init__(self, memory: Any, threshold: float = SFACE_THRESHOLD, models_dir: str | Path = MODELS_DIR,
                 faces_dir: str | Path | None = FACES_DIR, enrol: bool = True) -> None:
        self.memory = memory
        self.threshold = float(threshold)
        self.ready = False
        self.why = ""
        self._lock = threading.Lock()
        self._det = self._rec = None
        self._refs: tuple[list[int], list[str | None], np.ndarray] | None = None
        self._refs_version = -1
        self._pending: list[dict] = []
        self._load(Path(models_dir))
        if enrol and self.ready and faces_dir:
            self.enrol_folder(faces_dir)

    def _load(self, models_dir: Path) -> None:
        yunet, sface = models_dir / YUNET, models_dir / SFACE
        if not yunet.exists() or not sface.exists():
            self.why = "The face models are missing, so I can't recognise anyone. Run scripts/fetch_face_models.py."
            print(f"[faces] {self.why}", flush=True)
            return
        try:
            import cv2

            self._det = cv2.FaceDetectorYN.create(str(yunet), "", (320, 320), DETECT_SCORE, 0.3, 20)
            self._rec = cv2.FaceRecognizerSF.create(str(sface), "")
            self.ready = True
        except Exception as e:  # noqa: BLE001 — no faces is a state, not a crash
            self.why = "The face models would not load, so I can't recognise anyone."
            print(f"[faces] {self.why} ({e})", flush=True)

    # ── Finding and describing faces ────────────────────────────────────────────────────

    def _find(self, img) -> list[tuple[Any, np.ndarray]]:
        """[(YuNet row, unit embedding)], biggest face first. Call with the lock held."""
        h, w = img.shape[:2]
        self._det.setInputSize((w, h))
        _, rows = self._det.detect(img)
        if rows is None:
            return []
        out = []
        for row in sorted(rows, key=lambda r: -(r[2] * r[3])):
            try:
                emb = _unit(self._rec.feature(self._rec.alignCrop(img, row)))
            except Exception:  # noqa: BLE001 — a face too close to the edge to align
                continue
            out.append((row, emb))
        return out

    def _refs_now(self) -> tuple[list[int], list[str | None], np.ndarray]:
        version = getattr(self.memory, "people_version", 0)
        if self._refs is None or version != self._refs_version:
            refs = self.memory.face_refs() if self.memory is not None else []
            refs = [r for r in refs if len(r[2]) == 128]
            self._refs = ([r[0] for r in refs], [r[1] for r in refs],
                          np.stack([_unit(r[2]) for r in refs]) if refs else np.zeros((0, 128), np.float32))
            self._refs_version = version
        return self._refs

    def _best(self, emb: np.ndarray) -> tuple[int | None, str | None, float]:
        pids, names, m = self._refs_now()
        if not pids:
            return None, None, 0.0
        sims = m @ emb
        i = int(np.argmax(sims))
        return pids[i], names[i], float(sims[i])

    def scan(self, jpeg: bytes, ts: float | None = None) -> list[tuple[FaceSeen, int | None]]:
        if not self.ready or not jpeg:
            return []
        ts = time.time() if ts is None else ts
        img = _decode(jpeg)
        if img is None:
            return []
        h, w = img.shape[:2]
        out = []
        with self._lock:
            for row, emb in self._find(img):
                pid, name, score = self._best(emb)
                if score < self.threshold:
                    pid, name = self._stranger(img, row, emb, ts), None
                x, y, bw, bh = (float(v) for v in row[:4])
                box = Box(label=name or "stranger", x1=max(0.0, x / w), y1=max(0.0, y / h),
                          x2=min(1.0, (x + bw) / w), y2=min(1.0, (y + bh) / h), kind="person",
                          score=round(float(row[-1]), 3))
                out.append((FaceSeen(name=name, score=round(score, 3), box=box, ts=ts), pid))
        return out

    def detect(self, jpeg: bytes) -> list[FaceSeen]:
        return [f for f, _ in self.scan(jpeg)]

    def _stranger(self, img, row, emb: np.ndarray, ts: float) -> int | None:
        """An unknown face. It becomes a remembered stranger only after it has been clearly seen
        a few times in a row, so one bad detection does not create a person."""
        self._pending = [p for p in self._pending if ts - p["last"] <= STRANGER_WINDOW_S]
        if float(row[-1]) < STRANGER_SCORE or float(row[3]) < STRANGER_MIN_PX:
            return None
        for p in self._pending:
            if float(p["emb"] @ emb) >= self.threshold:
                p["hits"] += 1
                p["last"] = ts
                if p["hits"] >= STRANGER_HITS:
                    self._pending.remove(p)
                    return self.memory.add_stranger(emb.tolist(), _crop_jpeg(img, row), ts)
                return None
        self._pending.append({"emb": emb, "hits": 1, "last": ts})
        return None

    # ── Teaching it people ──────────────────────────────────────────────────────────────

    def introduce(self, name: str, jpeg: bytes | None) -> dict:
        """Store the face in view as another reference angle for `name` (up to 5).
        {ok, person, captured, wanted, why}"""
        name = " ".join(str(name or "").split())[:40]
        res = {"ok": False, "person": None, "captured": 0, "wanted": WANTED_REFS, "why": ""}
        if not name:
            return {**res, "why": "I need a name."}
        if not self.ready:
            return {**res, "why": self.why}
        img = _decode(jpeg) if jpeg else None
        if img is None:
            return {**res, "why": "I have no picture right now."}
        with self._lock:
            found = self._find(img)
            if not found:
                return {**res, "why": "I can't see a face. Face the camera, a little closer."}
            row, emb = found[0]
            pid, other, score = self._best(emb)
        target = self.memory.person_id(name)
        if score >= self.threshold + LOOKS_LIKE_MARGIN and other and other.lower() != name.lower():
            return {**res, "why": f"That looks like {other} to me."}
        named = False
        if target is None and pid and other is None and score >= self.threshold:
            self.memory.name_person(pid, name)        # a stranger I've met: keep their history
            target, named = pid, True
        if target is None:
            target = self.memory.ensure_person(name)
        have = [r for r in self.memory.face_refs() if r[0] == target]
        captured = len(have)
        if captured >= WANTED_REFS:
            return {**res, "person": self.memory.person(target), "captured": captured, "ok": True,
                    "why": f"I already have {WANTED_REFS} pictures of {name}."}
        if any(float(_unit(r[2]) @ emb) >= SAME_ANGLE for r in have):
            return {**res, "ok": named, "person": self.memory.person(target), "captured": captured,
                    "why": "I have that angle already. Turn your head a little."}
        captured = self.memory.add_face_ref(target, emb.tolist(), _crop_jpeg(img, row), "introduced")
        return {"ok": True, "person": self.memory.person(target), "captured": captured,
                "wanted": WANTED_REFS, "why": ""}

    def enrol_folder(self, folder: str | Path = FACES_DIR) -> list[str]:
        """Enrol every faces/<Name>.jpg (or .png) once. Names forgotten on the People screen
        are skipped. Returns the names enrolled now."""
        done: list[str] = []
        root = Path(folder)
        if not self.ready or not root.is_dir():
            return done
        for path in sorted([*root.glob("*.jpg"), *root.glob("*.jpeg"), *root.glob("*.png")]):
            name, source = path.stem, f"faces/{path.name}"
            if self.memory.is_forgotten(name):
                continue
            pid = self.memory.person_id(name)
            if pid and source in self.memory.ref_sources(pid):
                continue
            img = _decode(path.read_bytes())
            with self._lock:
                found = self._find(img) if img is not None else []
            if not found:
                print(f"[faces] no face found in {path.name}", flush=True)
                continue
            row, emb = found[0]
            pid = pid or self.memory.ensure_person(name)
            self.memory.add_face_ref(pid, emb.tolist(), _crop_jpeg(img, row), source)
            done.append(name)
        return done


class SimFaces:
    """The simulator's faces: who is in view comes from `sim.visible_people()`, a list of
    (name, Box). A name of None or "" is a stranger. Same methods as `Faces`."""

    ready = True
    why = ""

    def __init__(self, sim: Any, memory: Any, threshold: float = SFACE_THRESHOLD) -> None:
        self.sim = sim
        self.memory = memory
        self.threshold = threshold
        self._strangers: dict[str, int] = {}

    def _visible(self, jpeg: bytes | None = None) -> list[tuple[str | None, Box]]:
        """Use drawn-frame metadata for a supplied photo. A frame-free query uses current pose."""
        try:
            if jpeg is not None:
                return list(self.sim.people_in(jpeg) or [])
            return list(self.sim.visible_people() or [])
        except Exception:  # noqa: BLE001
            return []

    def scan(self, jpeg: bytes | None = None, ts: float | None = None) -> list[tuple[FaceSeen, int | None]]:
        ts = time.time() if ts is None else ts
        out = []
        for i, (name, box) in enumerate(self._visible(jpeg)):
            key = name or f"#{i}"
            if name and not name.lower().startswith("stranger"):
                pid = self.memory.person_id(name) or self.memory.ensure_person(name, ts)
                shown = name
            else:
                pid = self._strangers.get(key)
                if pid is None or self.memory.person(pid) is None:
                    pid = self.memory.add_stranger(None, None, ts)
                    self._strangers[key] = pid
                shown = self.memory.person(pid)["name"]
            b = Box(label=shown or "stranger", x1=box.x1, y1=box.y1, x2=box.x2, y2=box.y2, kind="person",
                    score=box.score)
            out.append((FaceSeen(name=shown, score=1.0, box=b, ts=ts), pid))
        return out

    def detect(self, jpeg: bytes | None = None) -> list[FaceSeen]:
        return [f for f, _ in self.scan(jpeg)]

    def introduce(self, name: str, jpeg: bytes | None = None) -> dict:
        name = " ".join(str(name or "").split())[:40]
        res = {"ok": False, "person": None, "captured": 0, "wanted": WANTED_REFS, "why": ""}
        if not name:
            return {**res, "why": "I need a name."}
        seen = self.scan(jpeg)
        if not seen:
            return {**res, "why": "I can't see a face. Face the camera, a little closer."}
        face, pid = seen[0]
        if face.name is None and pid is not None and self.memory.person_id(name) is None:
            self.memory.name_person(pid, name)
            target = pid
        else:
            target = self.memory.person_id(name) or self.memory.ensure_person(name)
        captured = len(self.memory.ref_sources(target))
        if captured < WANTED_REFS:
            captured = self.memory.add_face_ref(target, None, None, "introduced")
        return {"ok": True, "person": self.memory.person(target), "captured": captured,
                "wanted": WANTED_REFS, "why": ""}

    def enrol_folder(self, folder: Any = None) -> list[str]:
        return []

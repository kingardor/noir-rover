"""What Noir remembers: sightings, things, people, the trail, his days and his diary.

One SQLite file (standard library) plus the frames he kept, as JPEG files beside it in
`frames/`. It replaces the old Kuzu graph and the Redis snapshot; the knowledge graph is still
a feature, kept as plain tables (things, relations).

Rules carried over from the build that drove the robot:
- labels are lower case, lose a leading "a/an/the", and anything longer than four words is not
  a label (the model sometimes puts a sentence in an object slot);
- one saved frame per new sighting, never one per look, so disk use stays flat when nothing
  changes;
- labels merge by meaning (text embeddings), not by spelling: difflib merged "red mug" with
  "red rug";
- the simulator gets its own file, so test runs never mix with the real robot's memory.

Every method is safe to call from any thread. Model calls (embeddings) happen outside the
lock; nothing here raises for an ordinary failure.
"""

from __future__ import annotations

import io
import json
import math
import re
import sqlite3
import threading
import time
from collections import OrderedDict
from contextlib import contextmanager
from datetime import date as Date
from datetime import datetime, timedelta
from pathlib import Path
from typing import Any, Iterable

import numpy as np

from src.contracts import Model, Scene, Sensors, Sighting

DEFAULT_PATH = "data/memory.db"
SIM_PATH = "data/sim/memory.db"            # the simulator's memory, never mixed with the robot's

MAX_LABEL_WORDS = 4
MAX_LABELS_PER_LOOK = 12                   # bounds the "seen with" pairs a look can touch
SIGHTING_GAP_S = 300.0                     # seen again within this, same spot: same sighting
SAME_SPOT_M = 1.5                          # ...and he has not moved further than this
SEEN_WITH_MIN = 3                          # looks together before "seen with" is shown
MAX_FACE_REFS = 5
HELD_FRAMES = 32                           # recent unsaved frames kept in RAM for citations
TRAIL_STEP_M = 0.20                        # thinned trail: a point per this much travel...
TRAIL_TURN_DEG = 15.0                      # ...or this much turn
ODOM_JITTER_M = 0.05                       # smaller pose changes are not counted as driving
AWAKE_GAP_S = 10.0                         # a longer silence between poses is not time awake
DAY_FLUSH_S = 15.0                         # day totals are written at most this often

# Merging labels by meaning. Measured on 26 Nov 2026 with embeddinggemma-2:440m through
# Ollama, labels wrapped as "a photo of a <label>": pairs that should merge (mug/coffee mug
# 0.98, sofa/couch 0.99, shoes/pair of shoes 0.99, book/books 0.97) scored 0.93 and up;
# pairs that must stay apart (red mug/red rug 0.79, blue mug/red mug 0.85, cat/dog 0.91,
# pen/pencil 0.92) scored below. Borderline either way: charging cable/cable 0.91.
LABEL_TEMPLATE = "a photo of a {}"
MERGE_SIM = 0.93

# Search floors, measured the same day on two drawn scenes (proposals/kit/*.svg) and four
# sample captions; a hit below its floor is not returned. Text-to-image: right picture
# 0.63-0.69, unrelated words ("elephant", "car") 0.55-0.59. Text-to-caption with the query as
# "task: search result | query: <q>": right caption 0.59-0.71, wrong ones up to 0.56.
IMAGE_FLOOR = 0.62
CAPTION_FLOOR = 0.60
QUERY_TEMPLATE = "task: search result | query: {}"

_ARTICLE = re.compile(r"^(a|an|the)\s+")
_QUERY_STOP = {"a", "an", "the", "my", "where", "is", "are", "was", "were", "did", "you", "see",
               "seen", "last", "i", "me", "have", "has", "any", "of", "what", "about", "your",
               "find", "leave", "look", "for", "remember", "do", "does"}


# ── Small helpers ─────────────────────────────────────────────────────────────────────────

# The room itself is not a thing he found: nobody asks "where did you last see the floor".
_NOT_THINGS = frozenset("""
floor floors wall walls ceiling corner corners room ground background foreground shadow shadows
lighting space area scene view surface interior baseboard skirting
person people man woman child human figure head face body
""".split())                                   # people are kept as people, by the face model
# A caption painted on something ("blinds label", "exit text") is not a second thing.
_NOT_THING_ENDINGS = (" label", " labels", " text", " caption", " writing", " lettering")
# Where one thing is relative to another. "is", "has", "labeled as" say nothing a search can use.
_WHERE_WORDS = frozenset("""
on in under below beneath above over beside near next behind front inside outside against
between by at top left right around across along through holding wearing carrying leaning
hanging sitting standing lying resting attached
""".split())


def normalise_label(raw: Any) -> str:
    """"The Coffee Mug" → "coffee mug"; a sentence, part of the room or a caption → ""."""
    s = " ".join(str(raw or "").lower().split()).strip(" .,;:!?\"'")
    s = _ARTICLE.sub("", s)
    if not s or len(s.split()) > MAX_LABEL_WORDS or len(s) > 40:
        return ""
    words = s.split()
    if words[-1] in _NOT_THINGS or s.endswith(_NOT_THING_ENDINGS):
        return ""                                      # "floor", "dark floor", "beige wall"
    if len(set(words)) < len(words) or any(len(w) == 1 for w in words):
        return ""                                      # "desk c desk": captions read into each other
    return s


def normalise_predicate(raw: Any) -> str:
    """"on_top_of" → "on top of"; a link that says nothing about where ("is", "has") → ""."""
    s = " ".join(str(raw or "").lower().replace("_", " ").split()).strip(" .,;:!?\"'")
    words = s.split()
    while words and words[0] in ("is", "are", "was", "were", "be", "being"):
        words = words[1:]                              # "are on" → "on"
    s = " ".join(words)
    if not s or len(words) > MAX_LABEL_WORDS or len(s) > 30:
        return ""
    return s if _WHERE_WORDS & set(words) else ""


def a_label(label: str) -> str:
    """"mug" → "a mug", "armchair" → "an armchair", "blinds" → "blinds", "the dock" → "the dock"."""
    label = (label or "").strip()
    first = label.split(" ", 1)[0].lower() if label else ""
    if not label or first in ("a", "an", "the", "some", "my", "your") or label[:1].isupper():
        return label
    last = label.rsplit(" ", 1)[-1].lower()
    if last.endswith("s") and not last.endswith(("ss", "us", "is")):
        return label                                   # plural: "blinds", "shoes", "keys"
    return ("an " if label[0].lower() in "aeiou" else "a ") + label


def query_words(query: str) -> list[str]:
    words = re.findall(r"[a-z0-9']+", (query or "").lower())
    return [w for w in words if w not in _QUERY_STOP]


def _noun_forms(word: str) -> set[str]:
    forms = {word}
    if word.endswith("ies") and len(word) > 4:
        forms.add(word[:-3] + "y")
    elif word.endswith(("ches", "shes", "xes", "zes")):
        forms.add(word[:-2])
    elif word.endswith("s") and not word.endswith(("ss", "us", "is", "ses")):
        forms.add(word[:-1])
    return forms


def _label_score(words: list[str], label: str, kind: str) -> float:
    parts = query_words(label)
    if not words or not parts:
        return 0.0
    if parts == words:
        return 1.0
    # "table" can identify a coffee table; "phone" cannot identify a phone charger.
    if kind != "thing" or len(parts) < len(words):
        return 0.0
    tail = parts[-len(words):]
    if words[:-1] == tail[:-1] and _noun_forms(words[-1]) & _noun_forms(tail[-1]):
        return 0.9
    return 0.0


def range_since(name: str | None, now: float | None = None) -> float:
    """The start of a named range. tonight: since 18:00 yesterday before 06:00, otherwise since
    local midnight. week: the last 7 days. all (or anything else): everything."""
    now_dt = datetime.fromtimestamp(time.time() if now is None else now)
    if name == "tonight":
        midnight = now_dt.replace(hour=0, minute=0, second=0, microsecond=0)
        start = midnight - timedelta(hours=6) if now_dt.hour < 6 else midnight
        return start.timestamp()
    if name == "week":
        return (now_dt - timedelta(days=7)).timestamp()
    return 0.0


def local_date(ts: float) -> str:
    return datetime.fromtimestamp(ts).strftime("%Y-%m-%d")


def day_bounds(date: str) -> tuple[float, float]:
    d = Date.fromisoformat(date)
    start = datetime(d.year, d.month, d.day)
    return start.timestamp(), (start + timedelta(days=1)).timestamp()


def say_when(ts: float, now: float | None = None) -> str:
    now = time.time() if now is None else now
    t = datetime.fromtimestamp(ts)
    if local_date(ts) == local_date(now):
        return f"today at {t:%H:%M}"
    if local_date(ts) == local_date(now - 86400):
        return f"yesterday at {t:%H:%M}"
    return f"on {t.day} {t:%b} at {t:%H:%M}"


def _vec(blob: bytes | None) -> np.ndarray | None:
    if not blob:
        return None
    return np.frombuffer(blob, dtype=np.float32)


def _blob(v: Iterable[float] | None) -> bytes | None:
    if v is None:
        return None
    a = np.asarray(list(v), dtype=np.float32)
    n = float(np.linalg.norm(a))
    if not a.size or n == 0 or not math.isfinite(n):
        return None
    return (a / n).astype(np.float32).tobytes()


class _Matrix:
    """Unit vectors with their ids, for one cosine search."""

    def __init__(self, rows: list[tuple[int, bytes]]) -> None:
        vecs = [(i, _vec(b)) for i, b in rows if b]
        dim = max((len(v) for _, v in vecs), default=0)
        vecs = [(i, v) for i, v in vecs if len(v) == dim]
        self.ids = [i for i, _ in vecs]
        self.m = np.stack([v for _, v in vecs]) if vecs else np.zeros((0, 0), np.float32)

    def scores(self, q: bytes | None) -> list[tuple[int, float]]:
        v = _vec(q)
        if v is None or not self.ids or v.shape[0] != self.m.shape[1]:
            return []
        return list(zip(self.ids, (self.m @ v).tolist()))


_SCHEMA = """
CREATE TABLE IF NOT EXISTS meta(key TEXT PRIMARY KEY, value TEXT);
CREATE TABLE IF NOT EXISTS frames(id INTEGER PRIMARY KEY, ts REAL, kind TEXT, caption TEXT,
    emb BLOB, cap_emb BLOB);
CREATE TABLE IF NOT EXISTS things(id INTEGER PRIMARY KEY AUTOINCREMENT, kind TEXT, label TEXT,
    first_seen REAL, last_seen REAL, count INTEGER DEFAULT 0, place TEXT DEFAULT '',
    frame_id INTEGER, emb BLOB, person_id INTEGER);
CREATE UNIQUE INDEX IF NOT EXISTS things_kind_label ON things(kind, label);
CREATE TABLE IF NOT EXISTS aliases(kind TEXT, label TEXT, thing_id INTEGER,
    PRIMARY KEY(kind, label));
CREATE TABLE IF NOT EXISTS sightings(id INTEGER PRIMARY KEY AUTOINCREMENT, ts REAL, last_ts REAL,
    kind TEXT, label TEXT, thing_id INTEGER, person_id INTEGER, caption TEXT DEFAULT '',
    frame_id INTEGER, x REAL, y REAL, heading REAL, place TEXT DEFAULT '', score REAL);
CREATE INDEX IF NOT EXISTS sightings_thing ON sightings(thing_id, ts);
CREATE INDEX IF NOT EXISTS sightings_person ON sightings(person_id, ts);
CREATE INDEX IF NOT EXISTS sightings_ts ON sightings(ts);
CREATE INDEX IF NOT EXISTS sightings_frame ON sightings(frame_id);
CREATE TABLE IF NOT EXISTS relations(a INTEGER, b INTEGER, predicate TEXT, count INTEGER,
    first_ts REAL, last_ts REAL, PRIMARY KEY(a, b, predicate));
CREATE TABLE IF NOT EXISTS people(id INTEGER PRIMARY KEY AUTOINCREMENT, name TEXT,
    first_seen REAL, last_seen REAL, count INTEGER DEFAULT 0, best_match REAL, frame_id INTEGER,
    thing_id INTEGER, created REAL);
CREATE TABLE IF NOT EXISTS face_refs(id INTEGER PRIMARY KEY AUTOINCREMENT, person_id INTEGER,
    emb BLOB, frame_id INTEGER, source TEXT DEFAULT '', ts REAL);
CREATE TABLE IF NOT EXISTS forgotten(name TEXT PRIMARY KEY);
CREATE TABLE IF NOT EXISTS trail(ts REAL PRIMARY KEY, x REAL, y REAL, heading REAL);
CREATE TABLE IF NOT EXISTS days(date TEXT PRIMARY KEY, distance_m REAL DEFAULT 0,
    awake_s REAL DEFAULT 0, turns INTEGER DEFAULT 0, battery_used REAL DEFAULT 0);
CREATE TABLE IF NOT EXISTS diary(date TEXT PRIMARY KEY, entry TEXT, written_at REAL);
"""


class Store:
    """Implements `contracts.Memory`, plus everything the Case file, Casebook, People and
    Missions screens ask for. `model` supplies embeddings; without one, labels merge only when
    they are spelled the same and search uses only exact and prefix matches."""

    def __init__(self, path: str | Path = DEFAULT_PATH, model: Model | None = None, bus: Any = None) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.frames_dir = self.path.parent / "frames"
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.model = model
        self.bus = bus
        self._lock = threading.RLock()
        self._db = sqlite3.connect(str(self.path), check_same_thread=False, isolation_level=None)
        self._db.row_factory = sqlite3.Row
        self._db.execute("PRAGMA synchronous=NORMAL")
        self._db.executescript(_SCHEMA)
        self._places: list[dict] = []
        self._held: OrderedDict[int, tuple[bytes, float, str]] = OrderedDict()
        self._thing_vecs: _Matrix | None = None
        self._frame_vecs: tuple[_Matrix, _Matrix] | None = None
        self._pose: dict | None = None        # last log_pose sample and running day totals
        self._day: dict | None = None
        self.people_version = 0               # bumped whenever reference faces change
        self.last_search_ms: float | None = None

    @contextmanager
    def _tx(self):
        """One transaction under the lock; rolled back if anything inside fails."""
        with self._lock:
            self._db.execute("BEGIN")
            try:
                yield
            except BaseException:
                self._db.execute("ROLLBACK")
                raise
            self._db.execute("COMMIT")

    def set_model(self, model: Model | None) -> None:
        self.model = model

    def close(self) -> None:
        with self._lock:
            self._flush_day(force=True)
            self._db.close()

    # ── Places ───────────────────────────────────────────────────────────────────────────

    def set_places(self, zones: list[dict]) -> None:
        """Named zones `[{name, x1, y1, x2, y2}]` in odometry metres. Without any, the place
        of a sighting is empty."""
        clean = []
        for z in zones or []:
            try:
                x1, x2 = sorted((float(z["x1"]), float(z["x2"])))
                y1, y2 = sorted((float(z["y1"]), float(z["y2"])))
                name = " ".join(str(z["name"]).split())
            except (KeyError, TypeError, ValueError):
                continue
            if name:
                clean.append({"name": name, "x1": x1, "y1": y1, "x2": x2, "y2": y2})
        with self._lock:
            self._places = clean

    def place_at(self, x: float | None, y: float | None) -> str:
        if x is None or y is None:
            return ""
        for z in self._places:
            if z["x1"] <= x <= z["x2"] and z["y1"] <= y <= z["y2"]:
                return z["name"]
        return ""

    @staticmethod
    def _pose_of(sensors: Sensors | None) -> tuple[float | None, float | None, float | None]:
        if sensors is None or not getattr(sensors, "odom_ok", False):
            return None, None, None
        return float(sensors.x), float(sensors.y), float(sensors.heading_deg)

    # ── Embeddings (outside the lock) ────────────────────────────────────────────────────

    def _embed_texts(self, texts: list[str]) -> list[bytes | None]:
        if not texts or self.model is None:
            return [None] * len(texts)
        try:
            out = self.model.embed_texts(texts)
        except Exception:  # noqa: BLE001 — a failed embedding means "no meaning", not a crash
            out = []
        if not out or len(out) != len(texts):
            return [None] * len(texts)
        return [_blob(v) for v in out]

    def _embed_image(self, jpeg: bytes) -> bytes | None:
        if self.model is None or not jpeg:
            return None
        try:
            out = self.model.embed_images([jpeg])
        except Exception:  # noqa: BLE001
            out = []
        return _blob(out[0]) if out else None

    # ── Frames ───────────────────────────────────────────────────────────────────────────

    def _alloc_frame_id(self) -> int:
        row = self._db.execute("SELECT value FROM meta WHERE key='next_frame'").fetchone()
        fid = int(row["value"]) if row else 1
        self._db.execute("INSERT OR REPLACE INTO meta(key, value) VALUES('next_frame', ?)", (str(fid + 1),))
        return fid

    def hold_frame(self, jpeg: bytes, ts: float | None = None, caption: str = "") -> int:
        """Give a frame an id without saving it. It stays in RAM for a while, so an event that
        cites it can still keep it (record_event saves it then)."""
        with self._lock:
            fid = self._alloc_frame_id()
            self._hold(fid, jpeg, time.time() if ts is None else ts, caption)
            return fid

    def _hold(self, fid: int, jpeg: bytes, ts: float, caption: str) -> None:
        self._held[fid] = (jpeg, ts, caption)
        while len(self._held) > HELD_FRAMES:
            self._held.popitem(last=False)

    def _frame_file(self, fid: int) -> Path:
        return self.frames_dir / f"{fid}.jpg"

    def _write_frame(self, fid: int, jpeg: bytes, ts: float, caption: str, kind: str = "look",
                     emb: bytes | None = None, cap_emb: bytes | None = None) -> None:
        if self._db.execute("SELECT 1 FROM frames WHERE id=?", (fid,)).fetchone():
            return
        self._frame_file(fid).write_bytes(jpeg)
        self._db.execute("INSERT INTO frames(id, ts, kind, caption, emb, cap_emb) VALUES(?,?,?,?,?,?)",
                         (fid, ts, kind, caption, emb, cap_emb))
        self._held.pop(fid, None)
        self._frame_vecs = None

    def _delete_frames(self, fids: Iterable[int]) -> None:
        for fid in {f for f in fids if f}:
            self._db.execute("DELETE FROM frames WHERE id=?", (fid,))
            self._db.execute("UPDATE sightings SET frame_id=NULL WHERE frame_id=?", (fid,))
            self._db.execute("UPDATE things SET frame_id=NULL WHERE frame_id=?", (fid,))
            self._db.execute("UPDATE people SET frame_id=NULL WHERE frame_id=?", (fid,))
            self._held.pop(fid, None)
            try:
                self._frame_file(fid).unlink()
            except OSError:
                pass
        self._frame_vecs = None

    def frame_jpeg(self, frame_id: int, crop: tuple[float, float, float, float] | None = None) -> bytes | None:
        """A saved (or recently held) frame, optionally cropped to fractions x1, y1, x2, y2."""
        with self._lock:
            held = self._held.get(int(frame_id))
        data = held[0] if held else None
        if data is None:
            try:
                data = self._frame_file(int(frame_id)).read_bytes()
            except (OSError, ValueError):
                return None
        if not crop:
            return data
        try:
            from PIL import Image

            img = Image.open(io.BytesIO(data)).convert("RGB")
            w, h = img.size
            x1, y1, x2, y2 = (min(1.0, max(0.0, float(c))) for c in crop)
            if x2 <= x1 or y2 <= y1:
                return data
            box = (int(x1 * w), int(y1 * h), max(int(x1 * w) + 1, int(x2 * w)), max(int(y1 * h) + 1, int(y2 * h)))
            out = io.BytesIO()
            img.crop(box).save(out, "JPEG", quality=88)
            return out.getvalue()
        except Exception:  # noqa: BLE001 — a bad crop falls back to the whole frame
            return data

    def frame_embedding(self, frame_id: int) -> list[float] | None:
        with self._lock:
            row = self._db.execute("SELECT emb FROM frames WHERE id=?", (frame_id,)).fetchone()
        v = _vec(row["emb"]) if row else None
        return v.tolist() if v is not None else None

    def disk_bytes(self) -> int:
        """The database plus every saved frame and photo, in bytes."""
        total = 0
        for p in [self.path, Path(str(self.path) + "-journal"), Path(str(self.path) + "-wal")]:
            if p.exists():
                total += p.stat().st_size
        total += sum(p.stat().st_size for p in self.frames_dir.glob("*.jpg"))
        return total

    # ── Things ───────────────────────────────────────────────────────────────────────────

    def _alias(self, kind: str, label: str) -> int | None:
        row = self._db.execute("SELECT thing_id FROM aliases WHERE kind=? AND label=?", (kind, label)).fetchone()
        return int(row["thing_id"]) if row else None

    def _nearest_thing(self, emb: bytes | None) -> tuple[int | None, float]:
        if emb is None:
            return None, 0.0
        if self._thing_vecs is None:
            rows = self._db.execute("SELECT id, emb FROM things WHERE kind='thing' AND emb IS NOT NULL").fetchall()
            self._thing_vecs = _Matrix([(r["id"], r["emb"]) for r in rows])
        scores = self._thing_vecs.scores(emb)
        if not scores:
            return None, 0.0
        return max(scores, key=lambda s: s[1])

    def _create_thing(self, kind: str, label: str, ts: float, emb: bytes | None = None,
                      person_id: int | None = None) -> int:
        row = self._db.execute("SELECT id FROM things WHERE kind=? AND label=?", (kind, label)).fetchone()
        if row:
            return int(row["id"])
        cur = self._db.execute(
            "INSERT INTO things(kind, label, first_seen, last_seen, count, emb, person_id) VALUES(?,?,?,?,0,?,?)",
            (kind, label, ts, ts, emb, person_id))
        if kind == "thing":
            self._thing_vecs = None
        return int(cur.lastrowid)

    def _resolve_things(self, labels: list[str], ts: float) -> dict[str, int]:
        """Label → thing id, merging a new label into an existing thing when they mean the same
        (text embeddings at least MERGE_SIM apart). The first label seen names the thing."""
        out: dict[str, int] = {}
        with self._lock:
            for label in labels:
                tid = self._alias("thing", label)
                if tid:
                    out[label] = tid
        unknown = [lab for lab in labels if lab not in out]
        embs = self._embed_texts([LABEL_TEMPLATE.format(lab) for lab in unknown])
        with self._lock:
            for label, emb in zip(unknown, embs):
                tid = self._alias("thing", label)
                if not tid:
                    near, sim = self._nearest_thing(emb)
                    tid = near if near and sim >= MERGE_SIM else self._create_thing("thing", label, ts, emb)
                    self._db.execute("INSERT OR REPLACE INTO aliases(kind, label, thing_id) VALUES('thing',?,?)",
                                     (label, tid))
                out[label] = tid
        return out

    def _open_sighting(self, thing_id: int, ts: float, place: str, x: float | None, y: float | None):
        """The sighting this one continues, if he saw it recently from about the same spot."""
        row = self._db.execute("SELECT * FROM sightings WHERE thing_id=? ORDER BY ts DESC LIMIT 1",
                               (thing_id,)).fetchone()
        if not row or ts - (row["last_ts"] or row["ts"]) > SIGHTING_GAP_S or (row["place"] or "") != place:
            return None
        if x is not None and row["x"] is not None and math.hypot(x - row["x"], y - row["y"]) > SAME_SPOT_M:
            return None
        return row

    def _usual_place(self, thing_id: int) -> str:
        row = self._db.execute(
            "SELECT place, COUNT(*) c FROM sightings WHERE thing_id=? AND place!='' GROUP BY place "
            "ORDER BY c DESC, MAX(ts) DESC LIMIT 1", (thing_id,)).fetchone()
        return row["place"] if row else ""

    def _add_sighting(self, *, ts: float, kind: str, label: str, thing_id: int | None, caption: str,
                      frame_id: int | None, x, y, heading, place: str, person_id: int | None = None,
                      score: float | None = None) -> Sighting:
        cur = self._db.execute(
            "INSERT INTO sightings(ts, last_ts, kind, label, thing_id, person_id, caption, frame_id, x, y, "
            "heading, place, score) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (ts, ts, kind, label, thing_id, person_id, caption, frame_id, x, y, heading, place, score))
        if thing_id:
            self._db.execute("UPDATE things SET count=count+1, last_seen=MAX(last_seen, ?), "
                             "frame_id=COALESCE(?, frame_id) WHERE id=?", (ts, frame_id, thing_id))
            self._db.execute("UPDATE things SET place=? WHERE id=?", (self._usual_place(thing_id), thing_id))
        return Sighting(id=int(cur.lastrowid), ts=ts, kind=kind, label=label, caption=caption,
                        frame_id=frame_id, place=place, x=x, y=y, score=score)

    def _relate(self, a: int, b: int, predicate: str, ts: float) -> None:
        self._db.execute(
            "INSERT INTO relations(a, b, predicate, count, first_ts, last_ts) VALUES(?,?,?,1,?,?) "
            "ON CONFLICT(a, b, predicate) DO UPDATE SET count=count+1, last_ts=excluded.last_ts",
            (a, b, predicate, ts, ts))

    def remember_look(self, jpeg: bytes, scene: Scene, sensors: Sensors | None = None,
                      ts: float | None = None, image_emb: list[float] | None = None,
                      people: Iterable[str] = ()) -> tuple[int, list[Sighting]]:
        """Store one look. Returns (frame id, the sightings that are new). The frame is saved to
        disk only when at least one sighting is new; otherwise it is only held in RAM."""
        ts = time.time() if ts is None else ts
        x, y, heading = self._pose_of(sensors)
        place = self.place_at(x, y)
        caption = " ".join((scene.caption or "").split())[:300]

        labels: list[str] = []
        for obj in scene.objects or []:
            lab = normalise_label(obj)
            if lab and lab not in labels and len(labels) < MAX_LABELS_PER_LOOK:
                labels.append(lab)
        rels: list[tuple[str, str, str]] = []
        for r in scene.relations or []:
            if not isinstance(r, (list, tuple)) or len(r) != 3:
                continue
            a, p, b = normalise_label(r[0]), normalise_predicate(r[1]), normalise_label(r[2])
            if not (a and p and b) or a == b:
                continue
            for lab in (a, b):
                if lab not in labels and len(labels) < MAX_LABELS_PER_LOOK:
                    labels.append(lab)
            if a in labels and b in labels:
                rels.append((a, p, b))

        ids = self._resolve_things(labels, ts)
        with self._lock:
            person_things = [self._person_thing_by_name(n) for n in people]
            person_things = [t for t in person_things if t]
            any_new = any(self._open_sighting(tid, ts, place, x, y) is None for tid in set(ids.values()))

        img_emb = cap_emb = None
        if any_new:
            img_emb = _blob(image_emb) if image_emb is not None else self._embed_image(jpeg)
            cap_emb = self._embed_texts([caption])[0] if caption else None

        new: list[Sighting] = []
        with self._tx():
            fid = self._alloc_frame_id()
            done: set[int] = set()
            for label in labels:
                tid = ids[label]
                if tid in done:
                    continue
                done.add(tid)
                row = self._open_sighting(tid, ts, place, x, y)
                if row is not None:
                    self._db.execute("UPDATE sightings SET last_ts=? WHERE id=?", (ts, row["id"]))
                    self._db.execute("UPDATE things SET last_seen=MAX(last_seen, ?) WHERE id=?", (ts, tid))
                    continue
                if not self._db.execute("SELECT 1 FROM frames WHERE id=?", (fid,)).fetchone():
                    self._write_frame(fid, jpeg, ts, caption, "look", img_emb, cap_emb)
                name = self._db.execute("SELECT label FROM things WHERE id=?", (tid,)).fetchone()["label"]
                new.append(self._add_sighting(ts=ts, kind="thing", label=name, thing_id=tid, caption=caption,
                                              frame_id=fid, x=x, y=y, heading=heading, place=place))
            if not new:
                self._hold(fid, jpeg, ts, caption)
            for a, p, b in rels:
                self._relate(ids[a], ids[b], p, ts)
            together = sorted(set(ids.values()) | set(person_things))
            for i, a in enumerate(together):
                for b in together[i + 1:]:
                    self._relate(a, b, "seen with", ts)
        self._publish(new)
        return fid, new

    def record_event(self, text: str, frame_id: int | None = None, ts: float | None = None,
                     sensors: Sensors | None = None) -> Sighting:
        """Something that happened ("Alice opened the door"). If `frame_id` is a held frame,
        it is saved now, because the event cites it."""
        ts = time.time() if ts is None else ts
        label = " ".join(str(text or "").split())[:160] or "something happened"
        x, y, heading = self._pose_of(sensors)
        place = self.place_at(x, y)
        with self._lock:
            held = self._held.get(int(frame_id)) if frame_id else None
        emb = self._embed_image(held[0]) if held else None
        with self._lock:
            fid = None
            if frame_id:
                held = self._held.get(int(frame_id))
                if held:
                    self._write_frame(int(frame_id), held[0], held[1], held[2], "look", emb)
                if self._db.execute("SELECT 1 FROM frames WHERE id=?", (int(frame_id),)).fetchone():
                    fid = int(frame_id)
            tid = self._create_thing("event", label.lower(), ts)
            s = self._add_sighting(ts=ts, kind="event", label=label, thing_id=tid, caption="", frame_id=fid,
                                   x=x, y=y, heading=heading, place=place)
        self._publish([s])
        return s

    def _publish(self, new: list[Sighting]) -> None:
        if new and self.bus is not None:
            try:
                self.bus.publish("memory", new=[s.to_dict() for s in new])
            except Exception:  # noqa: BLE001
                pass

    def _thing_dict(self, row: sqlite3.Row) -> dict:
        label = row["label"]
        if row["kind"] == "event":                     # stored lower-case to merge repeats; shown as a sentence
            label = (label[:1].upper() + label[1:]).rstrip(".")
        return {"id": row["id"], "kind": row["kind"], "label": label, "first_seen": row["first_seen"],
                "last_seen": row["last_seen"], "count": row["count"], "place": row["place"] or "",
                "frame_id": row["frame_id"]}

    @staticmethod
    def _sighting(row: sqlite3.Row, score: float | None = None) -> Sighting:
        return Sighting(id=row["id"], ts=row["ts"], kind=row["kind"], label=row["label"],
                        caption=row["caption"] or "", frame_id=row["frame_id"], place=row["place"] or "",
                        x=row["x"], y=row["y"], score=row["score"] if score is None else round(score, 3))

    def things(self, range: str = "all", kinds: Iterable[str] | None = None, now: float | None = None) -> list[dict]:
        """GET /api/memory/things"""
        since = range_since(range, now)
        kinds = [k for k in (kinds or ["thing", "person", "event"]) if k in ("thing", "person", "event")]
        if not kinds:
            return []
        marks = ",".join("?" * len(kinds))
        with self._lock:
            rows = self._db.execute(
                f"SELECT * FROM things WHERE last_seen>=? AND count>0 AND kind IN ({marks}) ORDER BY last_seen DESC",
                (since, *kinds)).fetchall()
            return [self._thing_dict(r) for r in rows]

    def graph(self, range: str = "all", now: float | None = None) -> dict:
        """GET /api/memory/graph. "seen with" only shows once two things have been in the same
        look SEEN_WITH_MIN times."""
        since = range_since(range, now)
        nodes = self.things(range, now=now)
        ids = {n["id"] for n in nodes}
        with self._lock:
            rows = self._db.execute("SELECT * FROM relations WHERE last_ts>=?", (since,)).fetchall()
            edges = [{"a": r["a"], "b": r["b"], "predicate": r["predicate"], "count": r["count"],
                      "last_ts": r["last_ts"]} for r in rows
                     if r["a"] in ids and r["b"] in ids
                     and (r["predicate"] != "seen with" or r["count"] >= SEEN_WITH_MIN)]
            sightings = self._db.execute("SELECT COUNT(*) c FROM sightings WHERE ts>=?", (since,)).fetchone()["c"]
            first = self._db.execute("SELECT MIN(ts) t FROM sightings WHERE ts>=?", (since,)).fetchone()["t"]
        return {"nodes": nodes, "edges": edges,
                "counts": {"sightings": sightings, "things": sum(1 for n in nodes if n["kind"] == "thing"),
                           "people": sum(1 for n in nodes if n["kind"] == "person"),
                           "since": since if since else first}}

    def thing(self, thing_id: int, limit: int = 50) -> dict | None:
        """GET /api/memory/things/{id}"""
        with self._lock:
            row = self._db.execute("SELECT * FROM things WHERE id=?", (thing_id,)).fetchone()
            if not row:
                return None
            sightings = [self._sighting(r).to_dict() for r in self._db.execute(
                "SELECT * FROM sightings WHERE thing_id=? ORDER BY ts DESC LIMIT ?", (thing_id, limit))]
            connections = []
            for r in self._db.execute("SELECT * FROM relations WHERE a=? OR b=? ORDER BY count DESC, last_ts DESC",
                                      (thing_id, thing_id)).fetchall():
                if r["predicate"] == "seen with" and r["count"] < SEEN_WITH_MIN:
                    continue
                other_id = r["b"] if r["a"] == thing_id else r["a"]
                other = self._db.execute("SELECT * FROM things WHERE id=?", (other_id,)).fetchone()
                if not other:
                    continue
                times = "once" if r["count"] == 1 else f"{r['count']} times"
                connections.append({"predicate": r["predicate"], "other": self._thing_dict(other),
                                    "direction": "out" if r["a"] == thing_id else "in",
                                    "note": f"{times}, last {say_when(r['last_ts'])}"})
        t = self._thing_dict(row)
        times = "once" if t["count"] == 1 else f"{t['count']} times"
        note = f"Seen {times}, last {say_when(t['last_seen'])}" + (f", usually {t['place']}." if t["place"] else ".")
        return {"thing": t, "sightings": sightings, "connections": connections, "note": note}

    def forget_thing(self, thing_id: int) -> bool:
        """Removes the thing, its sightings, its relations and the frames those sightings kept."""
        with self._lock:
            row = self._db.execute("SELECT * FROM things WHERE id=?", (thing_id,)).fetchone()
            if not row:
                return False
            if row["person_id"]:
                return self.forget_person(int(row["person_id"]))
            fids = [r["frame_id"] for r in self._db.execute(
                "SELECT frame_id FROM sightings WHERE thing_id=? AND frame_id IS NOT NULL", (thing_id,))]
            with self._tx():
                self._db.execute("DELETE FROM sightings WHERE thing_id=?", (thing_id,))
                self._db.execute("DELETE FROM relations WHERE a=? OR b=?", (thing_id, thing_id))
                self._db.execute("DELETE FROM aliases WHERE thing_id=?", (thing_id,))
                self._db.execute("DELETE FROM things WHERE id=?", (thing_id,))
                self._delete_frames(fids)
            self._thing_vecs = None
            return True

    # ── Search ───────────────────────────────────────────────────────────────────────────

    def _named_hits(self, words: list[str], since: float) -> list[tuple[float, sqlite3.Row]]:
        """Latest sighting for each matching name or observed alias, exact names first."""
        if not words:
            return []
        with self._lock:
            labels = self._db.execute(
                "SELECT id, kind, label FROM things WHERE count>0 UNION ALL "
                "SELECT a.thing_id, a.kind, a.label FROM aliases a JOIN things t ON t.id=a.thing_id WHERE t.count>0"
            ).fetchall()
            matches = {}
            for item in labels:
                score = _label_score(words, item["label"], item["kind"])
                if score:
                    matches[item["id"]] = max(score, matches.get(item["id"], 0))
            rows = []
            for tid, score in matches.items():
                row = self._db.execute("SELECT * FROM sightings WHERE thing_id=? AND ts>=? ORDER BY ts DESC LIMIT 1",
                                       (tid, since)).fetchone()
                if row:
                    rows.append((score, row))
        return sorted(rows, key=lambda pair: (-pair[0], -pair[1]["ts"]))

    def last_seen(self, query: str, since: float | None = None) -> Sighting | None:
        rows = self._named_hits(query_words(query), since or 0.0)
        return self._sighting(rows[0][1], rows[0][0]) if rows else None

    def recall(self, query: str, since: float | None = None, limit: int = 5) -> list[Sighting]:
        """Search for related captions and pictures as well as named sightings."""
        hits, _ = self._search(query, since or 0.0, limit)
        return hits

    def search(self, q: str, since: float | None = None, limit: int = 12, now: float | None = None) -> dict:
        """The Case file shows related hits; a location answer requires a matching name."""
        hits, best = self._search(q, since or 0.0, limit)
        answer = None
        if best:
            what = best.label
            answer = f"{what[:1].upper()}{what[1:]}: last seen {say_when(best.ts, now)}"
            answer += f", {best.place}." if best.place else "."
        return {"hits": [h.to_dict() for h in hits], "answer": answer}

    def _search(self, query: str, since: float, limit: int) -> tuple[list[Sighting], Sighting | None]:
        t0 = time.perf_counter()
        words = query_words(query)
        if not words:
            self.last_search_ms = 0.0
            return [], None
        q = " ".join(words)
        named = self._named_hits(words, since)
        found = {row["id"]: (score, row) for score, row in named}

        def keep(row: sqlite3.Row, score: float) -> None:
            if row["id"] not in found or found[row["id"]][0] < score:
                found[row["id"]] = (score, row)

        with self._lock:
            # A caption, event or partial label may be worth showing as a related result.
            like = " AND ".join("(label || ' ' || caption) LIKE ?" for _ in words)
            pats = [re.compile(rf"\b{re.escape(w)}") for w in words]
            rows = self._db.execute(
                f"SELECT * FROM sightings WHERE ts>=? AND {like} ORDER BY ts DESC LIMIT 200",
                (since, *[f"%{w}%" for w in words])).fetchall()
            seen_frames: set = set()
            for row in rows:
                key = row["frame_id"] or -row["id"]
                description = f"{row['label']} {row['caption']}".lower()
                if key in seen_frames or not all(p.search(description) for p in pats):
                    continue
                seen_frames.add(key)
                keep(row, 0.8)

        # 3. meaning: the words against saved pictures and their captions
        q_img, q_cap, q_label = self._embed_texts([q, QUERY_TEMPLATE.format(q), LABEL_TEMPLATE.format(q)])
        if q_img is not None or q_cap is not None:
            with self._lock:
                if self._frame_vecs is None:
                    rows = self._db.execute("SELECT id, emb, cap_emb FROM frames WHERE kind='look'").fetchall()
                    self._frame_vecs = (_Matrix([(r["id"], r["emb"]) for r in rows]),
                                        _Matrix([(r["id"], r["cap_emb"]) for r in rows]))
                img_m, cap_m = self._frame_vecs
                frame_score: dict[int, float] = {}
                for fid, s in img_m.scores(q_img):
                    if s >= IMAGE_FLOOR:
                        frame_score[fid] = max(frame_score.get(fid, 0.0), s)
                for fid, s in cap_m.scores(q_cap):
                    if s >= CAPTION_FLOOR:
                        frame_score[fid] = max(frame_score.get(fid, 0.0), s)
                for fid, s in sorted(frame_score.items(), key=lambda kv: -kv[1])[: max(limit * 3, 10)]:
                    rows = self._db.execute(
                        "SELECT s.*, t.emb AS temb FROM sightings s LEFT JOIN things t ON t.id=s.thing_id "
                        "WHERE s.frame_id=? AND s.ts>=?", (fid, since)).fetchall()
                    if not rows:
                        continue
                    # the sighting in that frame whose label is nearest to the words asked
                    lv = _vec(q_label)

                    def near(r: sqlite3.Row) -> float:
                        tv = _vec(r["temb"])
                        return float(tv @ lv) if tv is not None and lv is not None and len(tv) == len(lv) else -1.0

                    keep(max(rows, key=near), s)

        ranked = sorted(found.values(), key=lambda sr: (-sr[0], -sr[1]["ts"]))
        hits = [self._sighting(row, score) for score, row in ranked[: max(1, int(limit))]]
        self.last_search_ms = round((time.perf_counter() - t0) * 1000, 1)
        best = self._sighting(named[0][1], named[0][0]) if named else None
        return hits, best

    # ── People ───────────────────────────────────────────────────────────────────────────

    def _person_label(self, row: sqlite3.Row) -> str:
        return row["name"] or f"stranger {row['id']}"

    def _person_thing_by_name(self, name: str) -> int | None:
        row = self._db.execute("SELECT thing_id FROM people WHERE name=? COLLATE NOCASE", (name,)).fetchone()
        return int(row["thing_id"]) if row and row["thing_id"] else None

    def _new_person(self, name: str | None, ts: float) -> int:
        cur = self._db.execute("INSERT INTO people(name, created, count) VALUES(?, ?, 0)", (name, ts))
        pid = int(cur.lastrowid)
        label = name or f"stranger {pid}"
        tid = self._create_thing("person", label, ts, person_id=pid)
        self._db.execute("UPDATE things SET person_id=? WHERE id=?", (pid, tid))
        self._db.execute("UPDATE people SET thing_id=? WHERE id=?", (tid, pid))
        return pid

    def person_id(self, name: str) -> int | None:
        with self._lock:
            row = self._db.execute("SELECT id FROM people WHERE name=? COLLATE NOCASE", (name.strip(),)).fetchone()
            return int(row["id"]) if row else None

    def ensure_person(self, name: str, ts: float | None = None) -> int:
        """The id of the known person called `name`, created if needed."""
        name = " ".join(str(name).split())[:40]
        with self._lock:
            pid = self.person_id(name)
            if pid:
                return pid
            self._db.execute("DELETE FROM forgotten WHERE name=?", (name.lower(),))
            return self._new_person(name, time.time() if ts is None else ts)

    def person(self, person_id: int) -> dict | None:
        with self._lock:
            row = self._db.execute("SELECT * FROM people WHERE id=?", (person_id,)).fetchone()
            return self._person_dict(row) if row else None

    def _person_dict(self, row: sqlite3.Row) -> dict:
        refs = self._db.execute("SELECT frame_id FROM face_refs WHERE person_id=? ORDER BY ts", (row["id"],)).fetchall()
        photos = [r["frame_id"] for r in refs if r["frame_id"]]
        return {"id": row["id"], "name": row["name"], "known": row["name"] is not None,
                "first_seen": row["first_seen"], "last_seen": row["last_seen"], "count": row["count"] or 0,
                "photos": len(refs), "photo_ids": photos, "best_match": row["best_match"],
                "frame_id": row["frame_id"] or (photos[0] if photos else None)}

    def is_forgotten(self, name: str) -> bool:
        with self._lock:
            return bool(self._db.execute("SELECT 1 FROM forgotten WHERE name=?", (name.strip().lower(),)).fetchone())

    def face_refs(self) -> list[tuple[int, str | None, list[float]]]:
        """Every reference face: (person id, name or None for a stranger, embedding)."""
        with self._lock:
            rows = self._db.execute(
                "SELECT r.person_id, p.name, r.emb FROM face_refs r JOIN people p ON p.id=r.person_id "
                "WHERE r.emb IS NOT NULL").fetchall()
        return [(r["person_id"], r["name"], _vec(r["emb"]).tolist()) for r in rows]

    def ref_sources(self, person_id: int) -> list[str]:
        with self._lock:
            return [r["source"] for r in self._db.execute(
                "SELECT source FROM face_refs WHERE person_id=?", (person_id,))]

    def add_face_ref(self, person_id: int, emb: list[float] | None, photo_jpeg: bytes | None,
                     source: str = "", ts: float | None = None) -> int:
        """Store one more reference angle (up to MAX_FACE_REFS). Returns how many he now has."""
        ts = time.time() if ts is None else ts
        with self._lock:
            n = self._db.execute("SELECT COUNT(*) c FROM face_refs WHERE person_id=?", (person_id,)).fetchone()["c"]
            if n >= MAX_FACE_REFS:
                return n
            fid = None
            if photo_jpeg:
                fid = self._alloc_frame_id()
                self._write_frame(fid, photo_jpeg, ts, "", "face")
            self._db.execute("INSERT INTO face_refs(person_id, emb, frame_id, source, ts) VALUES(?,?,?,?,?)",
                             (person_id, _blob(emb) if emb is not None else None, fid, source, ts))
            self.people_version += 1
            return n + 1

    def add_stranger(self, emb: list[float] | None, photo_jpeg: bytes | None, ts: float | None = None) -> int:
        ts = time.time() if ts is None else ts
        with self._lock:
            pid = self._new_person(None, ts)
            if emb is not None or photo_jpeg:
                self.add_face_ref(pid, emb, photo_jpeg, "seen", ts)
            return pid

    def record_person(self, person_id: int, score: float | None, jpeg: bytes | None,
                      sensors: Sensors | None = None, ts: float | None = None) -> Sighting | None:
        """A person sighting (the caller debounces). A frame is kept only when this starts a new
        visit; a continuing visit points at the frame its first sighting kept."""
        ts = time.time() if ts is None else ts
        x, y, heading = self._pose_of(sensors)
        place = self.place_at(x, y)
        with self._lock:
            p = self._db.execute("SELECT * FROM people WHERE id=?", (person_id,)).fetchone()
            if not p:
                return None
            prev = self._open_sighting(p["thing_id"], ts, place, x, y)
        emb = self._embed_image(jpeg) if jpeg and not (prev and prev["frame_id"]) else None
        with self._tx():
            # Enrolment can change while a new frame is being embedded.
            p = self._db.execute("SELECT * FROM people WHERE id=?", (person_id,)).fetchone()
            if not p:
                return None
            prev = self._open_sighting(p["thing_id"], ts, place, x, y)
            if prev and prev["frame_id"]:
                fid = prev["frame_id"]
            elif jpeg:
                fid = self._alloc_frame_id()
                self._write_frame(fid, jpeg, ts, "", "look", emb)
            else:
                fid = None
            label = self._person_label(p)
            s = self._add_sighting(ts=ts, kind="person", label=label, thing_id=p["thing_id"], caption="",
                                   frame_id=fid, x=x, y=y, heading=heading, place=place, person_id=person_id,
                                   score=None if score is None else round(float(score), 3))
            best = max(p["best_match"] or 0.0, float(score or 0.0)) if score is not None else p["best_match"]
            self._db.execute("UPDATE people SET first_seen=COALESCE(first_seen, ?), last_seen=?, count=count+1, "
                             "best_match=?, frame_id=COALESCE(?, frame_id) WHERE id=?",
                             (ts, ts, best, fid, person_id))
        self._publish([s])
        return s

    def name_person(self, person_id: int, name: str) -> dict | None:
        """Name a stranger or rename someone; their history stays. If someone already has that
        name, the two become one person."""
        name = " ".join(str(name or "").split())[:40]
        if not name:
            return None
        with self._lock:
            p = self._db.execute("SELECT * FROM people WHERE id=?", (person_id,)).fetchone()
            if not p:
                return None
            other = self._db.execute("SELECT * FROM people WHERE name=? COLLATE NOCASE AND id!=?",
                                     (name, person_id)).fetchone()
            with self._tx():
                self._db.execute("DELETE FROM forgotten WHERE name=?", (name.lower(),))
                if other:
                    keep, gone = other, p
                    self._db.execute("UPDATE face_refs SET person_id=? WHERE person_id=?", (keep["id"], gone["id"]))
                    self._db.execute("UPDATE sightings SET person_id=?, thing_id=?, label=? WHERE person_id=?",
                                     (keep["id"], keep["thing_id"], keep["name"], gone["id"]))
                    for r in self._db.execute("SELECT * FROM relations WHERE a=? OR b=?",
                                              (gone["thing_id"], gone["thing_id"])).fetchall():
                        a = keep["thing_id"] if r["a"] == gone["thing_id"] else r["a"]
                        b = keep["thing_id"] if r["b"] == gone["thing_id"] else r["b"]
                        if a != b:
                            self._db.execute(
                                "INSERT INTO relations(a, b, predicate, count, first_ts, last_ts) VALUES(?,?,?,?,?,?) "
                                "ON CONFLICT(a, b, predicate) DO UPDATE SET count=count+excluded.count, "
                                "last_ts=MAX(last_ts, excluded.last_ts)",
                                (a, b, r["predicate"], r["count"], r["first_ts"], r["last_ts"]))
                    self._db.execute("DELETE FROM relations WHERE a=? OR b=?", (gone["thing_id"], gone["thing_id"]))
                    self._db.execute(
                        "UPDATE people SET first_seen=MIN(COALESCE(first_seen, ?), COALESCE(?, first_seen)), "
                        "last_seen=MAX(COALESCE(last_seen, 0), COALESCE(?, 0)), count=count+?, "
                        "best_match=MAX(COALESCE(best_match, 0), COALESCE(?, 0)) WHERE id=?",
                        (gone["first_seen"], gone["first_seen"], gone["last_seen"], gone["count"] or 0,
                         gone["best_match"], keep["id"]))
                    self._db.execute("DELETE FROM things WHERE id=?", (gone["thing_id"],))
                    self._db.execute("DELETE FROM people WHERE id=?", (gone["id"],))
                    tid, pid = keep["thing_id"], keep["id"]
                else:
                    self._db.execute("UPDATE people SET name=? WHERE id=?", (name, person_id))
                    self._db.execute("UPDATE sightings SET label=? WHERE person_id=?", (name, person_id))
                    self._db.execute("UPDATE things SET label=? WHERE id=?", (name, p["thing_id"]))
                    tid, pid = p["thing_id"], person_id
                self._db.execute("UPDATE things SET count=(SELECT COUNT(*) FROM sightings WHERE thing_id=?), "
                                 "first_seen=COALESCE((SELECT MIN(ts) FROM sightings WHERE thing_id=?), first_seen), "
                                 "last_seen=COALESCE((SELECT MAX(last_ts) FROM sightings WHERE thing_id=?), last_seen) "
                                 "WHERE id=?", (tid, tid, tid, tid))
            self.people_version += 1
            return self.person(pid)

    def forget_person(self, person_id: int) -> bool:
        """Deletes their photos, match data and sightings, and the pictures those kept. A
        forgotten name is not re-enrolled from faces/ on the next start."""
        with self._lock:
            p = self._db.execute("SELECT * FROM people WHERE id=?", (person_id,)).fetchone()
            if not p:
                return False
            fids = [r["frame_id"] for r in self._db.execute(
                "SELECT frame_id FROM face_refs WHERE person_id=? UNION SELECT frame_id FROM sightings "
                "WHERE person_id=?", (person_id, person_id)) if r["frame_id"]]
            with self._tx():
                self._db.execute("DELETE FROM face_refs WHERE person_id=?", (person_id,))
                self._db.execute("DELETE FROM sightings WHERE person_id=?", (person_id,))
                if p["thing_id"]:
                    self._db.execute("DELETE FROM relations WHERE a=? OR b=?", (p["thing_id"], p["thing_id"]))
                    self._db.execute("DELETE FROM things WHERE id=?", (p["thing_id"],))
                self._db.execute("DELETE FROM people WHERE id=?", (person_id,))
                if p["name"]:
                    self._db.execute("INSERT OR IGNORE INTO forgotten(name) VALUES(?)", (p["name"].lower(),))
                self._delete_frames(fids)
            self.people_version += 1
            return True

    def known_names(self) -> list[str]:
        with self._lock:
            return [r["name"] for r in self._db.execute("SELECT name FROM people WHERE name IS NOT NULL ORDER BY name")]

    def people(self, threshold: float | None = None, greet: bool | None = None, recent: int = 20) -> dict:
        """GET /api/people"""
        with self._lock:
            rows = self._db.execute("SELECT * FROM people ORDER BY (name IS NULL), COALESCE(last_seen, created) DESC"
                                    ).fetchall()
            people = [self._person_dict(r) for r in rows]
            rec = self._db.execute(
                "SELECT s.*, p.name AS pname FROM sightings s JOIN people p ON p.id=s.person_id "
                "WHERE s.kind='person' ORDER BY s.ts DESC LIMIT ?", (recent,)).fetchall()
        return {"people": people,
                "recent": [{"name": r["pname"], "person_id": r["person_id"], "ts": r["ts"], "place": r["place"] or "",
                            "match": r["score"], "frame_id": r["frame_id"]} for r in rec],
                "threshold": threshold, "greet": greet}

    # ── The trail and the day's numbers ─────────────────────────────────────────────────

    def log_pose(self, sensors: Sensors, ts: float | None = None) -> None:
        """Called about once a second. Keeps thinned trail points (none while he sits still),
        and running totals for the day: distance, time awake, battery used."""
        ts = float(sensors.ts or time.time()) if ts is None else ts
        x, y, heading = self._pose_of(sensors)
        with self._lock:
            date = local_date(ts)
            if self._day is None or self._day["date"] != date:
                self._flush_day(force=True)
                row = self._db.execute("SELECT * FROM days WHERE date=?", (date,)).fetchone()
                self._day = {"date": date, "distance_m": row["distance_m"] if row else 0.0,
                             "awake_s": row["awake_s"] if row else 0.0,
                             "battery_used": row["battery_used"] if row else 0.0, "dirty": False, "flushed": ts}
            day, prev = self._day, self._pose
            if prev is not None and 0 < ts - prev["ts"] <= AWAKE_GAP_S:
                day["awake_s"] += ts - prev["ts"]
                day["dirty"] = True
            pose = dict(prev or {})
            pose["ts"] = ts
            if x is not None:
                anchor = pose.get("anchor")
                if anchor is None:
                    pose["anchor"] = (x, y)
                elif math.hypot(x - anchor[0], y - anchor[1]) >= ODOM_JITTER_M:
                    day["distance_m"] += math.hypot(x - anchor[0], y - anchor[1])
                    pose["anchor"] = (x, y)
                    day["dirty"] = True
                last = pose.get("trail")
                turned = last is not None and abs((heading - last[2] + 180) % 360 - 180) >= TRAIL_TURN_DEG
                if last is None or math.hypot(x - last[0], y - last[1]) >= TRAIL_STEP_M or turned:
                    self._db.execute("INSERT OR REPLACE INTO trail(ts, x, y, heading) VALUES(?,?,?,?)",
                                     (ts, x, y, heading))
                    pose["trail"] = (x, y, heading)
            bat = sensors.battery_pct
            if bat is not None:
                ref = pose.get("bat_ref")
                if sensors.charging or ref is None:
                    pose["bat_ref"] = bat
                elif bat < ref:
                    day["battery_used"] += ref - bat
                    pose["bat_ref"] = bat
                    day["dirty"] = True
            was_charging = (prev or {}).get("charging")
            pose["charging"] = bool(sensors.charging)
            self._pose = pose
            self._flush_day(now=ts)
        if was_charging is not None and was_charging != bool(sensors.charging):
            self.record_event("Back on the dock." if sensors.charging else "Left the dock.", ts=ts, sensors=sensors)

    def _flush_day(self, force: bool = False, now: float | None = None) -> None:
        d = self._day
        if not d or not d["dirty"]:
            return
        now = time.time() if now is None else now
        if not force and now - d["flushed"] < DAY_FLUSH_S:
            return
        self._db.execute(
            "INSERT INTO days(date, distance_m, awake_s, battery_used) VALUES(?,?,?,?) ON CONFLICT(date) DO UPDATE "
            "SET distance_m=excluded.distance_m, awake_s=excluded.awake_s, battery_used=excluded.battery_used",
            (d["date"], d["distance_m"], d["awake_s"], d["battery_used"]))
        d["dirty"], d["flushed"] = False, now

    def count_turn(self, ts: float | None = None) -> None:
        """The brain calls this once per conversation turn."""
        date = local_date(time.time() if ts is None else ts)
        with self._lock:
            self._db.execute("INSERT INTO days(date, turns) VALUES(?, 1) ON CONFLICT(date) DO UPDATE SET turns=turns+1",
                             (date,))

    def trail(self, since: float, until: float | None = None) -> list[list[float]]:
        """Thinned trail points [[x, y], …] between two times, for a mission's last run."""
        with self._lock:
            rows = self._db.execute("SELECT x, y FROM trail WHERE ts>=? AND ts<=? ORDER BY ts",
                                    (since, until if until is not None else 1e18)).fetchall()
        return [[round(r["x"], 3), round(r["y"], 3)] for r in rows]

    def trail_distance(self, since: float, until: float | None = None) -> float:
        pts = self.trail(since, until)
        return round(sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])), 2)

    def day_stats(self, date: str) -> dict:
        start, end = day_bounds(date)
        with self._lock:
            self._flush_day(force=True)
            row = self._db.execute("SELECT * FROM days WHERE date=?", (date,)).fetchone()
            people = self._db.execute("SELECT COUNT(DISTINCT person_id) c FROM sightings WHERE kind='person' "
                                      "AND ts>=? AND ts<?", (start, end)).fetchone()["c"]
            new_things = self._db.execute("SELECT COUNT(*) c FROM things WHERE kind='thing' AND count>0 "
                                          "AND first_seen>=? AND first_seen<?", (start, end)).fetchone()["c"]
        return {"distance_m": round(row["distance_m"], 1) if row else 0.0,
                "awake_s": round(row["awake_s"]) if row else 0,
                "people": people, "new_things": new_things,
                "conversations": row["turns"] if row else 0,
                "battery_used": round(row["battery_used"], 1) if row else 0.0}

    def day_evidence(self, date: str, max_items: int = 40) -> dict:
        """What the diary may use for one day: stats, a timeline and the frames it cites.
        Timeline: events, each visit by a person, and each thing seen for the first time."""
        start, end = day_bounds(date)
        stats = self.day_stats(date)
        with self._lock:
            rows = self._db.execute(
                "SELECT s.*, t.first_seen AS tfirst, p.name AS pname FROM sightings s "
                "LEFT JOIN things t ON t.id=s.thing_id LEFT JOIN people p ON p.id=s.person_id "
                "WHERE s.ts>=? AND s.ts<? ORDER BY s.ts", (start, end)).fetchall()
        items: list[dict] = []
        last_visit: dict[int, float] = {}
        firsts: set[int] = set()
        for r in rows:
            text = ""
            if r["kind"] == "event":
                text = r["label"]
            elif r["kind"] == "person":
                pid = r["person_id"]
                prev = last_visit.get(pid)
                last_visit[pid] = r["last_ts"] or r["ts"]
                if prev is not None and r["ts"] - prev <= SIGHTING_GAP_S:
                    continue
                text = f"{r['pname']} in view" if r["pname"] else "Someone I don't know in view"
            elif r["kind"] == "thing":
                tid = r["thing_id"]
                if tid in firsts or r["tfirst"] is None or not (start <= r["tfirst"] < end) or abs(r["ts"] - r["tfirst"]) > 1:
                    continue
                firsts.add(tid)
                text = f"First saw {a_label(r['label'])}"
            if not text:
                continue
            text = text.rstrip(" .")                   # an event's own full stop, before the place
            if r["place"]:
                text += f" ({r['place']})"
            items.append({"ts": r["ts"], "text": text, "frame_id": r["frame_id"], "label": r["label"]})
        if len(items) > max_items:
            keep = [i for i in items if not i["text"].startswith("First saw")]
            items = sorted(keep + [i for i in items if i["text"].startswith("First saw")][: max(0, max_items - len(keep))],
                           key=lambda i: i["ts"])[:max_items]
        cites, timeline = [], []
        for it in items:
            n = None
            if it["frame_id"]:
                n = len(cites) + 1
                cites.append({"n": n, "frame_id": it["frame_id"], "label": it["label"], "ts": it["ts"]})
            timeline.append({"ts": it["ts"], "text": it["text"], "cite": n})
        return {"date": date, "stats": stats, "timeline": timeline, "cites": cites}

    def days(self) -> list[dict]:
        """GET /api/diary/days, newest first."""
        with self._lock:
            self._flush_day(force=True)
            dates = {r["date"] for r in self._db.execute("SELECT date FROM days")}
            dates |= {r["d"] for r in self._db.execute(
                "SELECT DISTINCT date(ts, 'unixepoch', 'localtime') d FROM sightings")}
            written = {r["date"] for r in self._db.execute("SELECT date FROM diary")}
        out = []
        for d in sorted(dates, reverse=True):
            s = self.day_stats(d)
            out.append({"date": d, "distance_m": s["distance_m"], "new_things": s["new_things"],
                        "people": s["people"], "has_entry": d in written})
        return out

    # ── Diary ────────────────────────────────────────────────────────────────────────────

    def save_diary(self, date: str, entry: dict) -> None:
        with self._lock:
            self._db.execute("INSERT OR REPLACE INTO diary(date, entry, written_at) VALUES(?,?,?)",
                             (date, json.dumps(entry), entry.get("written_at") or time.time()))

    def diary(self, date: str) -> dict | None:
        with self._lock:
            row = self._db.execute("SELECT entry FROM diary WHERE date=?", (date,)).fetchone()
        return json.loads(row["entry"]) if row else None

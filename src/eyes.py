"""Looking: deliberate looks, the background look loop, boxes, and the face watcher.

- A deliberate look always uses a fresh frame (never a cached caption), sent at 384 px on the
  long side, the measured sweet spot. It runs whatever the background is doing.
- The background loop looks at most once a second, only when the model is free, only when he
  is nearly still (a moving camera blurs), and only when the picture changed: the frame's image
  embedding is compared with the last frame he looked at. While moving he still looks at
  least once a minute.
- Time is stamped after the model call; stamping before made captions look 6 s old on arrival.
- Boxes describe one moment. As soon as he moves a little they are dropped.
- The face watcher runs about 5 times a second, says when who-is-in-view changes, records a
  person sighting at most once a minute (or when they come back), and raises a notice when a
  known person turns up after ten minutes or more away.
"""

from __future__ import annotations

import io
import threading
import time
from dataclasses import dataclass, replace
from typing import Any, Callable

import numpy as np

from src.contracts import Box, FaceSeen, Frame, Look, Scene, Sensors

LOOK_SIZE = 384               # long side sent to the model
FRESH_WAIT_S = 0.6            # a deliberate look waits this long for a frame newer than the ask
FRESH_MAX_AGE_S = 1.0         # ...or takes the newest if it is at least this young
BACKGROUND_EVERY_S = 1.0
MOVING_LOOK_EVERY_S = 60.0
STILL_SPEED = 0.05            # m/s; slower counts as still
STILL_YAW = 8.0               # deg/s
# Same picture or not, as cosine similarity of image embeddings (embeddinggemma through
# Ollama). Measured on the drawn scenes in proposals/kit/*.svg rendered at 1280x720 and sent at
# 384 px: the same frame with sensor-like noise, +15% brightness or a 20-80 px shift scored
# 0.991-0.996; the person in the doorway removed 0.965; the other scene 0.885. Removing only the
# mug scored 0.989, so a small thing vanishing is not caught by this gate (a deliberate look
# still sees it).
SAME_SCENE = 0.985
FACES_EVERY_S = 0.2
FACES_FRESH_S = 1.0           # faces() never answers with anything older than this
FRAME_STALE_S = 2.0           # a frame older than this shows nobody
PERSON_EVERY_S = 60.0         # a person sighting at most this often while they stay
LEFT_AFTER_S = 3.0            # out of view this long counts as having left
GREET_AFTER_S = 600.0         # a known person away this long gets a notice
BOX_MOVE_M = 0.05             # boxes are dropped after this much travel...
BOX_TURN_DEG = 3.0            # ...or this much turn


def shrink(jpeg: bytes, size: int = LOOK_SIZE) -> bytes:
    """The frame at `size` px on the long side (never enlarged). Empty when the bytes are not a
    picture: a frame cut short on the way from the robot must not reach the model, which
    answers a broken image with an error instead of a scene."""
    try:
        from PIL import Image

        img = Image.open(io.BytesIO(jpeg))
        img.load()                                  # a truncated file only fails here
        if max(img.size) <= size:
            return jpeg
        img = img.convert("RGB")
        img.thumbnail((size, size))
        out = io.BytesIO()
        img.save(out, "JPEG", quality=85)
        return out.getvalue()
    except Exception:  # noqa: BLE001
        return b""


def _cos(a: list[float] | None, b: list[float] | None) -> float | None:
    if not a or not b or len(a) != len(b):
        return None
    va, vb = np.asarray(a, np.float32), np.asarray(b, np.float32)
    n = float(np.linalg.norm(va) * np.linalg.norm(vb))
    return float(va @ vb) / n if n else None


@dataclass
class _Capture:
    frame: Frame
    received: float
    sensors: Sensors
    names: tuple[str, ...] = ()  # populated only if this exact frame passes the face watcher


class Eyes:
    """Implements `contracts.Eyes`. `faces` is a `faces.Faces` or `faces.SimFaces`."""

    def __init__(self, robot: Any, model: Any, memory: Any, faces: Any, bus: Any,
                 clock: Callable[[], float] = time.time) -> None:
        self.robot, self.model, self.memory, self.faces_src, self.bus = robot, model, memory, faces, bus
        self.clock = clock
        self._capture: _Capture | None = None
        self._frame_cv = threading.Condition()
        self._lock = threading.Lock()           # small state only; never held over a model call
        self._bg_lock = threading.Lock()        # one background look at a time
        self._face_lock = threading.Lock()
        self._latest: Look | None = None
        self._last_emb: list[float] | None = None
        self._last_look_at = 0.0
        self._last_bg_frame = -1
        self._boxes_pose: tuple | None = None
        self._faces: list[FaceSeen] = []
        self._faces_at = 0.0
        self._faces_frame = -1
        self._published_faces: tuple = ()
        self._face_event_at = float("-inf")
        self._present: dict[int, float] = {}    # person id → last time in view
        self._recorded: dict[int, float] = {}   # person id → last sighting recorded
        self.stats = {"looks": 0, "background": 0, "skipped": 0, "change_check_ms": None,
                      "caption_ms": None}
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        try:
            robot.on_frame(self._on_frame)
        except Exception:  # noqa: BLE001 — no camera yet: frames simply never arrive
            pass

    # ── Lifecycle ────────────────────────────────────────────────────────────────────────

    def start(self) -> None:
        if self._threads:
            return
        for name, fn, every in (("eyes-background", self.background_tick, BACKGROUND_EVERY_S),
                                ("eyes-faces", self.faces_tick, FACES_EVERY_S)):
            t = threading.Thread(target=self._loop, args=(fn, every), name=name, daemon=True)
            t.start()
            self._threads.append(t)

    def close(self) -> None:
        self._stop.set()

    def _loop(self, fn: Callable[[], Any], every: float) -> None:
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                fn()
            except Exception as e:  # noqa: BLE001 — a bad frame must not end the loop
                print(f"[eyes] {fn.__name__}: {e}", flush=True)
            self._stop.wait(max(0.01, every - (time.monotonic() - t0)))

    # ── Frames ───────────────────────────────────────────────────────────────────────────

    def _on_frame(self, frame: Frame) -> None:
        capture = _Capture(frame, self.clock(), replace(self._sensors()))
        with self._frame_cv:
            self._capture = capture
            self._frame_cv.notify_all()

    def _newest(self) -> _Capture | None:
        with self._frame_cv:
            return self._capture

    def _fresh_capture(self) -> _Capture | None:
        asked = self.clock()
        with self._frame_cv:
            self._frame_cv.wait_for(lambda: self._capture is not None and self._capture.received >= asked,
                                    FRESH_WAIT_S)
            capture = self._capture
        if capture is not None and self.clock() - capture.received <= FRESH_MAX_AGE_S:
            return capture
        try:
            direct = self.robot.frame()
        except Exception:  # noqa: BLE001
            return None
        if direct and direct.jpeg and 0 <= self.clock() - direct.ts <= FRESH_MAX_AGE_S:
            # No callback-time pose accompanies a frame fetched from the driver's cache.
            return _Capture(direct, direct.ts, Sensors())
        return None

    def fresh_frame(self) -> Frame | None:
        """A frame that arrived after this call, or failing that one under a second old."""
        capture = self._fresh_capture()
        return capture.frame if capture else None

    def _sensors(self) -> Sensors:
        try:
            return self.robot.sensors() or Sensors()
        except Exception:  # noqa: BLE001
            return Sensors()

    # ── Looking ──────────────────────────────────────────────────────────────────────────

    def look(self, question: str | None = None) -> Look | None:
        """Take a fresh frame now and report it. None if there is no picture."""
        capture = self._fresh_capture()
        if capture is None:
            return None
        small = shrink(capture.frame.jpeg)
        if not small:
            return None                               # not a picture: the same as no picture
        t0 = time.perf_counter()
        try:
            scene, answer = self.model.scene(small, question)
        except Exception:  # noqa: BLE001 — contract says it never raises; be sure
            scene, answer = Scene(), None
        took = (time.perf_counter() - t0) * 1000
        ts = self.clock()                         # after the call, not before
        with self._lock:
            self.stats["looks"] += 1
            self.stats["caption_ms"] = round(took, 1)
        return self._finish(capture, scene, answer, ts, took, None)

    def _finish(self, capture: _Capture, scene: Scene, answer: str | None, ts: float, took: float,
                emb: list[float] | None) -> Look:
        frame = capture.frame
        frame_id = frame.id
        try:
            frame_id, _new = self.memory.remember_look(frame.jpeg, scene, capture.sensors, capture.received,
                                                       emb, list(capture.names))
        except Exception as e:  # noqa: BLE001 — a full disk must not lose the answer
            print(f"[eyes] could not store a look: {e}", flush=True)
        if emb is None:
            try:
                emb = self.memory.frame_embedding(frame_id)
            except Exception:  # noqa: BLE001
                emb = None
        look = Look(frame_id=frame_id, ts=ts, jpeg=frame.jpeg, scene=scene, answer=answer, took_ms=round(took, 1))
        with self._lock:
            self._latest = look
            self._last_look_at = ts
            if emb:
                self._last_emb = emb
        self.bus.publish("look", look=look.to_dict(), boxes=[])
        return look

    def latest(self) -> Look | None:
        """The last look, background or deliberate, however old."""
        with self._lock:
            return self._latest

    def background_tick(self) -> str:
        """One pass of the background loop. Returns what it did, for tests and the log:
        busy | no frame | same frame | moving | skipped | failed | looked."""
        if not self._bg_lock.acquire(blocking=False):
            return "busy"
        try:
            if not self.model.background_ok():
                return "busy"
            capture = self._newest()
            if capture is None:
                return "no frame"
            frame = capture.frame
            if frame.id == self._last_bg_frame:
                return "same frame"
            now = self.clock()
            s = capture.sensors
            moving = abs(s.speed) > STILL_SPEED or abs(s.yaw_rate) > STILL_YAW
            overdue = moving and now - self._last_look_at >= MOVING_LOOK_EVERY_S
            if moving and not overdue:
                return "moving"
            self._last_bg_frame = frame.id
            small = shrink(frame.jpeg)
            if not small:
                return "bad frame"
            t0 = time.perf_counter()
            try:
                embs = self.model.embed_images([small])
            except Exception:  # noqa: BLE001
                embs = []
            emb = embs[0] if embs else None
            with self._lock:
                self.stats["change_check_ms"] = round((time.perf_counter() - t0) * 1000, 1)
                sim = _cos(emb, self._last_emb)
                if not overdue and sim is not None and sim >= SAME_SCENE:
                    self.stats["skipped"] += 1
                    return "skipped"
            if not self.model.background_ok():    # someone started talking meanwhile
                return "busy"
            t0 = time.perf_counter()
            try:
                scene, _ = self.model.scene(small, None)
            except Exception:  # noqa: BLE001
                scene = Scene()
            took = (time.perf_counter() - t0) * 1000
            ts = self.clock()
            if not scene.caption and not scene.objects:
                return "failed"
            with self._lock:
                self.stats["background"] += 1
                self.stats["caption_ms"] = round(took, 1)
            self._finish(capture, scene, None, ts, took, emb)
            return "looked"
        finally:
            self._bg_lock.release()

    # ── Boxes ────────────────────────────────────────────────────────────────────────────

    def _pose(self, s: Sensors) -> tuple:
        return (s.odom_ok, s.x, s.y, s.heading_deg)

    def locate(self, names: list[str]) -> list[Box]:
        """Boxes for `names` in the newest frame, published with a `look` event."""
        capture = self._newest()
        if capture is None or not names:
            return []
        frame = capture.frame
        small = shrink(frame.jpeg)
        try:
            boxes = list(self.model.locate(small, list(names)) or []) if small else []
        except Exception:  # noqa: BLE001
            boxes = []
        with self._lock:
            self._boxes_pose = self._pose(capture.sensors) if boxes else None
            latest = self._latest
        self.bus.publish("look", look=latest.to_dict() if latest else None,
                         boxes=[b.to_dict() for b in boxes], frame_ts=frame.ts)
        return boxes

    def _drop_stale_boxes(self) -> None:
        with self._lock:
            start = self._boxes_pose
        if start is None:
            return
        s = self._sensors()
        ok, x, y, heading = start
        if ok and s.odom_ok:
            turned = abs((s.heading_deg - heading + 180) % 360 - 180)
            moved = ((s.x - x) ** 2 + (s.y - y) ** 2) ** 0.5 > BOX_MOVE_M or turned > BOX_TURN_DEG
        else:
            moved = abs(s.speed) > STILL_SPEED or abs(s.yaw_rate) > STILL_YAW
        if moved:
            with self._lock:
                self._boxes_pose = None
                latest = self._latest
            self.bus.publish("look", look=latest.to_dict() if latest else None, boxes=[])

    # ── Faces ────────────────────────────────────────────────────────────────────────────

    def recent_faces(self) -> list[FaceSeen]:
        with self._lock:
            return list(self._faces) if self.clock() - self._faces_at <= FACES_FRESH_S else []

    def faces(self) -> list[FaceSeen]:
        """Who is in view now; never older than about a second."""
        recent = self.recent_faces()
        with self._lock:
            fresh = self.clock() - self._faces_at <= FACES_FRESH_S
        if fresh:
            return recent
        self.faces_tick(force=True)
        return self.recent_faces()

    def faces_tick(self, force: bool = False) -> list[FaceSeen]:
        """One pass of the face watcher."""
        self._drop_stale_boxes()
        if not self._face_lock.acquire(blocking=force):
            return self.recent_faces()
        try:
            capture = self._newest()
            now = self.clock()
            if capture is None or now - capture.received > FRAME_STALE_S:
                found: list[tuple[FaceSeen, int | None]] = []
            elif capture.frame.id == self._faces_frame and not force:
                with self._lock:
                    self._faces_at = now
                return list(self._faces)
            else:
                try:
                    found = list(self.faces_src.scan(capture.frame.jpeg, capture.received))
                except Exception:  # noqa: BLE001
                    found = []
                capture.names = tuple(face.name for face, pid in found if face.name and pid is not None)
                self._faces_frame = capture.frame.id
            self._after_scan(found, capture, now)
            return [f for f, _ in found]
        finally:
            self._face_lock.release()

    def _after_scan(self, found: list[tuple[FaceSeen, int | None]], capture: _Capture | None, now: float) -> None:
        faces = [f for f, _ in found]
        boxes = tuple((f.name, f.box) for f in faces)
        with self._lock:
            self._faces, self._faces_at = faces, now
            changed = boxes != self._published_faces
            publish = changed and (not boxes or now - self._face_event_at >= FACES_EVERY_S)
            if publish:
                self._published_faces = boxes
                self._face_event_at = now
        if publish:
            self.bus.publish("faces", faces=[f.to_dict() for f in faces])
        if capture is None:
            return
        for face, pid in found:
            if pid is None:
                continue
            last_here = self._present.get(pid)
            came_back = last_here is None or now - last_here > LEFT_AFTER_S
            self._present[pid] = now
            if not came_back and now - self._recorded.get(pid, float("-inf")) < PERSON_EVERY_S:
                continue
            before = self.memory.person(pid) or {}
            self.memory.record_person(pid, face.score, capture.frame.jpeg, capture.sensors, capture.received)
            self._recorded[pid] = now
            last_seen = before.get("last_seen")
            if came_back and before.get("known") and (last_seen is None or now - last_seen >= GREET_AFTER_S):
                name = before.get("name")
                self.bus.publish("notice", level="info", text=f"{name} is here.", kind="arrival",
                                 name=name, person_id=pid)

    # ── Lab ──────────────────────────────────────────────────────────────────────────────

    def lab(self) -> dict:
        """The `eyes` part of GET /api/lab."""
        capture = self._newest()
        at = capture.received if capture else None
        with self._lock:
            checked = self.stats["skipped"] + self.stats["background"]
            skipped = round(100.0 * self.stats["skipped"] / checked, 1) if checked else None
            out = {"camera_age_ms": round((self.clock() - at) * 1000) if at is not None else None,
                   "change_check_ms": self.stats["change_check_ms"], "caption_ms": self.stats["caption_ms"],
                   "skipped_pct": skipped, "search_ms": getattr(self.memory, "last_search_ms", None),
                   "looks": self.stats["looks"], "background_looks": self.stats["background"],
                   "skipped": self.stats["skipped"]}
        return out

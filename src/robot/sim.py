"""A Scout with no hardware behind it.

A flat 2-D world: two rooms made of wall segments, a desk and a chair in the way, a dock, a few
labelled things and, if a test adds them, people. The robot is a disc with a pose. A physics
thread integrates the same velocity commands the real bridge takes, with the same
let-go-to-stop hold, so the arbiter and the missions can be tested without a robot. It is for
behaviour and safety, not a 3-D simulator, and does not pretend to be one.

The camera is a cheap ray-cast first-person view of that world (or a recording, a webcam or one
picture), drawn on its own thread so a slow frame never holds up the physics.

World coordinates are metres with heading counter-clockwise from +x. `sensors()` reports them
the way odometry would: relative to where he started (the dock), x ahead, y to his left.
"""

from __future__ import annotations

import io
import math
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Callable

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ..contracts import (
    HOLD_MAX_S,
    HOLD_S,
    MAX_LINEAR,
    MAX_TURN,
    PRECISE_SPEED,
    PRECISE_TURN,
    Box,
    Frame,
    Link,
    Route,
    Sensors,
)

DT = 0.02                 # one physics tick, in simulated seconds (50 Hz)
#: The firmware's turn units are not rad/s (it saturates well below that), so the simulator
#: uses one plain rate per unit instead: cruise (4 units) turns at 80°/s, the precise turn
#: (1.5 units) at 30°/s.
TURN_UNIT_DEG_S = 20.0
RADIUS = 0.08             # the robot is a disc this wide, metres
RANGE_MAX = 3.0           # the forward range sensor reads None beyond this
PERSON_RADIUS = 0.2       # people block him like a post this wide
# People are drawn the way the Scout's upward-looking camera sees them, which a flat camera at
# 10 cm cannot: the face high in the frame and FACE_AT_08 of its height at 0.8 m (the size the
# real follow mode was tuned to), the body below it down to the floor. visible_people() reports
# that face box, so follow behaves here as it did on the robot.
FACE_AT_08 = 0.20
FACE_ROW = 0.30           # the face's centre, as a fraction down the frame
MIN_FACE = 0.07            # a face smaller than this share of the frame's height can't be recognised (beyond about 2.3 m)
DRAWN_KEPT = 60            # how many drawn frames remember who was in them (about 5 s)
TRAIL_STEP = 0.05         # a trail point every this many metres
TRAIL_MAX = 5000

# Battery, in percent per simulated second. Made-up but plausible: hours idle, a couple of
# hours driving, about half an hour on the dock from empty.
DRAIN_IDLE = 0.002
DRAIN_PER_MS = 0.015      # extra per m/s of speed
DRAIN_PER_TURN = 0.005    # extra per 100°/s of turning
CHARGE_RATE = 0.06
BATTERY_START = 80.0
DOCK_REACH = 0.06         # within this of the dock point he is on it

# Camera
CAM_W, CAM_H = 480, 270
FOV_DEG = 90.0
CAMERA_FPS = 11
EYE = 0.10                # camera height, metres
WALL_HEIGHT = 2.4
HORIZON = 0.58            # fraction down the frame: the Scout's camera looks up a little
FOCAL = (CAM_W / 2) / math.tan(math.radians(FOV_DEG / 2))
CY = CAM_H * HORIZON
FRAME_STALE_S = 1.0       # link().camera is False when the last frame is older than this


# ── The world ─────────────────────────────────────────────────────────────────────────────

@dataclass
class Obstacle:
    """A box on the floor that he cannot drive through and the range sensor sees."""

    label: str
    x1: float
    y1: float
    x2: float
    y2: float
    height: float
    color: tuple[int, int, int]


@dataclass
class Thing:
    """Something to look at. Not in his way; drawn as a flat shape with its label under it."""

    label: str
    x: float
    y: float
    width: float
    height: float
    elevation: float = 0.0
    shape: str = "rect"
    color: tuple[int, int, int] = (200, 200, 200)


@dataclass
class Person:
    name: str
    x: float
    y: float


ROOMS = {"The study": (0.0, 0.0, 4.0, 3.0), "The hallway": (4.0, 0.8, 7.0, 2.2)}
#: Where set_room() puts him: x, y, heading in degrees.
ROOM_SPOTS = {"The study": (2.5, 1.2, 180.0), "The hallway": (4.6, 1.5, 0.0)}

WALLS: list[tuple[float, float, float, float, str]] = [
    # The study, with a doorway (y 1.0 to 1.8) in its right wall
    (0.0, 0.0, 4.0, 0.0, "study"), (0.0, 0.0, 0.0, 3.0, "study"), (0.0, 3.0, 4.0, 3.0, "study"),
    (4.0, 0.0, 4.0, 1.0, "study"), (4.0, 1.8, 4.0, 3.0, "study"),
    # The hallway, 3 x 1.4 m, opening off that doorway
    (4.0, 0.8, 7.0, 0.8, "hallway"), (4.0, 2.2, 7.0, 2.2, "hallway"), (7.0, 0.8, 7.0, 2.2, "hallway"),
]
WALL_COLORS = {"study": (196, 178, 150), "hallway": (150, 160, 172)}

FURNITURE = [
    Obstacle("desk", 0.3, 2.35, 1.7, 3.0, 0.75, (120, 84, 56)),
    Obstacle("desk chair", 0.8, 1.6, 1.3, 2.1, 0.9, (60, 62, 70)),
]

#: The dock sits against the study's bottom wall; docked, he faces into the room.
DOCK = (2.0, 0.15, 90.0)

THINGS = [
    Thing("mug", 1.5, 1.55, 0.08, 0.10, shape="mug", color=(235, 232, 225)),
    Thing("plant", 3.65, 2.65, 0.40, 0.70, shape="plant", color=(70, 140, 70)),
    Thing("blinds", 0.03, 1.4, 1.0, 1.0, elevation=0.9, shape="blinds", color=(225, 215, 190)),
    Thing("shoes", 5.2, 0.95, 0.30, 0.10, shape="shoes", color=(50, 40, 35)),
    Thing("window", 6.97, 1.5, 0.8, 0.9, elevation=0.8, shape="window", color=(170, 205, 235)),
]
DOCK_THING = Thing("dock", DOCK[0], DOCK[1] - 0.06, 0.24, 0.05, shape="dock", color=(40, 40, 44))

#: A loop from the dock through the study to the end of the hallway and back, about 14 m.
EVENING_ROUND = [
    (2.0, 0.15), (2.0, 0.7), (0.5, 0.7), (0.5, 1.3), (2.3, 1.3), (2.3, 2.0),
    (3.4, 1.4), (6.2, 1.4), (3.4, 1.4), (2.0, 0.7), (2.0, 0.15),
]


# ── Little geometry ───────────────────────────────────────────────────────────────────────

def _wrap(deg: float) -> float:
    """Into -180..180."""
    return (deg + 180.0) % 360.0 - 180.0


def _seg_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _rect_segments(o: Obstacle) -> list[tuple[float, float, float, float]]:
    return [(o.x1, o.y1, o.x2, o.y1), (o.x2, o.y1, o.x2, o.y2),
            (o.x2, o.y2, o.x1, o.y2), (o.x1, o.y2, o.x1, o.y1)]


def _cast(ox: float, oy: float, angles: np.ndarray, segs: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Distance along each ray to the nearest segment, and which segment. inf where none."""
    n = len(angles)
    if len(segs) == 0:
        return np.full(n, np.inf), np.zeros(n, dtype=int)
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
    ax, ay, bx, by = (segs[:, i][None, :] for i in range(4))
    ex, ey = bx - ax, by - ay
    wx, wy = ax - ox, ay - oy
    denom = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (wx * ey - wy * ex) / denom
        u = (wx * dy - wy * dx) / denom
    hit = (np.abs(denom) > 1e-12) & (t > 1e-9) & (u >= 0.0) & (u <= 1.0)
    t = np.where(hit, t, np.inf)
    idx = t.argmin(axis=1)
    return t[np.arange(n), idx], idx


def _thin(points: list[tuple[float, float]], tolerance: float = 0.05) -> list[tuple[float, float]]:
    """Ramer-Douglas-Peucker: keep the corners, drop the points on straight stretches."""
    if len(points) < 3:
        return list(points)
    (ax, ay), (bx, by) = points[0], points[-1]
    worst, worst_i = 0.0, 0
    for i in range(1, len(points) - 1):
        d = _seg_dist(points[i][0], points[i][1], ax, ay, bx, by)
        if d > worst:
            worst, worst_i = d, i
    if worst <= tolerance:
        return [points[0], points[-1]]
    return _thin(points[: worst_i + 1], tolerance)[:-1] + _thin(points[worst_i:], tolerance)


# ── The camera's view ─────────────────────────────────────────────────────────────────────

_XCAM = (np.arange(CAM_W) + 0.5 - CAM_W / 2) / FOCAL     # positive = right of centre
_OFFSET = np.arctan(_XCAM)
_COSOFF = np.cos(_OFFSET)
_ROWS = np.arange(CAM_H)[:, None]


def _background() -> np.ndarray:
    img = np.zeros((CAM_H, CAM_W, 3), dtype=np.float32)
    for r in range(CAM_H):
        if r < CY:   # ceiling: darker towards the top
            k = r / CY
            img[r] = (52 + 40 * k, 50 + 38 * k, 56 + 36 * k)
        else:        # floor: lighter towards his feet
            k = (r - CY) / (CAM_H - CY)
            img[r] = (70 + 60 * k, 62 + 52 * k, 54 + 44 * k)
    return img


_BACKGROUND = _background()


@dataclass
class _View:
    """Everything the camera needs, copied out of the world under the lock."""

    x: float
    y: float
    th: float
    walls: np.ndarray
    wall_colors: np.ndarray
    obst_segs: np.ndarray
    obst_owner: np.ndarray
    obstacles: list[Obstacle]
    things: list[Thing]
    people: list[Person]


@dataclass
class _Sprite:
    label: str
    kind: str              # thing | person | obstacle
    depth: float
    x1: float
    y1: float
    x2: float
    y2: float
    shape: str = "rect"
    color: tuple[int, int, int] = (200, 200, 200)
    floor: float = 0.0     # people: the row where their feet meet the floor


@dataclass
class _Projection:
    wall_t: np.ndarray
    wall_z: np.ndarray
    wall_idx: np.ndarray
    obst_z: np.ndarray
    obst_id: np.ndarray    # -1 where no obstacle is nearer than the wall
    sprites: list[_Sprite] = field(default_factory=list)


def _project(v: _View) -> _Projection:
    angles = v.th - _OFFSET
    wall_t, wall_idx = _cast(v.x, v.y, angles, v.walls)
    wall_z = wall_t * _COSOFF
    obst_t, obst_seg = _cast(v.x, v.y, angles, v.obst_segs)
    obst_z = obst_t * _COSOFF
    obst_id = np.where(obst_z < wall_z, v.obst_owner[obst_seg] if len(v.obst_owner) else -1, -1)
    p = _Projection(wall_t, wall_z, wall_idx, obst_z, obst_id)

    cos_t, sin_t = math.cos(v.th), math.sin(v.th)

    def place(label, kind, ix, iy, width, height, elev, shape, color):
        vx, vy = ix - v.x, iy - v.y
        z = vx * cos_t + vy * sin_t
        if z < 0.12:
            return
        sx = CAM_W / 2 + FOCAL * (vx * sin_t - vy * cos_t) / z
        col = int(sx)
        if not 0 <= col < CAM_W:
            return
        if z > wall_z[col] + 0.05:           # behind a wall (things on a wall sit just inside it)
            return
        top = CY + FOCAL * (EYE - elev - height) / z
        bottom = CY + FOCAL * (EYE - elev) / z
        half = FOCAL * width / 2 / z
        floor = bottom
        if kind == "person":
            face = min(0.6, FACE_AT_08 * 0.8 / z) * CAM_H
            top, bottom = FACE_ROW * CAM_H - face / 2, FACE_ROW * CAM_H + face / 2
            half = face * 0.75 / 2
        oid = obst_id[col]
        if oid >= 0 and obst_z[col] < z:     # behind furniture that covers it top to bottom
            if CY + FOCAL * (EYE - v.obstacles[oid].height) / obst_z[col] <= top:
                return
        x1, x2 = max(0.0, sx - half), min(float(CAM_W), sx + half)
        y1, y2 = max(0.0, top), min(float(CAM_H), bottom)
        if x2 - x1 < 1 or y2 - y1 < 1:
            return
        p.sprites.append(_Sprite(label, kind, z, x1, y1, x2, y2, shape, color, min(float(CAM_H), floor)))

    for t in v.things:
        place(t.label, "thing", t.x, t.y, t.width, t.height, t.elevation, t.shape, t.color)
    for person in v.people:
        place(person.name, "person", person.x, person.y, 0.0, 0.0, 0.0, "person", (90, 110, 150))
    for k, o in enumerate(v.obstacles):
        cols = np.nonzero(obst_id == k)[0]
        if len(cols) == 0:
            continue
        z = float(obst_z[cols].min())
        top = max(0.0, CY + FOCAL * (EYE - o.height) / z)
        bottom = min(float(CAM_H), CY + FOCAL * EYE / z)
        p.sprites.append(_Sprite(o.label, "obstacle", z, float(cols.min()), top, float(cols.max() + 1),
                                 bottom, "label", o.color))
    p.sprites.sort(key=lambda s: -s.depth)
    return p


_FONT: ImageFont.ImageFont | ImageFont.FreeTypeFont | None = None


def _font():
    global _FONT
    if _FONT is None:
        try:
            _FONT = ImageFont.load_default(size=12)
        except TypeError:   # an older Pillow without sized default fonts
            _FONT = ImageFont.load_default()
    return _FONT


def _render(v: _View) -> bytes:
    p = _project(v)
    # Walls: full height, shaded by distance, faces along y a touch darker so corners read.
    walls = v.walls[p.wall_idx]
    along_x = np.abs(walls[:, 2] - walls[:, 0]) >= np.abs(walls[:, 3] - walls[:, 1])
    shade = (1.0 / (1.0 + 0.22 * np.minimum(p.wall_t, 20.0))) * np.where(along_x, 1.0, 0.82)
    wall_rgb = v.wall_colors[p.wall_idx] * shade[:, None]
    z = np.maximum(p.wall_z, 1e-3)
    top = CY - FOCAL * (WALL_HEIGHT - EYE) / z
    bottom = CY + FOCAL * EYE / z
    img = np.where(((_ROWS >= top[None, :]) & (_ROWS < bottom[None, :]))[..., None],
                   wall_rgb[None, :, :], _BACKGROUND)
    # Furniture: from the floor to its own height, in front of the wall.
    if len(v.obstacles):
        has = p.obst_id >= 0
        oid = np.where(has, p.obst_id, 0)
        heights = np.array([o.height for o in v.obstacles])[oid]
        colors = np.array([o.color for o in v.obstacles], dtype=np.float32)[oid]
        oz = np.where(has, np.maximum(p.obst_z, 1e-3), 1.0)
        otop = CY - FOCAL * (heights - EYE) / oz
        obottom = CY + FOCAL * EYE / oz
        orgb = colors * (1.0 / (1.0 + 0.22 * np.minimum(oz, 20.0)))[:, None]
        mask = has[None, :] & (_ROWS >= otop[None, :]) & (_ROWS < obottom[None, :])
        img = np.where(mask[..., None], orgb[None, :, :], img)

    image = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8), "RGB")
    draw = ImageDraw.Draw(image)
    for s in p.sprites:
        _draw_sprite(draw, s)
    buf = io.BytesIO()
    image.save(buf, "JPEG", quality=80)
    return buf.getvalue()


def _draw_sprite(d: ImageDraw.ImageDraw, s: _Sprite) -> None:
    x1, y1, x2, y2 = s.x1, s.y1, s.x2, s.y2
    w, h = x2 - x1, y2 - y1
    c = s.color
    if s.shape == "person":         # the box is the face; the body hangs below it to the floor
        cx = (x1 + x2) / 2
        if s.floor > y2:
            d.rectangle([cx - w * 1.3, y2 - h * 0.05, cx + w * 1.3, s.floor], fill=c)
        d.ellipse([x1, y1, x2, y2], fill=(214, 180, 150))
        d.ellipse([cx - w * 0.25, y1 + h * 0.35, cx - w * 0.1, y1 + h * 0.5], fill=(40, 30, 30))
        d.ellipse([cx + w * 0.1, y1 + h * 0.35, cx + w * 0.25, y1 + h * 0.5], fill=(40, 30, 30))
    elif s.shape == "mug":
        d.rectangle([x1, y1, x2 - w * 0.25, y2], fill=c)
        d.ellipse([x2 - w * 0.4, y1 + h * 0.2, x2, y1 + h * 0.7], outline=c, width=max(1, int(w * 0.08)))
    elif s.shape == "plant":
        d.rectangle([x1 + w * 0.25, y1 + h * 0.65, x2 - w * 0.25, y2], fill=(150, 90, 60))
        d.ellipse([x1, y1, x2, y1 + h * 0.75], fill=c)
    elif s.shape == "shoes":
        d.ellipse([x1, y1, x1 + w * 0.48, y2], fill=c)
        d.ellipse([x1 + w * 0.52, y1, x2, y2], fill=c)
    elif s.shape == "window":
        d.rectangle([x1, y1, x2, y2], fill=c, outline=(235, 235, 235), width=2)
        d.line([((x1 + x2) / 2, y1), ((x1 + x2) / 2, y2)], fill=(235, 235, 235), width=2)
        d.line([(x1, (y1 + y2) / 2), (x2, (y1 + y2) / 2)], fill=(235, 235, 235), width=2)
    elif s.shape == "blinds":
        d.rectangle([x1, y1, x2, y2], fill=c)
        for i in range(1, 10):
            y = y1 + h * i / 10
            d.line([(x1, y), (x2, y)], fill=(160, 150, 130), width=1)
    elif s.shape == "dock":
        d.rectangle([x1, y1, x2, y2], fill=c)
        d.line([(x1 + w * 0.2, y1 + h / 2), (x2 - w * 0.2, y1 + h / 2)], fill=(230, 120, 60), width=2)
    elif s.shape == "rect":
        d.rectangle([x1, y1, x2, y2], fill=c)
    if s.kind == "person":
        return    # people are recognised by the face model, not by a caption
    font = _font()
    tx, ty = (x1 + x2) / 2, min(y2 + 3, CAM_H - 14)
    if s.shape == "label":     # furniture: the label sits on its face
        ty = min((y1 + y2) / 2, CAM_H - 14)
    box = d.textbbox((tx, ty), s.label, font=font, anchor="mt")
    d.rectangle([box[0] - 2, box[1] - 1, box[2] + 2, box[3] + 1], fill=(20, 20, 24))
    d.text((tx, ty), s.label, fill=(240, 240, 240), font=font, anchor="mt")


# ── Precise moves run inside the physics tick ─────────────────────────────────────────────

@dataclass
class _Task:
    kind: str              # move | turn
    asked: float           # metres or degrees, always positive
    ux: float = 0.0        # move: unit direction in the body frame (forward, right)
    uy: float = 0.0
    sign: float = 1.0      # turn: +1 left, -1 right
    speed: float = PRECISE_SPEED
    done: float = 0.0
    result: dict | None = None
    finished: threading.Event = field(default_factory=threading.Event)


# ── The robot ─────────────────────────────────────────────────────────────────────────────

class SimRobot:
    """Implements `contracts.Robot` against the world above.

    `camera` is "render" (default), "off", "video:<path>", "webcam" or "still:<path>".
    `time_scale` runs simulated time faster than real time (100 = a 2 s move takes 20 ms); the
    physics are the same fixed 20 ms ticks either way, so results do not depend on it.
    """

    kind = "sim"

    def __init__(self, camera: str = "render", time_scale: float = 1.0) -> None:
        self.time_scale = max(0.01, float(time_scale))
        self.camera_source = camera
        self._lock = threading.RLock()
        self._closed = threading.Event()
        self._threads: list[threading.Thread] = []
        self._running = False
        self._t = 0.0                          # simulated seconds since start
        self._callbacks: list[Callable[[Frame], None]] = []
        self._frame: Frame | None = None
        self._frame_id = 0
        self._drawn: dict[int, list] = {}      # drawn frame -> who was in view when it was drawn
        self._pushed: bytes | None = None
        self._camera_detail = ""
        self._cap = None                       # cv2.VideoCapture for video/webcam
        self._cap_skip = 1
        self._still: bytes | None = None
        self._mode = "render"
        self._routes: dict[str, dict] = {
            "Evening round": {"points": list(EVENING_ROUND), "saved": datetime.now().strftime("%Y-%m-%d %H:%M")},
        }
        self._patrol: dict = {"running": False, "name": None}
        self._patrol_stop = threading.Event()
        self._reset_world()

    # ── Lifecycle ─────────────────────────────────────────────────────────────────────

    def start(self) -> None:
        if self._running:
            return
        self._closed.clear()
        self._running = True
        self._open_camera()
        for target, name in ((self._physics_loop, "sim-physics"), (self._camera_loop, "sim-camera")):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)

    def close(self) -> None:
        self.halt()
        self._running = False
        self._closed.set()
        for t in self._threads:
            t.join(timeout=2.0)
        self._threads.clear()
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:  # noqa: BLE001
                pass
            self._cap = None

    def _reset_world(self) -> None:
        with self._lock:
            self._x, self._y, self._th = DOCK[0], DOCK[1], math.radians(DOCK[2])
            self._x0, self._y0, self._th0 = self._x, self._y, self._th
            self._cmd = (0.0, 0.0, 0.0)
            self._hold_until = 0.0
            self._speed = 0.0
            self._yaw_rate = 0.0
            self._battery = BATTERY_START
            self._placed: list[Obstacle] = []
            self._people: list[Person] = []
            self._trail: list[tuple[float, float]] = [(self._x, self._y)]
            self._since_save: list[tuple[float, float]] = [(self._x, self._y)]
            self._task: _Task | None = None
            self._link_down_until = 0.0
            self._rebuild_geometry()

    def _rebuild_geometry(self) -> None:
        obstacles = FURNITURE + self._placed
        self._obstacles = obstacles
        self._walls = np.array([w[:4] for w in WALLS], dtype=float)
        self._wall_colors = np.array([WALL_COLORS[w[4]] for w in WALLS], dtype=np.float32)
        segs, owner = [], []
        for k, o in enumerate(obstacles):
            for s in _rect_segments(o):
                segs.append(s)
                owner.append(k)
        self._obst_segs = np.array(segs, dtype=float).reshape(-1, 4)
        self._obst_owner = np.array(owner, dtype=int)
        self._all_segs = np.vstack([self._walls, self._obst_segs])

    # ── Motion ────────────────────────────────────────────────────────────────────────

    def twist(self, forward: float, right: float, turn_left: float, hold_s: float = HOLD_S) -> bool:
        try:
            values = [float(forward), float(right), float(turn_left), float(hold_s)]
        except (TypeError, ValueError):
            return False
        if not all(math.isfinite(v) for v in values):
            return False
        if not self._running or not self._link_up():
            return False
        f = max(-MAX_LINEAR, min(MAX_LINEAR, values[0]))
        r = max(-MAX_LINEAR, min(MAX_LINEAR, values[1]))
        t = max(-MAX_TURN, min(MAX_TURN, values[2]))
        hold = max(0.0, min(HOLD_MAX_S, values[3]))
        with self._lock:
            # A drive command takes over from a firmware move or a patrol, as on the robot.
            self._end_task("interrupted")
            self._patrol_stop.set()
            self._cmd = (f, r, t)
            self._hold_until = self._t + hold
        return True

    def halt(self) -> None:
        with self._lock:
            self._cmd = (0.0, 0.0, 0.0)
            self._hold_until = 0.0
            self._patrol_stop.set()
            self._end_task("halted")

    def move_precise(self, forward_m: float, right_m: float, speed: float = PRECISE_SPEED) -> dict:
        try:
            f, r, s = float(forward_m), float(right_m), float(speed)
        except (TypeError, ValueError):
            return {"ok": False, "reason": "refused", "why": "That isn't a distance.", "done_m": 0.0}
        if not all(math.isfinite(v) for v in (f, r, s)) or s <= 0:
            return {"ok": False, "reason": "refused", "why": "That isn't a distance.", "done_m": 0.0}
        self._patrol_stop.set()
        return self._move(f, r, s)

    def turn_precise(self, left_deg: float) -> dict:
        try:
            a = float(left_deg)
        except (TypeError, ValueError):
            a = math.nan
        if not math.isfinite(a):
            return {"ok": False, "mode": "sim", "reason": "refused", "achieved_deg": 0.0}
        self._patrol_stop.set()
        return self._turn(a)

    def _move(self, f: float, r: float, speed: float) -> dict:
        dist = math.hypot(f, r)
        if dist < 1e-9:
            return {"ok": True, "mode": "sim", "done_m": 0.0, "asked_m": 0.0}
        speed = min(speed, MAX_LINEAR)
        task = _Task("move", dist, ux=f / dist, uy=r / dist, speed=speed)
        return self._run(task, dist / speed)

    def _turn(self, a: float) -> dict:
        if abs(a) < 1e-9:
            return {"ok": True, "mode": "sim", "achieved_deg": 0.0, "asked_deg": 0.0}
        task = _Task("turn", abs(a), sign=math.copysign(1.0, a))
        return self._run(task, abs(a) / (PRECISE_TURN * TURN_UNIT_DEG_S))

    def _run(self, task: _Task, sim_seconds: float) -> dict:
        """Hand a precise move to the physics thread and wait for it to finish."""
        if not self._running:
            return self._result(task, False, "not running", "The simulator isn't running.")
        if not self._link_up():
            return self._result(task, False, "no link", "The robot isn't answering.")
        with self._lock:
            self._end_task("interrupted")
            self._cmd, self._hold_until = (0.0, 0.0, 0.0), 0.0
            self._task = task
        # Generous: twice the simulated time in real time, plus slack for a busy machine.
        if not task.finished.wait(sim_seconds / self.time_scale * 2 + 3.0):
            with self._lock:
                if self._task is task:
                    self._task = None
                    task.result = self._result(task, False, "failed", "The move took too long.")
        return task.result or self._result(task, False, "failed", "The move didn't finish.")

    @staticmethod
    def _result(task: _Task, ok: bool, reason: str = "", why: str = "") -> dict:
        done = task.asked if ok else task.done
        if task.kind == "move":
            out = {"ok": ok, "mode": "sim", "done_m": round(done, 4), "asked_m": round(task.asked, 4)}
        else:
            out = {"ok": ok, "mode": "sim", "achieved_deg": round(task.sign * done, 3),
                   "asked_deg": round(task.sign * task.asked, 3)}
        if not ok:
            out["reason"], out["why"] = reason, why
        return out

    def _end_task(self, reason: str) -> None:
        """Under the lock: end the running precise move early."""
        task = self._task
        if task is None:
            return
        self._task = None
        why = {"halted": "Stopped.", "interrupted": "Another command took over.",
               "blocked": "Something is in the way."}.get(reason, "")
        task.result = self._result(task, False, reason, why)
        task.finished.set()

    # ── Physics ───────────────────────────────────────────────────────────────────────

    def _physics_loop(self) -> None:
        # Fixed ticks of simulated time, paced against the wall clock. When the machine is
        # busy it runs several ticks per wake-up; it never changes the tick length.
        real0 = time.monotonic()
        ticks = 0
        tick_real = DT / self.time_scale
        while not self._closed.is_set():
            due = int((time.monotonic() - real0) / tick_real)
            behind = due - ticks
            if behind > 500:                       # hopelessly behind: drop the backlog
                real0 += (behind - 500) * tick_real
                behind = 500
            for _ in range(max(0, behind)):
                with self._lock:
                    self._tick()
                ticks += 1
            wait = real0 + (ticks + 1) * tick_real - time.monotonic()
            self._closed.wait(max(0.001, wait))

    def _tick(self) -> None:
        self._t += DT
        x0, y0, th0 = self._x, self._y, self._th
        task = self._task
        if task is not None:
            self._tick_task(task)
        elif self._t < self._hold_until:
            f, r, t = self._cmd
            self._th += math.radians(t * TURN_UNIT_DEG_S) * DT
            if f or r:
                nx, ny = self._body_to_world(f * DT, r * DT)
                if not self._collides(nx, ny):     # a wall stops him; he stays out
                    self._x, self._y = nx, ny
        elif self._cmd != (0.0, 0.0, 0.0):
            self._cmd = (0.0, 0.0, 0.0)            # the hold ran out: stop by itself
        moved = math.hypot(self._x - x0, self._y - y0)
        self._speed = moved / DT
        self._yaw_rate = math.degrees(self._th - th0) / DT
        self._th = math.atan2(math.sin(self._th), math.cos(self._th))
        self._update_battery()
        lx, ly = self._trail[-1]
        gap = math.hypot(self._x - lx, self._y - ly)
        # A point every few centimetres while moving, and one where he comes to rest, so the
        # corners of a saved route are where he actually turned.
        if gap >= TRAIL_STEP or (not moved and gap > 0.005):
            self._trail.append((self._x, self._y))
            self._since_save.append((self._x, self._y))
            if len(self._trail) > TRAIL_MAX:
                del self._trail[: len(self._trail) - TRAIL_MAX]

    def _tick_task(self, task: _Task) -> None:
        if task.kind == "turn":
            step = min(PRECISE_TURN * TURN_UNIT_DEG_S * DT, task.asked - task.done)
            self._th += math.radians(task.sign * step)
            task.done += step
        else:
            step = min(task.speed * DT, task.asked - task.done)
            nx, ny = self._body_to_world(task.ux * step, task.uy * step)
            if self._collides(nx, ny):
                self._end_task("blocked")
                return
            self._x, self._y = nx, ny
            task.done += step
        if task.done >= task.asked - 1e-9:
            self._task = None
            task.result = self._result(task, True)
            task.finished.set()

    def _body_to_world(self, forward: float, right: float) -> tuple[float, float]:
        c, s = math.cos(self._th), math.sin(self._th)
        return self._x + forward * c + right * s, self._y + forward * s - right * c

    def _collides(self, x: float, y: float) -> bool:
        for ax, ay, bx, by in self._all_segs:
            if _seg_dist(x, y, ax, ay, bx, by) < RADIUS:
                return True
        return any(math.hypot(x - p.x, y - p.y) < RADIUS + PERSON_RADIUS for p in self._people)

    def _docked(self) -> bool:
        return math.hypot(self._x - DOCK[0], self._y - DOCK[1]) <= DOCK_REACH

    def _update_battery(self) -> None:
        if self._docked():
            self._battery = min(100.0, self._battery + CHARGE_RATE * DT)
        else:
            drain = DRAIN_IDLE + DRAIN_PER_MS * self._speed + DRAIN_PER_TURN * abs(self._yaw_rate) / 100
            self._battery = max(0.0, self._battery - drain * DT)

    def _range(self) -> float | None:
        """Forward range from the front of the disc, to walls, furniture and people."""
        t, _ = _cast(self._x, self._y, np.array([self._th]), self._all_segs)
        best = float(t[0])
        dx, dy = math.cos(self._th), math.sin(self._th)
        for p in self._people:                   # ray against a circle
            wx, wy = p.x - self._x, p.y - self._y
            along = wx * dx + wy * dy
            off2 = wx * wx + wy * wy - along * along
            if along > 0 and off2 <= PERSON_RADIUS ** 2:
                best = min(best, along - math.sqrt(PERSON_RADIUS ** 2 - off2))
        best -= RADIUS
        if not math.isfinite(best) or best > RANGE_MAX:
            return None
        return max(0.0, round(best, 4))

    # ── Senses ────────────────────────────────────────────────────────────────────────

    def sensors(self) -> Sensors:
        with self._lock:
            dx, dy = self._x - self._x0, self._y - self._y0
            c, s = math.cos(self._th0), math.sin(self._th0)
            docked = self._docked()
            return Sensors(
                range_m=self._range(),
                battery_pct=round(self._battery, 2),
                charging=docked and self._battery < 100.0,
                full=self._battery >= 100.0,
                x=round(dx * c + dy * s, 4),
                y=round(-dx * s + dy * c, 4),
                heading_deg=round(_wrap(math.degrees(self._th - self._th0)), 3),
                odom_ok=True,
                speed=round(self._speed, 4),
                yaw_rate=round(self._yaw_rate, 3),
                tilt_deg=0.0,
                ts=time.time(),
            )

    def link(self) -> Link:
        with self._lock:
            up = self._link_up()
            frame = self._frame
        age = None if frame is None else max(0.0, time.time() - frame.ts)
        detail = self._camera_detail
        if not up:
            detail = "The link is down for a test."
        return Link(kind="sim", connected=up and self._running,
                    camera=up and age is not None and age < FRAME_STALE_S,
                    frame_age=None if age is None else round(age, 3), latency_ms=None, detail=detail)

    def _link_up(self) -> bool:
        return self._t >= self._link_down_until

    def frame(self) -> Frame | None:
        with self._lock:
            return self._frame

    def on_frame(self, callback: Callable[[Frame], None]) -> None:
        with self._lock:
            self._callbacks.append(callback)

    def push_frame(self, jpeg: bytes | None) -> None:
        """Show this picture instead of the camera until `push_frame(None)`."""
        with self._lock:
            self._pushed = jpeg
        if jpeg is not None and self._link_up():
            self._emit(jpeg)

    def dock_bearing(self) -> tuple[float, float]:
        """(distance_m, left_deg) from him to the dock, so a mission can drive him home."""
        with self._lock:
            dx, dy = DOCK[0] - self._x, DOCK[1] - self._y
            dist = math.hypot(dx, dy)
            if dist < 1e-6:
                return 0.0, 0.0
            return round(dist, 4), round(_wrap(math.degrees(math.atan2(dy, dx) - self._th)), 3)

    def visible_people(self) -> list[tuple[str, Box]]:
        """Whose face he can make out: in view, not behind a wall or furniture, and big enough
        to recognise. A face a dozen pixels tall across the room is in the picture, but no face
        model could say whose it is. Boxes are the face, as fractions of the frame."""
        return self._people_of(self._view())

    def _people_of(self, view: _View) -> list[tuple[str, Box]]:
        return [(s.label, self._box(s, "person")) for s in _project(view).sprites
                if s.kind == "person" and (s.y2 - s.y1) >= MIN_FACE * CAM_H]

    def people_in(self, jpeg: bytes | None) -> list[tuple[str, Box]] | None:
        """Who was in view when this drawn frame was made, or None for a frame he did not draw
        (a webcam, a still, an old frame). Faces and pictures then always agree: asking "who is
        in view now" about a frame from a second ago, mid-turn, names people who are not in it."""
        if not jpeg:
            return None
        with self._lock:
            return self._drawn.get(hash(jpeg))

    def visible_things(self) -> list[tuple[str, Box]]:
        """What is in view (things and furniture), nearest last, boxes as fractions."""
        return [(s.label, self._box(s, "thing")) for s in _project(self._view()).sprites if s.kind != "person"]

    @staticmethod
    def _box(s: _Sprite, kind: str) -> Box:
        return Box(label=s.label, x1=round(s.x1 / CAM_W, 4), y1=round(s.y1 / CAM_H, 4),
                   x2=round(s.x2 / CAM_W, 4), y2=round(s.y2 / CAM_H, 4), kind=kind)

    def _view(self) -> _View:
        with self._lock:
            return _View(self._x, self._y, self._th, self._walls, self._wall_colors, self._obst_segs,
                         self._obst_owner, list(self._obstacles), THINGS + [DOCK_THING], list(self._people))

    # ── Camera ────────────────────────────────────────────────────────────────────────

    def _open_camera(self) -> None:
        source = self.camera_source or "render"
        self._mode, self._camera_detail = "render", ""
        if source in ("render", "off"):
            self._mode = source
            return
        try:
            if source.startswith("still:"):
                img = Image.open(source[6:]).convert("RGB")
                img.thumbnail((960, 540))
                buf = io.BytesIO()
                img.save(buf, "JPEG", quality=85)
                self._still, self._mode = buf.getvalue(), "still"
                return
            import cv2

            if source.startswith("video:"):
                cap = cv2.VideoCapture(source[6:])
            elif source == "webcam":
                cap = cv2.VideoCapture(0)
            else:
                cap = None
            if cap is not None and cap.isOpened() and cap.read()[0]:
                fps = cap.get(cv2.CAP_PROP_FPS) or 0
                self._cap_skip = max(1, round(fps / CAMERA_FPS)) if source != "webcam" and fps < 120 else 1
                self._cap, self._mode = cap, "capture"
                return
            if cap is not None:
                cap.release()
        except Exception:  # noqa: BLE001 — any failure falls back to the drawn view
            pass
        self._camera_detail = f"Couldn't open the camera source {source!r}, so I'm showing the simulated view."

    def _capture(self) -> bytes | None:
        import cv2

        cap = self._cap
        for _ in range(self._cap_skip - 1):
            cap.grab()
        ok, img = cap.read()
        if not ok and self.camera_source.startswith("video:"):
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)    # loop the recording
            ok, img = cap.read()
        if not ok:
            cap.release()
            self._cap, self._mode = None, "render"
            self._camera_detail = "The camera source stopped, so I'm showing the simulated view."
            return None
        h, w = img.shape[:2]
        if w > 960:
            img = cv2.resize(img, (960, int(h * 960 / w)))
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None

    def _camera_loop(self) -> None:
        period = 1.0 / CAMERA_FPS
        while not self._closed.is_set():
            started = time.monotonic()
            try:
                jpeg = self._next_jpeg()
                if jpeg is not None and self._link_up():
                    self._emit(jpeg)
            except Exception:  # noqa: BLE001 — a bad frame must not end the camera
                pass
            self._closed.wait(max(0.005, period - (time.monotonic() - started)))

    def _next_jpeg(self) -> bytes | None:
        if self._pushed is not None:
            return self._pushed
        if self._mode == "still":
            return self._still
        if self._mode == "capture":
            jpeg = self._capture()
            if jpeg is not None:
                return jpeg
        if self._mode == "off":
            return None
        view = self._view()
        jpeg = _render(view)
        people = self._people_of(view)
        with self._lock:
            self._drawn[hash(jpeg)] = people
            while len(self._drawn) > DRAWN_KEPT:
                self._drawn.pop(next(iter(self._drawn)))
        return jpeg

    def _emit(self, jpeg: bytes) -> None:
        with self._lock:
            self._frame_id += 1
            frame = Frame(jpeg=jpeg, ts=time.time(), id=self._frame_id)
            self._frame = frame
            callbacks = list(self._callbacks)
        for cb in callbacks:
            try:
                cb(frame)
            except Exception:  # noqa: BLE001 — a broken listener must not stop the camera
                pass

    # ── Routes and patrol ─────────────────────────────────────────────────────────────

    def routes(self) -> list[Route]:
        with self._lock:
            return [Route(name=n, saved=r["saved"]) for n, r in self._routes.items()]

    def route_points(self, name: str) -> list[tuple[float, float]]:
        """The waypoints of a saved route, in world metres (for the map)."""
        with self._lock:
            r = self._routes.get(name)
            return list(r["points"]) if r else []

    def route_save(self, name: str) -> dict:
        name = (name or "").strip()
        if not name:
            return {"ok": False, "why": "A route needs a name."}
        with self._lock:
            points = _thin(self._since_save)
            length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
            if len(points) < 2 or length < 0.2:
                return {"ok": False, "why": "I haven't driven anywhere since the last save."}
            saved = datetime.now().strftime("%Y-%m-%d %H:%M")
            self._routes[name] = {"points": [(round(x, 3), round(y, 3)) for x, y in points], "saved": saved}
            self._since_save = [(self._x, self._y)]
        return {"ok": True, "name": name, "waypoints": len(points), "length_m": round(length, 2), "saved": saved}

    def patrol_start(self, name: str) -> dict:
        with self._lock:
            route = self._routes.get(name)
        if route is None:
            return {"ok": False, "why": f"There is no route called {name!r}."}
        if not self._running:
            return {"ok": False, "why": "The simulator isn't running."}
        if not self._link_up():
            return {"ok": False, "why": "The robot isn't answering."}
        self.patrol_stop()
        stop = threading.Event()
        with self._lock:
            self._patrol_stop = stop
            self._patrol = {"running": True, "name": name, "leg": 0, "legs": len(route["points"]), "why": ""}
        threading.Thread(target=self._patrol_run, args=(name, list(route["points"]), stop),
                         name="sim-patrol", daemon=True).start()
        return {"ok": True, "name": name}

    def patrol_stop(self) -> dict:
        with self._lock:
            was = self._patrol.get("running", False)
            self._patrol_stop.set()
            if was:
                self._end_task("halted")
                self._patrol = {**self._patrol, "running": False, "why": "stopped"}
        return {"ok": True, "was_running": was}

    def patrol_status(self) -> dict:
        with self._lock:
            return dict(self._patrol)

    def _patrol_run(self, name: str, points: list[tuple[float, float]], stop: threading.Event) -> None:
        why = "finished"
        for i, (px, py) in enumerate(points):
            if stop.is_set():
                why = "stopped"
                break
            with self._lock:
                self._patrol["leg"] = i + 1
                dx, dy = px - self._x, py - self._y
                dist = math.hypot(dx, dy)
                left = _wrap(math.degrees(math.atan2(dy, dx) - self._th)) if dist > 0.01 else 0.0
            if dist <= 0.01:
                continue
            if abs(left) > 0.05:
                result = self._turn(left)
                if not result["ok"]:
                    why = result.get("reason", "failed")
                    break
            if stop.is_set():
                why = "stopped"
                break
            result = self._move(dist, 0.0, PRECISE_SPEED)
            if not result["ok"]:
                why = result.get("reason", "failed")
                break
        with self._lock:
            if self._patrol_stop is stop:
                if stop.is_set() and why in ("halted", "interrupted"):
                    why = "stopped"
                self._patrol = {**self._patrol, "running": False, "why": why}

    # ── Controls for the Lab and the tests ────────────────────────────────────────────

    def place_obstacle(self, ahead_m: float) -> dict:
        """A 30 cm box with its near face `ahead_m` in front of him."""
        with self._lock:
            d = RADIUS + max(0.0, float(ahead_m)) + 0.15
            cx, cy = self._x + d * math.cos(self._th), self._y + d * math.sin(self._th)
            self._placed.append(Obstacle("box", cx - 0.15, cy - 0.15, cx + 0.15, cy + 0.15, 0.3, (176, 140, 96)))
            self._rebuild_geometry()
        return {"ok": True}

    def clear_obstacles(self) -> dict:
        with self._lock:
            self._placed.clear()
            self._rebuild_geometry()
        return {"ok": True}

    def add_person(self, name: str, x: float, y: float) -> dict:
        """Put someone in the world at (x, y) in world metres; the same name moves them."""
        with self._lock:
            self._people = [p for p in self._people if p.name != name] + [Person(name, float(x), float(y))]
        return {"ok": True}

    def remove_person(self, name: str) -> dict:
        with self._lock:
            self._people = [p for p in self._people if p.name != name]
        return {"ok": True}

    def drain(self, to_pct: float) -> dict:
        with self._lock:
            self._battery = max(0.0, min(100.0, float(to_pct)))
        return {"ok": True}

    def drop_link(self, seconds: float) -> dict:
        """The link reports down and frames stop for `seconds` of simulated time."""
        with self._lock:
            self._link_down_until = self._t + max(0.0, float(seconds))
        return {"ok": True}

    def set_room(self, name: str) -> dict:
        key = next((k for k in ROOM_SPOTS if name.lower() in (k.lower(), k.lower().removeprefix("the "))), None)
        if key is None:
            return {"ok": False, "why": f"There is no room called {name!r}."}
        self.halt()
        x, y, heading = ROOM_SPOTS[key]
        with self._lock:
            self._x, self._y, self._th = x, y, math.radians(heading)
            self._trail = [(x, y)]
            self._since_save = [(x, y)]
        return {"ok": True, "room": key}

    def reset(self) -> dict:
        self.halt()
        with self._lock:
            self._reset_world()       # a pushed picture stays: it is a camera control, not the world
        return {"ok": True}

    def world(self) -> dict:
        """Everything the map needs, in world metres (heading counter-clockwise from +x)."""
        with self._lock:
            room = next((n for n, (x1, y1, x2, y2) in ROOMS.items()
                         if x1 <= self._x <= x2 and y1 <= self._y <= y2), None)
            return {
                "rooms": [{"name": n, "x1": r[0], "y1": r[1], "x2": r[2], "y2": r[3]} for n, r in ROOMS.items()],
                "walls": [list(w[:4]) for w in WALLS],
                "obstacles": [{"label": o.label, "x1": round(o.x1, 3), "y1": round(o.y1, 3),
                               "x2": round(o.x2, 3), "y2": round(o.y2, 3), "height": o.height}
                              for o in self._obstacles],
                "dock": {"x": DOCK[0], "y": DOCK[1], "heading_deg": DOCK[2]},
                "things": [{"label": t.label, "x": t.x, "y": t.y} for t in THINGS],
                "people": [{"name": p.name, "x": p.x, "y": p.y} for p in self._people],
                "pose": {"x": round(self._x, 4), "y": round(self._y, 4),
                         "heading_deg": round(math.degrees(self._th), 2), "radius": RADIUS},
                "room": room,
                "trail": [[round(x, 3), round(y, 3)] for x, y in self._trail],
                "patrol": dict(self._patrol),
                "sim_time": round(self._t, 3),
            }

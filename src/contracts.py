"""The interfaces every part of Noir codes against. Change them here first.

Units and signs are fixed in this file so they cannot drift again: metres, seconds, degrees.
`forward` is positive ahead, `right` is positive to the robot's right, and a positive `left`
turn is counter-clockwise seen from above. Only `robot/scout.py` knows how those map onto the
Scout's raw twist axes; nothing else may think in raw axes.

Rules for every implementation:
- Nothing here raises for an ordinary failure (robot off, model slow, nothing found). Return a
  result that says so. A hiccup must never end a conversation or leave the wheels turning.
- Everything is called from threads. Guard your own state.
"""

from __future__ import annotations

import threading
from dataclasses import asdict, dataclass, field
from typing import Any, Callable, Literal, Protocol

# ── Limits carried over from the build that drove the real robot ───────────────────────────
MAX_LINEAR = 1.5        # m/s, forward and sideways (the old arbiter's limit)
MAX_TURN = 12.0         # the firmware's turn units (nominally rad/s; it saturates well below)
HOLD_S = 0.4            # a drive command lives this long unless renewed (0.1 s was jerky)
HOLD_MAX_S = 1.0        # nothing may ask for a longer hold
GEARS = {               # (linear m/s, turn units) for full stick deflection
    "fine": (0.22, 3.0),
    "cruise": (0.25, 4.0),
    "boost": (1.4, 10.0),
}
STOP_DISTANCE_M = 0.30  # default: no forward motion with something closer than this
STEP_M = 0.30           # precise moves run in steps no longer than this
PRECISE_SPEED = 0.25    # m/s for precise moves
PRECISE_TURN = 1.5      # turn units for the gyro-integrated turn

Source = Literal["you", "noir", "mission"]
Agency = Literal["never", "ask", "limits"]


class _Dictable:
    def to_dict(self) -> dict:
        return asdict(self)  # type: ignore[call-overload]


# ── Robot ──────────────────────────────────────────────────────────────────────────────────

@dataclass
class Sensors(_Dictable):
    range_m: float | None = None       # forward range; None = no reading (not "clear")
    battery_pct: float | None = None   # 0..100
    charging: bool = False
    full: bool = False
    x: float = 0.0                     # odometry, metres, from where he started
    y: float = 0.0
    heading_deg: float = 0.0           # 0 = heading at start, positive = turned left
    odom_ok: bool = False              # False until odometry is initialised
    speed: float = 0.0                 # m/s
    yaw_rate: float = 0.0              # deg/s, positive = turning left
    tilt_deg: float | None = None
    ts: float = 0.0


@dataclass
class Link(_Dictable):
    kind: str = "sim"                  # "sim" or "scout"
    connected: bool = False            # the robot answers
    camera: bool = False               # frames are arriving
    frame_age: float | None = None     # seconds since the last frame
    latency_ms: float | None = None
    detail: str = ""                   # one plain sentence when something is wrong


@dataclass
class Frame:
    jpeg: bytes
    ts: float
    id: int = 0


@dataclass
class Route(_Dictable):
    name: str
    saved: str = ""                    # when it was saved, as the robot reports it


class Robot(Protocol):
    """One body. `robot/sim.py` and `robot/scout.py` implement it."""

    kind: str

    def start(self) -> None: ...
    def close(self) -> None: ...

    def twist(self, forward: float, right: float, turn_left: float, hold_s: float = HOLD_S) -> bool:
        """Velocity command, held for `hold_s` unless renewed. forward/right in m/s, turn_left in
        turn units. Already limited by the caller (the arbiter); the body checks again."""
        ...

    def halt(self) -> None:
        """Cancel any hold and stop the wheels now. Also tries to end a firmware move."""
        ...

    def move_precise(self, forward_m: float, right_m: float, speed: float = PRECISE_SPEED) -> dict:
        """Blocking firmware move over a distance. Returns {"ok": bool, ...}."""
        ...

    def turn_precise(self, left_deg: float) -> dict:
        """Blocking turn by an angle. Returns {"ok", "mode", "achieved_deg"}."""
        ...

    def sensors(self) -> Sensors: ...
    def link(self) -> Link: ...
    def frame(self) -> Frame | None: ...
    def on_frame(self, callback: Callable[[Frame], None]) -> None:
        """Call `callback` for every new camera frame, on the body's own thread. Keep it quick."""
        ...

    # Patrol routes live on the robot: the app can list, start, stop and record them.
    def routes(self) -> list[Route]: ...
    def patrol_start(self, name: str) -> dict: ...
    def patrol_stop(self) -> dict: ...
    def patrol_status(self) -> dict:
        """{"running": bool, "name": str | None}"""
        ...

    def route_save(self, name: str) -> dict: ...


# ── Motion: the one thing allowed to move the wheels ──────────────────────────────────────

@dataclass
class MoveResult(_Dictable):
    ok: bool
    done: float = 0.0                  # metres or degrees actually covered
    asked: float = 0.0
    unit: str = "m"                    # "m" or "deg"
    reason: str = ""                   # "" | blocked | stopped | taken | cancelled | declined | not allowed | failed
    mode: str = ""                     # how it was done, e.g. "firmware", "gyro", "sim"


@dataclass
class MotionState(_Dictable):
    wheel: str | None = None           # who has the wheel now: you | noir | mission | None
    latched: bool = False              # Stop was pressed and not released
    blocked: bool = False              # something is inside the stop distance
    range_m: float | None = None
    gear: str = "cruise"
    agency: str = "ask"
    action: dict | None = None         # {"label", "source", "progress" 0..1, "done", "asked", "unit"}
    asking: dict | None = None         # {"id", "text"} while waiting for a yes to an agent move


class Motion(Protocol):
    """Priority is Stop, then you, then Noir, then a mission. Every rule lives behind this."""

    def drive(self, source: Source, forward: float, right: float, turn_left: float) -> bool:
        """Continuous command in -1..1 per axis, scaled by the current gear. Call it at least
        every 0.3 s while moving. False if this source may not drive right now."""
        ...

    def stop(self, latch: bool = True) -> None: ...
    def release(self) -> None: ...

    def move(self, source: Source, forward_m: float = 0.0, right_m: float = 0.0,
             label: str = "", cancel: threading.Event | None = None) -> MoveResult:
        """Blocking precise move, in steps, checked between steps."""
        ...

    def turn(self, source: Source, left_deg: float, label: str = "",
             cancel: threading.Event | None = None) -> MoveResult: ...

    def cancel(self) -> None:
        """End whatever precise move is running (Cancel in the UI)."""
        ...

    def answer(self, ask_id: str, allow: bool, always: bool = False) -> None:
        """Your reply to "Noir wants to move"."""
        ...

    def state(self) -> MotionState: ...


# ── Eyes, faces, memory ───────────────────────────────────────────────────────────────────

@dataclass
class Scene(_Dictable):
    caption: str = ""
    objects: list[str] = field(default_factory=list)
    people: int = 0
    hazard: str = "none"
    relations: list[list[str]] = field(default_factory=list)   # [thing, predicate, thing]


@dataclass
class Box(_Dictable):
    label: str
    x1: float                          # fractions of the frame, 0..1, origin top-left
    y1: float
    x2: float
    y2: float
    kind: str = "thing"                # "thing" or "person"
    score: float | None = None


@dataclass
class FaceSeen(_Dictable):
    name: str | None                   # None = a stranger
    score: float
    box: Box
    ts: float = 0.0


@dataclass
class Look:
    """One deliberate look: the frame, what is in it, and an answer if a question was asked."""

    frame_id: int
    ts: float
    jpeg: bytes
    scene: Scene
    answer: str | None = None
    took_ms: float = 0.0

    def to_dict(self) -> dict:
        return {"frame_id": self.frame_id, "ts": self.ts, "scene": self.scene.to_dict(),
                "answer": self.answer, "took_ms": self.took_ms}


class Eyes(Protocol):
    def look(self, question: str | None = None) -> Look | None:
        """Take a fresh frame now and report it. None if there is no picture."""
        ...

    def locate(self, names: list[str]) -> list[Box]: ...
    def faces(self) -> list[FaceSeen]:
        """Who is in view right now (recent, not stale)."""
        ...

    def latest(self) -> Look | None:
        """The last background look, however old."""
        ...


@dataclass
class Sighting(_Dictable):
    id: int
    ts: float
    kind: str                          # thing | person | event
    label: str
    caption: str = ""
    frame_id: int | None = None
    place: str = ""                    # plain words, e.g. "study floor"
    x: float | None = None
    y: float | None = None
    score: float | None = None         # match strength for a search hit


class Memory(Protocol):
    def last_seen(self, query: str, since: float | None = None) -> Sighting | None:
        """Latest sighting of the named subject or a recorded alias."""
        ...

    def recall(self, query: str, since: float | None = None, limit: int = 5) -> list[Sighting]:
        """Search what he has seen. Empty list = never seen; callers must say so, not guess."""
        ...

    def known_names(self) -> list[str]: ...
    def record_event(self, text: str, frame_id: int | None = None) -> Sighting: ...


# ── The model, as eyes and memory see it ──────────────────────────────────────────────────

class Model(Protocol):
    """Implemented by `brain.Brain`. Eyes, memory and the diary use only this."""

    def scene(self, jpeg: bytes, question: str | None = None) -> tuple[Scene, str | None]:
        """What is in the picture, and the answer if a question was asked. Never raises:
        an empty Scene and None on failure."""
        ...

    def locate(self, jpeg: bytes, names: list[str]) -> list[Box]: ...
    def embed_images(self, jpegs: list[bytes]) -> list[list[float]]: ...
    def embed_texts(self, texts: list[str]) -> list[list[float]]: ...

    def write(self, system: str, user: str, schema: dict | None = None,
              images: list[bytes] | None = None, max_tokens: int = 400) -> str:
        """One free-form or schema-constrained completion. "" on failure."""
        ...

    def background_ok(self) -> bool:
        """False while he is answering someone: background looks must wait their turn."""
        ...


# ── Voice and missions, as the rest of the app sees them ──────────────────────────────────

class Speaker(Protocol):
    def say(self, text: str, wait: bool = True) -> None:
        """Speak a line in his voice and show it as his. Used by missions."""
        ...


class Missions(Protocol):
    def start(self, name: str, **params: Any) -> dict:
        """follow | patrol | look_around | sentry | detective | hide_and_seek. {"ok", "why"}"""
        ...

    def stop(self, name: str | None = None) -> None: ...
    def state(self) -> dict:
        """{"running": [{"name", "since", "status", "params"}], "available": [...]}"""
        ...


# ── Events ────────────────────────────────────────────────────────────────────────────────

class Bus(Protocol):
    def publish(self, type: str, **data: Any) -> None:
        """Tell every listener (the browser, the log). Never blocks."""
        ...

    def subscribe(self, callback: Callable[[dict], None]) -> Callable[[], None]:
        """Returns a function that unsubscribes."""
        ...

"""Noir as one program: every module built, wired and started in the right order.

`build(settings)` makes the parts; `App.start()` sets them running without waiting on anything
slow (the robot's bridge, Ollama, a model file), so the server answers at once and Setup can say
plainly what is missing. `App.close()` stops the wheels before anything else.

The app also owns the small loops that belong to no single module: telemetry five times a
second, the pose for the trail once a second, the low-battery check, and a short greeting when
the eyes say someone he knows has come back.
"""

from __future__ import annotations

import logging
import math
import threading
import time
import tomllib
from pathlib import Path
from typing import Any

import httpx

from src import memory as memory_mod
from src.audio import vad
from src.brain import Brain
from src.contracts import Link, Sensors
from src.core import Core
from src.eyes import Eyes
from src.events import EventBus
from src.faces import SFACE, WANTED_REFS, YUNET, Faces, SimFaces
from src.memory import Store
from src.missions import Manager
from src.motion import Arbiter
from src.settings import ROOT, Settings

log = logging.getLogger("app")

TELEMETRY_EVERY_S = 0.2
POSE_EVERY_TICKS = 5            # log_pose, the battery check and greetings: once a second
GREET_AGAIN_S = 600.0           # one greeting per person per ten minutes
GREET_PENDING_S = 60.0          # a greeting that waited this long for a quiet moment is dropped
TURN_CHECK_DEG = 30.0
MODEL_LIST_TIMEOUT_S = 2.0


def _version() -> str:
    try:
        return tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]["version"]
    except (OSError, KeyError, tomllib.TOMLDecodeError):
        return ""


def _row(key: str, title: str, state: str, detail: str, reading: str = "",
         actions: list[tuple[str, str]] | None = None) -> dict:
    """One Setup check, in the shape docs/API.md gives."""
    return {"key": key, "title": title, "state": state, "detail": detail, "reading": reading,
            "actions": [{"id": a, "label": label} for a, label in (actions or [])]}


def sim_places() -> list[dict]:
    """The simulator's rooms as named zones in odometry metres (where he started, x ahead, y
    to his left), which is what `Store.set_places` and every pose use."""
    from src.robot import sim as sim_mod

    x0, y0, th0 = sim_mod.DOCK
    c, s = math.cos(math.radians(th0)), math.sin(math.radians(th0))
    zones = []
    for name, (x1, y1, x2, y2) in sim_mod.ROOMS.items():
        pts = [((wx - x0) * c + (wy - y0) * s, -(wx - x0) * s + (wy - y0) * c)
               for wx, wy in ((x1, y1), (x1, y2), (x2, y1), (x2, y2))]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        zones.append({"name": name.lower().removeprefix("the ").strip(),
                      "x1": round(min(xs), 3), "y1": round(min(ys), 3),
                      "x2": round(max(xs), 3), "y2": round(max(ys), 3)})
    return zones


class _BackgroundGate:
    """The model as the eyes see it: background looks also wait while the model is not loaded,
    so a stopped Ollama is not asked for a picture every second. Deliberate looks still try."""

    def __init__(self, brain: Brain) -> None:
        self._brain = brain

    def __getattr__(self, name: str) -> Any:
        return getattr(self._brain, name)

    def background_ok(self) -> bool:
        return bool(self._brain.ready) and self._brain.background_ok()


class App:
    """The assembled parts. Build it with `build()`."""

    def __init__(self, *, settings: Settings, bus: EventBus, robot: Any, motion: Arbiter, brain: Brain,
                 store: Store, faces: Any, eyes: Eyes, missions: Manager, core: Core, data_dir: Path) -> None:
        self.settings, self.bus, self.robot, self.motion = settings, bus, robot, motion
        self.brain, self.store, self.faces, self.eyes = brain, store, faces, eyes
        self.missions, self.core, self.data_dir = missions, core, data_dir
        self.kind = getattr(robot, "kind", "sim")
        self.version = _version()
        self.warming = False
        self.clock = time.time          # for the greeting's ten minutes; tests move it
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._started = False
        self._closed = False
        self._greet_lock = threading.Lock()
        self._greet_pending: dict[int, tuple[str, float]] = {}
        self._greeted: dict[int, float] = {}
        self._turn_sources: dict[str, str] = {}
        self._unsubscribe = bus.subscribe(self._on_event)

    # ── Lifecycle ─────────────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Start everything. Never waits on the robot, Ollama or a model file."""
        if self._started:
            return
        self._started = True
        if self.kind == "sim":
            self._safe(self.robot.start)
        else:
            # The Scout's start waits for its bridge; Setup shows the link while it does.
            self._spawn(self.robot.start, "robot-start")
        self.motion.start()
        self.eyes.start()
        if hasattr(self.faces, "enrol_folder") and not isinstance(self.faces, SimFaces):
            self._spawn(lambda: self.faces.enrol_folder(ROOT / "faces"), "faces-enrol")
        self._spawn(self._telemetry_loop, "telemetry")
        self.warm()

    def warm(self) -> None:
        """Load the model on a background thread; Setup reads `warming` meanwhile."""
        if self.warming:
            return
        self.warming = True

        def run() -> None:
            try:
                self.core.warm()
            except Exception as e:  # noqa: BLE001 — a failed warm-up is a Setup row, not a crash
                log.warning("warm-up failed: %s", e)
            finally:
                self.warming = False
                self.publish_setup()

        self._spawn(run, "warm-up")

    def close(self) -> None:
        """The wheels first, then everything else."""
        if self._closed:
            return
        self._closed = True
        self._safe(lambda: self.motion.stop(latch=True))
        self._safe(self.robot.halt)
        self._stop.set()
        self._safe(self.missions.stop)
        self._safe(self.core.close)
        self._safe(self.eyes.close)
        self._safe(self.motion.close)
        self._safe(self._unsubscribe)
        for t in self._threads:
            if t.name == "telemetry":
                t.join(timeout=1.0)
        self._safe(self.robot.close)
        self._safe(self.store.close)

    def _spawn(self, target, name: str) -> None:
        t = threading.Thread(target=target, name=name, daemon=True)
        t.start()
        self._threads.append(t)

    @staticmethod
    def _safe(fn, *args) -> Any:
        try:
            return fn(*args)
        except Exception as e:  # noqa: BLE001 — closing must reach every part
            log.warning("%s failed: %s", getattr(fn, "__name__", "call"), e)
            return None

    # ── Reading the body ──────────────────────────────────────────────────────────────

    def sensors(self) -> Sensors:
        s = self._safe(self.robot.sensors)
        return s if isinstance(s, Sensors) else Sensors()

    def link(self) -> Link:
        lk = self._safe(self.robot.link)
        return lk if isinstance(lk, Link) else Link(kind=self.kind, detail="The robot is not answering.")

    def state(self) -> dict:
        """GET /api/state"""
        return {"robot": self.kind, "link": self.link().to_dict(), "sensors": self.sensors().to_dict(),
                "motion": self.motion.state().to_dict(), "voice": self.core.voice_state,
                "missions": self.missions.state(), "faces": [f.to_dict() for f in self.eyes.recent_faces()],
                "model": {"name": self.brain.model, "ready": bool(self.brain.ready)},
                "settings": self.settings_dict(), "version": self.version}

    def settings_dict(self) -> dict:
        from src.settings import VOICES

        return {**self.settings.to_dict(), "voices": list(VOICES)}

    def apply_settings(self, patch: dict) -> list[str]:
        """Validate, save and apply a patch everywhere it matters. Returns the names changed."""
        changed = self.core.apply_settings(patch)
        if "face_threshold" in changed and hasattr(self.faces, "threshold"):
            self.faces.threshold = float(self.settings.face_threshold)
        if {"turn_sign", "roll_sign", "turn_checked"} & set(changed):
            self._apply_signs()
        if changed:
            self.motion.poll()       # gear, agency and stop distance show at once
        return changed

    def _apply_signs(self) -> None:
        s = self.settings
        for attr, value in (("turn_sign", float(s.turn_sign)), ("roll_sign", float(s.roll_sign)),
                            ("turn_checked", bool(s.turn_checked))):
            if hasattr(self.robot, attr):
                setattr(self.robot, attr, value)

    # ── People ────────────────────────────────────────────────────────────────────────

    def introduce(self, name: str) -> dict:
        """Store the face in view under `name` (the Core's and the People screen's hook)."""
        frame = self.eyes.fresh_frame()
        if frame is None:
            return {"ok": False, "person": None, "captured": 0, "wanted": WANTED_REFS,
                    "why": "I need a fresh camera picture to learn a face."}
        out = self._safe(self.faces.introduce, name, frame.jpeg)
        if not isinstance(out, dict):
            return {"ok": False, "person": None, "captured": 0, "wanted": 0,
                    "why": "I couldn't store that face."}
        # Someone he has just been introduced to hasn't "come back": no greeting for a while.
        pid = (out.get("person") or {}).get("id") if out.get("ok") else None
        if pid is not None:
            with self._greet_lock:
                self._greeted[pid] = self.clock()
                self._greet_pending.pop(pid, None)
        return out

    # ── Loops ─────────────────────────────────────────────────────────────────────────

    def _telemetry_loop(self) -> None:
        tick = 0
        while not self._stop.wait(TELEMETRY_EVERY_S):
            tick += 1
            try:
                self.telemetry_tick(slow=tick % POSE_EVERY_TICKS == 0)
            except Exception as e:  # noqa: BLE001 — a bad reading must not end telemetry
                log.warning("telemetry: %s", e)

    def telemetry_tick(self, slow: bool = True) -> None:
        s = self.sensors()
        self.bus.publish("telemetry", sensors=s.to_dict(), link=self.link().to_dict())
        if not slow:
            return
        self._safe(self.store.log_pose, s)
        if s.battery_pct is not None:
            self._safe(self.missions.check_battery, s)
        self.greet_tick()

    def _on_event(self, event: dict) -> None:
        kind = event.get("type")
        if kind == "notice" and event.get("kind") == "arrival" and self.settings.greet:
            pid, name = event.get("person_id"), event.get("name")
            if pid is not None and name:
                with self._greet_lock:
                    self._greet_pending[pid] = (str(name), self.clock())
        elif kind == "turn.start":
            # A conversation for the day's numbers: something said or typed to him, not his own
            # lines (missions, timers, greetings).
            if event.get("source") in ("voice", "typed") and event.get("text"):
                self._safe(self.store.count_turn, event.get("ts"))

    def greet_tick(self, now: float | None = None) -> str | None:
        """Say hello to one person who came back, if he is free. Returns who was greeted."""
        now = self.clock() if now is None else now
        if not self.settings.greet:
            with self._greet_lock:
                self._greet_pending.clear()
            return None
        busy = not self.brain.background_ok() or self.core.voice_state.get("state") != "idle"
        with self._greet_lock:
            for pid, (_, at) in list(self._greet_pending.items()):
                if now - at > GREET_PENDING_S:
                    del self._greet_pending[pid]
            if busy or not self._greet_pending:
                return None
            pid, (name, _) = next(iter(self._greet_pending.items()))
            del self._greet_pending[pid]
            if now - self._greeted.get(pid, -math.inf) < GREET_AGAIN_S:
                return None
            self._greeted[pid] = now
        self.core.say(f"Welcome back, {name}.", wait=False)
        return name

    # ── Setup ─────────────────────────────────────────────────────────────────────────

    def _ollama_models(self) -> set[str] | None:
        """Names Ollama has pulled, or None when Ollama is not answering. Short timeout: Setup
        must answer even when Ollama is hung."""
        try:
            r = httpx.get(f"{self.brain.host}/api/tags", timeout=MODEL_LIST_TIMEOUT_S)
            r.raise_for_status()
            return {m.get("name") or m.get("model") for m in r.json().get("models", [])}
        except Exception:  # noqa: BLE001
            return None

    @staticmethod
    def _pulled(name: str, names: set[str]) -> bool:
        return name in names or f"{name}:latest" in names

    def computer_checks(self) -> list[dict]:
        model, embed = self.brain.model, self.brain.embed_model
        names = self._ollama_models()
        retry = [("retry", "Try again")]
        rows = []
        if names is None:
            rows.append(_row("model", "Reply model", "attention",
                             "Ollama isn't running. Start it with: ollama serve", model, retry))
            rows.append(_row("embed", "Memory search", "attention",
                             "Ollama isn't running, so I can't search my memory.", embed, retry))
        else:
            if not self._pulled(model, names):
                rows.append(_row("model", "Reply model", "attention",
                                 f"{model} isn't downloaded. Run: ollama pull {model}", model, retry))
            elif self.brain.ready:
                rows.append(_row("model", "Reply model", "ready", f"{model} is loaded.", model))
            elif self.warming:
                rows.append(_row("model", "Reply model", "waiting", f"Loading {model}.", model))
            else:
                rows.append(_row("model", "Reply model", "attention",
                                 f"{model} didn't load. Try again.", model, retry))
            if self._pulled(embed, names):
                rows.append(_row("embed", "Memory search", "ready", f"{embed} is ready.", embed))
            else:
                rows.append(_row("embed", "Memory search", "attention",
                                 f"{embed} isn't downloaded. Run: ollama pull {embed}", embed, retry))
        ok, why = vad.status()
        rows.append(_row("vad", "Voice detection", "ready" if ok else "attention",
                         "Hands-free listening is on." if ok else
                         (why or "The voice detection model is missing. Run: uv run python scripts/fetch_models.py")))
        models = ROOT / "models"
        have_faces = (models / YUNET).exists() and (models / SFACE).exists()
        if have_faces and getattr(self.faces, "ready", True) is False:
            rows.append(_row("faces", "Face recognition", "attention",
                             getattr(self.faces, "why", "") or "The face models would not load."))
        elif have_faces:
            rows.append(_row("faces", "Face recognition", "ready", "The face models are in place."))
        else:
            rows.append(_row("faces", "Face recognition", "attention",
                             "The face models are missing, so I can't recognise anyone. "
                             "Run: uv run python scripts/fetch_face_models.py"))
        return rows

    def robot_checks(self) -> list[dict]:
        if self.kind == "sim":
            return [_row("sim", "Simulator", "ready",
                         "The simulator is running. Nothing real will move.", "simulator")]
        try:
            rows = self.robot.checks(self.settings.turn_checked)
        except Exception as e:  # noqa: BLE001
            rows = [{"key": "bridge", "title": "Bridge", "state": "attention", "detail": f"Could not check: {e}"}]
        out = []
        for r in rows:
            actions = []
            if r.get("state") == "attention":
                if r.get("key") == "turning":
                    actions = [("turn_check", "Turn him a little")]
                elif r.get("key") in ("bridge", "robot_io"):
                    actions = [("reconnect", "Restart the bridge")]
                else:
                    actions = [("retry", "Try again")]
            out.append(_row(r.get("key", ""), r.get("title", ""), r.get("state", "attention"),
                            r.get("detail", ""), r.get("reading", ""), actions))
        return out

    def setup(self) -> dict:
        """GET /api/setup"""
        computer, robot = self.computer_checks(), self.robot_checks()
        return {"computer": computer, "robot": robot,
                "ready": all(r["state"] == "ready" for r in computer + robot)}

    def publish_setup(self) -> None:
        """Tell the browser the checks changed. Off the caller's thread: the Scout's checks can
        take a few seconds."""
        def run() -> None:
            try:
                self.bus.publish("setup", checks=self.setup())
            except Exception as e:  # noqa: BLE001
                log.warning("setup check failed: %s", e)

        threading.Thread(target=run, name="setup-check", daemon=True).start()

    def reconnect(self) -> dict:
        if not hasattr(self.robot, "reconnect"):
            return {"ok": True, "why": ""}
        self._spawn(lambda: (self._safe(self.robot.reconnect), self.publish_setup()), "reconnect")
        return {"ok": True, "why": ""}

    def speaker_test(self) -> dict:
        if not self.core.voice.connected:
            return {"ok": False, "why": "No speaker is connected. Open the app in a browser and allow sound."}
        self.core.say("This is my voice.", wait=False)
        return {"ok": True, "why": ""}

    def turn_check(self) -> dict:
        """A small turn to the left, through the arbiter as you, so you can say which way he went."""
        res = self.motion.turn("you", TURN_CHECK_DEG, label="Turning a little to the left")
        out = res.to_dict()
        if not res.ok:
            out["why"] = {"stopped": "Stop is on. Release it first.",
                          "blocked": "Something is in the way.",
                          "taken": "Someone else took the wheel.",
                          "cancelled": "The turn was cancelled."}.get(res.reason, "He didn't turn.")
        return out

    def turn_answer(self, went: str) -> dict:
        """He was told to turn left. If he went right, every turn sign flips."""
        patch: dict = {"turn_checked": True}
        if went == "right":
            patch["turn_sign"] = -int(self.settings.turn_sign)
            patch["roll_sign"] = -int(self.settings.roll_sign)
        self.settings.update(patch)
        self._apply_signs()
        self.publish_setup()
        return {"ok": True, "turn_sign": self.settings.turn_sign, "roll_sign": self.settings.roll_sign,
                "turn_checked": self.settings.turn_checked}


def build(settings: Settings, robot_kind: str | None = None, *, brain: Brain | None = None,
          data_dir: Path | None = None, time_scale: float = 1.0, robot: Any = None) -> App:
    """Make every part and wire them together. Nothing here waits on the robot or the model.

    `brain`, `data_dir`, `time_scale` and `robot` are for tests: a scripted model, a temp folder,
    a fast simulator or a stand-in body.
    """
    kind = robot_kind or settings.robot
    data_dir = Path(data_dir) if data_dir is not None else ROOT / "data"
    bus = EventBus()

    if robot is None:
        if kind == "scout":
            from src.robot.scout import ScoutRobot

            robot = ScoutRobot(settings.ros_master_uri, settings.ros_ip, turn_sign=settings.turn_sign,
                               roll_sign=settings.roll_sign, turn_checked=settings.turn_checked)
        else:
            from src.robot.sim import SimRobot

            robot = SimRobot(camera=settings.camera, time_scale=time_scale)
    kind = getattr(robot, "kind", kind)

    # The settings object itself is the arbiter's limits: top speed, stop distance, agency and
    # gear are read on every command, so a change applies at once.
    motion = Arbiter(robot, bus, limits=settings)
    brain = brain or Brain()

    # The simulator has its own memory file: a simulator session never mixes with the robot's.
    rel = memory_mod.SIM_PATH if kind == "sim" else memory_mod.DEFAULT_PATH
    store = Store(data_dir / Path(rel).relative_to("data"), bus=bus)
    store.set_model(brain)
    if kind == "sim":
        store.set_places(sim_places())

    if kind == "sim" and hasattr(robot, "visible_people"):
        faces: Any = SimFaces(robot, store, threshold=settings.face_threshold)
    else:
        faces = Faces(store, threshold=settings.face_threshold, models_dir=ROOT / "models",
                      faces_dir=ROOT / "faces", enrol=False)

    eyes = Eyes(robot, _BackgroundGate(brain), store, faces, bus)
    missions = Manager(robot, motion, eyes, store, None, bus, settings=settings)
    holder: dict = {}
    core = Core(robot, motion, eyes, store, missions, bus, settings,
                introduce=lambda name: holder["app"].introduce(name), brain=brain, data_dir=data_dir)
    missions.speaker = core
    app = App(settings=settings, bus=bus, robot=robot, motion=motion, brain=brain, store=store, faces=faces,
              eyes=eyes, missions=missions, core=core, data_dir=data_dir)
    holder["app"] = app
    return app

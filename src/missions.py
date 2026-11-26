"""Missions: follow, patrol, look around, go home, sentry, detective, hide and seek.

Each one runs on its own thread and moves him only through the arbiter, as source "mission",
so every rule there still holds: Stop ends it at once, your hands on the wheel come first, the
stop distance keeps him off the walls. One mission that moves him runs at a time; starting
another stops the first. Sentry only watches, so it may stay armed beside the others.

The numbers that drove the real robot are kept as they were (follow: 5 Hz, yaw gain 1.6,
forward gain 1.4, a face 20% of the frame high, give up on a face after 2.5 s, search by
turning three ticks and pausing two). Unlike the old follow, it also stops by itself.

Time comes from `clock` and `sleep`, so tests can run a mission's minutes in moments.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

from .contracts import HOLD_S, Look
from .memory import a_label, normalise_label

log = logging.getLogger("missions")

# Follow, as tuned on the real robot
FOLLOW_HZ = 5.0
FOLLOW_YAW_GAIN = 1.6
FOLLOW_YAW_MAX = 1.5            # turn units
FOLLOW_FWD_GAIN = 1.4
FOLLOW_FWD_MAX = 0.4            # m/s (the arbiter keeps a mission at cruise, 0.25)
FOLLOW_FACE_TARGET = 0.20       # face height as a fraction of the frame, at 0.8 m
FOLLOW_DISTANCE_M = 0.8
FOLLOW_FACE_STALE_S = 2.5
FOLLOW_SEARCH_TURN = 1.5        # turn units while searching
FOLLOW_SEARCH_TURN_TICKS = 3
FOLLOW_SEARCH_PAUSE_TICKS = 2
FOLLOW_GIVE_UP_S = 60.0         # searching this long without finding them ends follow

PATROL_TICK_S = 1.0
LOOK_EVERY_M = 2.0              # a patrol looks every few metres...
LOOK_EVERY_S = 15.0             # ...or every few seconds when he is slow
HOME_REACH_M = 0.15
HOME_BACK_IN_M = 0.6            # closer than this he turns round and reverses onto the dock
HOME_STEP_M = 1.5
LOW_BATTERY_PCT = 12.0
SENTRY_TICK_S = 5.0
SENTRY_LOOK_EVERY_S = 30.0
SENTRY_STRANGER_AGAIN_S = 300.0
SEEK_TURN_DEG = 45.0
SEEK_STEP_M = 0.5
SEEK_GIVE_UP_S = 180.0
JOIN_S = 3.0                    # how long stop() waits for a mission's thread (real seconds)

MOVING = ("follow", "patrol", "look_around", "go_home", "detective", "hide_and_seek")

CATALOGUE: dict[str, dict] = {
    "follow": {"title": "Follow", "about": "Keeps a person in view and at a steady distance.",
               "new": False, "params": {"person": None, "distance_m": FOLLOW_DISTANCE_M}},
    "patrol": {"title": "Patrol", "about": "Drives a saved route and notes what he sees on the way.",
               "new": False, "params": {"route": None}},
    "look_around": {"title": "Look around", "about": "Turns a full circle, looks at each step and sums it up.",
                    "new": False, "params": {"frames": 8}},
    "go_home": {"title": "Go home", "about": "Drives back to the dock.", "new": False, "params": {}},
    "sentry": {"title": "Sentry", "about": "Keeps watch when nobody he knows is around and tells you "
                                           "what changed.",
               "new": True, "params": {"after_min": 20, "send_to": "phone"}},
    "detective": {"title": "Detective", "about": "A patrol where he says what he sees out loud and writes "
                                                 "it in the Casebook.",
                  "new": True, "params": {"route": None}},
    "hide_and_seek": {"title": "Hide and seek", "about": "Counts, then searches the room until he finds you.",
                      "new": True, "params": {"count": 30}},
}


@dataclass
class _Run:
    name: str
    params: dict
    since: float
    status: str = "Starting"
    stop: threading.Event = field(default_factory=threading.Event)
    thread: threading.Thread | None = None
    notes: list[dict] = field(default_factory=list)
    why: str = ""

    def row(self) -> dict:
        return {"name": self.name, "since": self.since, "status": self.status, "params": dict(self.params)}


class Manager:
    """Implements `contracts.Missions`.

    `speaker` may be None until the brain is attached (`manager.speaker = core`); a line he
    cannot say is shown as a notice instead. `settings` may carry `notify_url` for sentry.
    """

    def __init__(self, robot: Any, motion: Any, eyes: Any, memory: Any, speaker: Any, bus: Any,
                 settings: Any = None, clock: Callable[[], float] = time.time,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self.robot, self.motion, self.eyes, self.memory = robot, motion, eyes, memory
        self.speaker, self.bus, self.settings = speaker, bus, settings
        self.clock, self.sleep = clock, sleep
        self._lock = threading.RLock()
        self._runs: dict[str, _Run] = {}
        self._last_run: dict | None = None
        self._low_fired = False

    # ── The contract ──────────────────────────────────────────────────────────────────

    def start(self, name: str, **params: Any) -> dict:
        name = str(name or "").strip().lower().replace(" ", "_").replace("-", "_")
        if name not in CATALOGUE:
            return {"ok": False, "why": f"I don't know a mission called {name.replace('_', ' ')!r}."}
        if self._latched():
            return {"ok": False, "why": "Stop is on. Release it first."}
        clean, why = self._check(name, params)
        if why:
            return {"ok": False, "why": why}
        if name in MOVING:
            for other in [r.name for r in self._running() if r.name in MOVING]:
                self.stop(other)
        else:
            self.stop(name)
        run = _Run(name=name, params=clean, since=self.clock())
        with self._lock:
            self._runs[name] = run
        run.thread = threading.Thread(target=self._main, args=(run,), name=f"mission-{name}", daemon=True)
        run.thread.start()
        self._publish()
        return {"ok": True, "why": ""}

    def stop(self, name: str | None = None) -> None:
        runs = [r for r in self._running() if name is None or r.name == name]
        for run in runs:
            run.stop.set()
            if run.name in ("patrol", "detective"):
                self._call(self.robot.patrol_stop)
        if runs:
            action = self._call(lambda: self.motion.state().action) or {}
            if action.get("source") == "mission":
                self._call(self.motion.cancel)
        for run in runs:
            if run.thread is not None and run.thread is not threading.current_thread():
                run.thread.join(JOIN_S)

    def state(self) -> dict:
        routes = [r.to_dict() if hasattr(r, "to_dict") else dict(r) for r in self._routes()]
        available = []
        for name, info in CATALOGUE.items():
            params = dict(info["params"])
            if "route" in params:
                params["route"] = routes[0]["name"] if routes else None
            available.append({"name": name, "title": info["title"], "about": info["about"],
                              "new": info["new"], "params": params})
        with self._lock:
            running = [r.row() for r in self._runs.values()]
            last = dict(self._last_run) if self._last_run else None
        return {"running": running, "available": available, "routes": routes, "last_run": last}

    # ── Battery: the app's telemetry loop calls this ──────────────────────────────────

    def check_battery(self, sensors: Any) -> bool:
        """Start go_home once per discharge when the battery reads 12% or less off the dock.
        True if it started now."""
        pct = getattr(sensors, "battery_pct", None)
        if getattr(sensors, "charging", False):
            self._low_fired = False
            return False
        if pct is None or pct > LOW_BATTERY_PCT or self._low_fired:
            return False
        self._low_fired = True
        result = self.start("go_home")
        message = "I'm going home." if result["ok"] else result["why"]
        self._say(f"Low battery. {message}", wait=False)
        return bool(result["ok"])

    # ── Running ───────────────────────────────────────────────────────────────────────

    def _check(self, name: str, params: dict) -> tuple[dict, str]:
        """Defaults filled in and values checked. (params, "") or ({}, why)."""
        p = dict(CATALOGUE[name]["params"])
        p.update({k: v for k, v in params.items() if k in p and v is not None})
        try:
            if name == "follow":
                person = p.get("person")
                if person:
                    known = {n.lower(): n for n in self._call(self.memory.known_names) or []}
                    if str(person).strip().lower() not in known:
                        return {}, f"I don't know anyone called {person}. Introduce us first."
                    p["person"] = known[str(person).strip().lower()]
                p["distance_m"] = min(3.0, max(0.3, _num(p["distance_m"])))
            elif name in ("patrol", "detective"):
                names = [r.name for r in self._routes()]
                route = p.get("route") or (names[0] if names else None)
                if not route:
                    return {}, "There are no saved routes yet."
                match = next((n for n in names if n.lower() == str(route).strip().lower()), None)
                if match is None:
                    return {}, f"There's no route called {route}."
                p["route"] = match
            elif name == "look_around":
                p["frames"] = int(min(36, max(2, _num(p["frames"]))))
            elif name == "go_home":
                if not callable(getattr(self.robot, "dock_bearing", None)):
                    return {}, "I can't find the dock on this robot yet."
            elif name == "sentry":
                p["after_min"] = max(0.0, _num(p["after_min"]))
                p["send_to"] = str(p.get("send_to") or "phone")
            elif name == "hide_and_seek":
                p["count"] = int(min(300, max(3, _num(p["count"]))))
        except (TypeError, ValueError):
            return {}, "One of those settings isn't a number I can use."
        return p, ""

    def _main(self, run: _Run) -> None:
        body = getattr(self, f"_{run.name}")
        try:
            why = body(run) or "Done"
        except Exception as e:  # noqa: BLE001 — a mission must never take the app down
            log.exception("mission %s failed", run.name)
            why = f"It stopped on an error: {e}"
        run.why = why
        with self._lock:
            if self._runs.get(run.name) is run:
                del self._runs[run.name]
        self._publish(ended={"name": run.name, "why": why})

    def _running(self) -> list[_Run]:
        with self._lock:
            return list(self._runs.values())

    def _set(self, run: _Run, status: str) -> None:
        if run.status != status:
            run.status = status
            self._publish()

    def _publish(self, **extra: Any) -> None:
        if self.bus is None:
            return
        try:
            self.bus.publish("mission", state=self.state(), **extra)
        except Exception:  # noqa: BLE001
            pass

    def _over(self, run: _Run) -> bool:
        return run.stop.is_set() or self._latched()

    def _latched(self) -> bool:
        st = self._call(self.motion.state)
        return bool(getattr(st, "latched", False))

    def _wheel(self) -> str | None:
        st = self._call(self.motion.state)
        return getattr(st, "wheel", None)

    def _wait(self, run: _Run, seconds: float) -> bool:
        """Wait, checking for Stop and stop(). False if the mission should end."""
        end = self.clock() + seconds
        while True:
            if self._over(run):
                return False
            left = end - self.clock()
            if left <= 0:
                return True
            self.sleep(min(0.1, left))

    @staticmethod
    def _call(fn: Callable, *args: Any) -> Any:
        try:
            return fn(*args)
        except Exception:  # noqa: BLE001
            return None

    def _routes(self) -> list:
        return list(self._call(self.robot.routes) or [])

    def _sensors(self) -> Any:
        return self._call(self.robot.sensors)

    def _say(self, text: str, wait: bool = True) -> None:
        speaker = self.speaker
        if speaker is not None:
            try:
                speaker.say(text, wait=wait)
                return
            except Exception:  # noqa: BLE001
                log.warning("could not say a mission line", exc_info=True)
        if self.bus is not None:
            self.bus.publish("notice", level="info", text=text)

    def _faces(self) -> list:
        return list(self._call(self.eyes.faces) or [])

    def _look(self, run: _Run) -> Look | None:
        """Look, and keep a note of it with where he was."""
        look = self._call(self.eyes.look)
        if look is None:
            return None
        text = _note_text(look)
        if text:
            s = self._sensors()
            x = round(float(s.x), 3) if s is not None and s.odom_ok else None
            y = round(float(s.y), 3) if s is not None and s.odom_ok else None
            place = (self._call(self.memory.place_at, x, y) or "") if hasattr(self.memory, "place_at") else ""
            run.notes.append({"n": len(run.notes) + 1, "x": x, "y": y, "ts": look.ts, "place": place,
                              "text": text, "frame_id": look.frame_id})
            self._publish()
        return look

    def _log_pose(self) -> None:
        s = self._sensors()
        if s is not None and hasattr(self.memory, "log_pose"):
            self._call(lambda: self.memory.log_pose(s, ts=self.clock()))

    def _keep_run(self, run: _Run, route: str | None = None) -> None:
        end = self.clock()
        trail = self._call(lambda: self.memory.trail(run.since, end)) or []
        dist = self._call(lambda: self.memory.trail_distance(run.since, end)) or 0.0
        with self._lock:
            self._last_run = {"name": run.name, "route": route, "ts": run.since, "distance_m": dist,
                              "seconds": round(end - run.since, 1), "trail": trail, "notes": list(run.notes)}

    def _taken(self) -> bool:
        return self._wheel() == "you"

    # ── follow ────────────────────────────────────────────────────────────────────────

    def _follow(self, run: _Run) -> str:
        person = run.params.get("person")
        who = person or "you"
        target = FOLLOW_FACE_TARGET * FOLLOW_DISTANCE_M / run.params["distance_m"]
        tick = 1.0 / FOLLOW_HZ
        last_seen = self.clock()
        last_side = 1.0                 # +1: last seen on his left, so search turning left
        search_tick = 0
        self._set(run, f"Following {who}")
        while self._wait(run, tick):
            now = self.clock()
            face = _pick_face(self._faces(), person)
            if face is not None:
                last_seen, search_tick = now, 0
                b = face.box
                err_x = ((b.x1 + b.x2) / 2 - 0.5) / 0.5          # positive: right of centre
                height = b.y2 - b.y1
                yaw = _clamp(-FOLLOW_YAW_GAIN * err_x, FOLLOW_YAW_MAX)
                fwd = _clamp(FOLLOW_FWD_GAIN * (target - height), FOLLOW_FWD_MAX)
                last_side = 1.0 if err_x < 0 else -1.0
                self.motion.drive_raw("mission", fwd, 0.0, yaw, HOLD_S)
                self._set(run, f"Following {who}")
                continue
            lost_for = now - last_seen
            if lost_for < FOLLOW_FACE_STALE_S:
                continue                # hold still: the wheels stop by themselves
            if lost_for >= FOLLOW_GIVE_UP_S:
                line = f"I lost {person or 'you'}, so I stopped following."
                self._say(line)
                return line
            self._set(run, f"Looking for {who}")
            phase = search_tick % (FOLLOW_SEARCH_TURN_TICKS + FOLLOW_SEARCH_PAUSE_TICKS)
            if phase < FOLLOW_SEARCH_TURN_TICKS:
                self.motion.drive_raw("mission", 0.0, 0.0, last_side * FOLLOW_SEARCH_TURN, HOLD_S)
            search_tick += 1
        return "Stopped"

    # ── patrol and detective ──────────────────────────────────────────────────────────

    def _patrol(self, run: _Run) -> str:
        return self._drive_route(run, speak=False)

    def _detective(self, run: _Run) -> str:
        return self._drive_route(run, speak=True)

    def _drive_route(self, run: _Run, speak: bool) -> str:
        route = run.params["route"]
        started = self._call(self.robot.patrol_start, route) or {}
        if not started.get("ok"):
            return started.get("why") or "The route wouldn't start."
        self._set(run, f"On the {route} route")
        why = "Finished"
        last_look_t, last_look_xy = None, None
        try:
            while True:
                if not self._wait(run, PATROL_TICK_S):
                    why = "Stopped"
                    break
                if self._taken():
                    why = "You took the wheel, so I stopped."
                    break
                self._log_pose()
                s = self._sensors()
                xy = (s.x, s.y) if s is not None and s.odom_ok else None
                due = last_look_t is None or self.clock() - last_look_t >= LOOK_EVERY_S or (
                    xy is not None and last_look_xy is not None and math.dist(xy, last_look_xy) >= LOOK_EVERY_M)
                if due:
                    last_look_t, last_look_xy = self.clock(), xy
                    before = len(run.notes)
                    look = self._look(run)
                    if speak and look is not None and len(run.notes) > before and not self._over(run):
                        line = _spoken_line(look)
                        self._say(line)
                        self._call(lambda: self.memory.record_event(line, frame_id=look.frame_id))
                status = self._call(self.robot.patrol_status) or {}
                if not status.get("running"):
                    end = status.get("why") or "finished"
                    why = "Finished" if end == "finished" else f"The route ended early: {end}."
                    break
        finally:
            self._call(self.robot.patrol_stop)
            self._log_pose()
            self._keep_run(run, route)
        return why

    # ── look around ───────────────────────────────────────────────────────────────────

    def _look_around(self, run: _Run) -> str:
        frames = run.params["frames"]
        step = 360.0 / frames
        seen: list[str] = []
        for i in range(frames):
            self._set(run, f"Looking around ({i + 1} of {frames})")
            r = self.motion.turn("mission", step, label=f"Look around, {i + 1} of {frames}", cancel=run.stop)
            if not r.ok:
                self._keep_run(run)
                return _why_move(r.reason)
            look = self._look(run)
            for label in _labels(look):
                if label not in seen:
                    seen.append(label)
            if self._over(run):
                self._keep_run(run)
                return "Stopped"
        self._keep_run(run)
        line = f"I saw {_list_words([_a(lab) for lab in seen])}." if seen else "I didn't see anything I could name."
        self._say(line)
        return line

    # ── go home ───────────────────────────────────────────────────────────────────────

    def _go_home(self, run: _Run) -> str:
        self._set(run, "Going home")
        for _ in range(20):
            if self._over(run):
                return "Stopped"
            bearing = self._call(self.robot.dock_bearing)
            if not bearing:
                return "I can't find the dock."
            dist, left = bearing
            if dist <= HOME_REACH_M:
                return "I'm on the dock."
            if dist > HOME_BACK_IN_M:
                # Face the dock and drive most of the way.
                r = self.motion.turn("mission", left, label="Turn towards the dock", cancel=run.stop)
                if r.ok:
                    r = self.motion.move("mission", min(HOME_STEP_M, dist - HOME_BACK_IN_M / 2),
                                         label="Drive to the dock", cancel=run.stop)
            else:
                # The dock is against a wall: turn round and back onto it, as he docks.
                r = self.motion.turn("mission", _wrap(left - 180.0), label="Line up with the dock",
                                     cancel=run.stop)
                if r.ok:
                    r = self.motion.move("mission", -dist, label="Back onto the dock", cancel=run.stop)
            if not r.ok:
                if r.reason == "blocked":
                    return "Something is in my way, so I stopped short of the dock."
                return _why_move(r.reason)
        return "I couldn't reach the dock."

    # ── sentry ────────────────────────────────────────────────────────────────────────

    def _sentry(self, run: _Run) -> str:
        wait_s = run.params["after_min"] * 60.0
        last_known = self.clock()
        baseline: set[str] | None = None
        changes: list[str] = []
        next_look = 0.0
        stranger_at = -math.inf
        self._set(run, "Waiting for the house to empty")
        while self._wait(run, SENTRY_TICK_S if baseline is not None else min(SENTRY_TICK_S, max(wait_s, 0.1))):
            now = self.clock()
            faces = self._faces()
            known = [f.name for f in faces if f.name]
            if known:
                if baseline is None:
                    last_known = now
                    continue
                line = (f"Welcome back, {known[0]}. While you were away, {_list_words(changes)}."
                        if changes else f"Welcome back, {known[0]}. Nothing changed while you were away.")
                self._say(line)
                self._call(lambda: self.memory.record_event(line))
                return "Stood down"
            if baseline is None:
                if now - last_known < wait_s:
                    continue
                look = self._call(self.eyes.look)
                baseline = set(_labels(look))
                next_look = now + SENTRY_LOOK_EVERY_S
                self._set(run, "Armed")
                self._publish_notice("info", "Sentry is on. Nobody I know is around.")
                continue
            strangers = [f for f in faces if not f.name]
            report_stranger = bool(strangers) and now - stranger_at >= SENTRY_STRANGER_AGAIN_S
            if now < next_look and not report_stranger:
                continue
            look = self._call(self.eyes.look)
            if now >= next_look:
                next_look = now + SENTRY_LOOK_EVERY_S
            found: list[str] = []
            if look is not None:
                new = [lab for lab in _labels(look) if lab not in baseline]
                baseline.update(new)
                found += [f"{_a(lab)} appeared" for lab in new]
            if report_stranger:
                stranger_at = now
                found.append("someone I don't know came by")
            if found:
                changes += found
                text = f"Sentry: {_list_words(found)}."
                # Stored first, so the notice can point at something that is already there.
                self._call(lambda: self.memory.record_event(text, frame_id=look.frame_id if look else None))
                self._publish_notice("warn", text)
                self._notify(run, text, look)
        return "Stopped"

    def _publish_notice(self, level: str, text: str) -> None:
        if self.bus is not None:
            self.bus.publish("notice", level=level, text=text)

    def _notify(self, run: _Run, text: str, look: Look | None) -> None:
        s = self.settings
        url = (s.get("notify_url") if isinstance(s, dict) else getattr(s, "notify_url", "")) if s else ""
        if not url:
            return
        payload = {"text": text, "ts": self.clock(), "send_to": run.params.get("send_to"),
                   "frame_id": look.frame_id if look else None}

        def post() -> None:
            try:
                import httpx

                httpx.post(str(url), json=payload, timeout=5.0)
            except Exception:  # noqa: BLE001 — a missed message must not stop the watch
                log.info("sentry notification failed", exc_info=True)

        threading.Thread(target=post, name="sentry-notify", daemon=True).start()

    # ── hide and seek ─────────────────────────────────────────────────────────────────

    def _hide_and_seek(self, run: _Run) -> str:
        count = run.params["count"]
        self._set(run, "Counting")
        self._say(f"I'm counting to {count}. Go and hide.")
        if not self._wait(run, count - 3):
            return "Stopped"
        for n in (3, 2, 1):
            self._say(str(n), wait=False)
            if not self._wait(run, 1.0):
                return "Stopped"
        self._say("Ready or not, here I come.", wait=False)
        self._set(run, "Searching")
        give_up = self.clock() + SEEK_GIVE_UP_S
        turns = 0
        while not self._over(run):
            name = next((f.name for f in self._faces() if f.name), None)
            if name:
                line = f"Found you, {name}."
                self._say(line)
                return line
            if self.clock() >= give_up:
                self._say("I give up.")
                return "I give up."
            if turns and turns % round(360 / SEEK_TURN_DEG) == 0:
                s = self._sensors()
                rng = getattr(s, "range_m", None)
                clear = rng is None or rng > self._stop_distance() + SEEK_STEP_M
                r = (self.motion.move("mission", SEEK_STEP_M, label="Search", cancel=run.stop) if clear
                     else self.motion.turn("mission", 135.0, label="Search", cancel=run.stop))
            else:
                r = self.motion.turn("mission", SEEK_TURN_DEG, label="Search", cancel=run.stop)
            turns += 1
            if not r.ok and r.reason != "blocked":
                return _why_move(r.reason)
            self._wait(run, 0.3)        # let a fresh frame arrive before checking faces
        return "Stopped"

    def _stop_distance(self) -> float:
        limits = getattr(self.motion, "limits", None)
        return float(getattr(limits, "stop_distance", 0.30) or 0.30)


# ── Small helpers ─────────────────────────────────────────────────────────────────────────

def _num(v: Any) -> float:
    f = float(v)
    if not math.isfinite(f):
        raise ValueError("not finite")
    return f


def _clamp(v: float, limit: float) -> float:
    return max(-limit, min(limit, v))


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _pick_face(faces: list, person: str | None):
    """The face to follow: the named person, or failing a name the biggest face in view."""
    if person:
        faces = [f for f in faces if f.name and f.name.lower() == person.lower()]
    if not faces:
        return None
    return max(faces, key=lambda f: (f.box.y2 - f.box.y1))


def _labels(look: Look | None) -> list[str]:
    if look is None:
        return []
    out = []
    for obj in look.scene.objects or []:
        lab = normalise_label(obj)                      # the same names memory keeps
        if lab and lab not in out:
            out.append(lab)
    return out


def _first_sentence(text: str, limit: int = 120) -> str:
    text = " ".join(str(text or "").split())
    for end in (". ", "! ", "? "):
        if end in text:
            text = text.split(end, 1)[0] + end.strip()
            break
    if len(text) > limit:
        text = text[: limit - 1].rsplit(" ", 1)[0] + "…"
    return text


def _note_text(look: Look) -> str:
    """One short line for a note, from the scene's own words."""
    caption = _first_sentence(look.scene.caption or "", 90)
    if caption:
        return caption
    labels = _labels(look)
    return f"Saw {_list_words([_a(lab) for lab in labels[:5]])}." if labels else ""


def _spoken_line(look: Look) -> str:
    """What the detective says: the caption's first sentence, or what he can name."""
    caption = _first_sentence(look.scene.caption or "")
    if caption:
        return caption
    labels = _labels(look)
    return f"I see {_list_words([_a(lab) for lab in labels[:5]])}." if labels else "Nothing here I can name."


def _a(label: str) -> str:
    return a_label(label)


def _list_words(words: list[str]) -> str:
    """"a", "a and b", "a, b and c"."""
    if not words:
        return ""
    if len(words) == 1:
        return words[0]
    return ", ".join(words[:-1]) + " and " + words[-1]


def _why_move(reason: str) -> str:
    return {"stopped": "Stopped", "taken": "You took the wheel, so I stopped.",
            "cancelled": "Cancelled", "blocked": "Something is in my way.",
            "not allowed": "I'm not allowed to move.", "declined": "Declined",
            }.get(reason, "The move failed.")

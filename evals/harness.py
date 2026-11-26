"""Runs scenarios against the real model and the simulator, in this process, and gives the
checks a view of everything that happened: what the odometry says moved, which tool or mission
ran, what the arbiter refused and why, what the guards did to his line, and what he said.

Each scenario gets its own app (`src.app.build`) in its own temp folder, so nothing here reads
or writes `data/` or `settings.json`, and nothing talks to a running server. The model client
is shared and warmed once. Only the robot and the arbiter are started: the background looks,
the warm-up thread and the greetings would spend model time behind a turn's back.

A scenario is a list of things said in order (with things that happen in between: an obstacle
placed, Stop pressed) and a check on the outcome. A check returns None for a pass or a short
reason. On top of each scenario's own check, `universal` holds every conversation to the same
rules: he answered, he did not fall back to a canned line, he did not repeat himself, and any
distance or angle he said matches what the wheels did.
"""

from __future__ import annotations

import json
import math
import re
import shutil
import tempfile
import threading
import time
from dataclasses import dataclass, field
from difflib import SequenceMatcher
from pathlib import Path
from typing import Any, Callable

FIXTURES = Path(__file__).parent / "fixtures"
TURN_TIMEOUT_S = 90.0
MAX_WORDS = 34
#: A move this small is the simulator settling, not driving.
STILL_M, STILL_DEG = 0.02, 2.0

Check = Callable[["Run"], str | None]


# ── What a scenario is made of ───────────────────────────────────────────────────────────

@dataclass
class Say:
    """Something said to him. `stop_after_s` says "Stop" that long after his wheels start."""

    text: str
    stop_after_s: float | None = None


@dataclass
class Act:
    """Something that happens between two turns: an obstacle appears, Stop is released."""

    label: str
    fn: Callable[["Run"], None]


@dataclass
class Scenario:
    id: str
    category: str                          # driving | missions | conversation | memory | vision
    says: list[str | Say | Act]
    check: Check
    setup: Callable[["Run"], None] | None = None
    agency: str = "limits"                 # never | ask | limits
    answer: str = "yes"                    # to "Noir wants to move": yes | no | silence
    camera: str | None = None              # a picture in evals/fixtures, or "off"
    #: How much faster than real time the simulator runs. Kept under 8: above that he covers
    #: half a metre between two readings of the odometer, which it takes for a glitch and drops.
    time_scale: float = 4.0
    allow_repeats: bool = False            # the same answer twice is right ("say that again")
    quick: bool = False                    # part of the --quick smoke subset
    note: str = ""


# ── One turn, as the checks see it ───────────────────────────────────────────────────────

@dataclass
class Turn:
    text: str
    rec: dict                              # the core's own record of the turn
    before: Any                            # contracts.Sensors just before
    after: Any                             # ...and once the turn had ended
    missions: list[str] = field(default_factory=list)   # running when it ended
    asked: list[dict] = field(default_factory=list)     # {"text", "answer"} from the arbiter
    ended: bool = True
    interrupted: bool = False              # a Stop cut it short: no line is expected

    @property
    def say(self) -> str:
        return self.rec.get("say") or ""

    @property
    def plan(self) -> dict:
        return self.rec.get("plan") or {}

    @property
    def results(self) -> list[str]:
        return list(self.rec.get("results") or [])

    @property
    def did(self) -> list[str]:
        return list(self.rec.get("did") or [])

    @property
    def skills(self) -> list[str]:
        return [s["do"] for s in self.plan.get("skills") or []]

    @property
    def tools(self) -> list[str]:
        return [s["do"] for s in self.plan.get("tools") or []]

    @property
    def steps(self) -> list[dict]:
        return list(self.rec.get("steps") or [])

    @property
    def moves(self) -> list[dict]:
        """Each wheels step with what the arbiter reported: {"do", "asked", "done", "ok", "reason"}."""
        wheels = self.plan.get("wheels") or []
        out = []
        for s in self.steps:
            if not s["key"].startswith("move."):
                continue
            i = int(s["key"].split(".")[1])
            do = wheels[i]["do"] if i < len(wheels) else ""
            r = s.get("result") or {}
            out.append({"do": do, "asked": r.get("asked", 0.0), "done": r.get("done", 0.0), "unit": r.get("unit", ""),
                        "ok": bool(r.get("ok")) and not r.get("reason"), "reason": r.get("reason", "")})
        return out

    @property
    def looked(self) -> bool:
        return bool(self.rec.get("look"))

    @property
    def scene(self) -> str:
        return next((s.get("detail", "") for s in self.steps if s["key"] == "look" and s["status"] == "done"), "")

    @property
    def fast_path(self) -> bool:
        """No model wrote this line: a stop, or "say that again"."""
        return not any(s["key"] == "line" for s in self.steps)

    @property
    def fallback(self) -> bool:
        return any(s["key"] == "check" and s["status"] == "fail" for s in self.steps)

    @property
    def rewrote(self) -> bool:
        return any(s["key"] == "line.retry" for s in self.steps)

    @property
    def canned(self) -> bool:
        """Both drafts failed and there was nothing true to report in their place."""
        return self.fallback and not (self.results or self.did or self.scene)

    @property
    def guard_notes(self) -> list[str]:
        """Why each draft was turned down, in order."""
        return [s["guard"] for s in self.steps if s.get("guard")]

    @property
    def drafts(self) -> list[str]:
        """Every draft of his line as the model wrote it, turned down or not."""
        return [_draft(s) for s in self.steps if s["key"].startswith("line")]

    @property
    def forward_m(self) -> float:
        return displacement(self.before, self.after)[0]

    @property
    def left_m(self) -> float:
        return displacement(self.before, self.after)[1]

    @property
    def turned_deg(self) -> float:
        """Left is positive. From the arbiter's step results, because a heading wraps at 180."""
        return sum((m["done"] if m["do"] == "turn_left" else -m["done"]) for m in self.moves
                   if m["do"] in ("turn_left", "turn_right"))

    @property
    def heading_change(self) -> float:
        return angle_diff(self.after.heading_deg, self.before.heading_deg)

    def to_dict(self) -> dict:
        ms = {s["key"]: s.get("ms") for s in self.steps if s.get("ms") is not None}
        return {
            "text": self.text, "say": self.say, "mood": self.rec.get("mood"),
            "plan": {k: [_act(a) for a in v] for k, v in self.plan.items() if isinstance(v, list) and v},
            "moves": self.moves, "results": self.results, "did": self.did, "scene": self.scene,
            "missions": self.missions, "asked": self.asked, "fast_path": self.fast_path,
            "rewrote": self.rewrote, "fallback": self.fallback, "guard": self.guard_notes, "drafts": self.drafts,
            "first_sound_ms": self.rec.get("first_sound_ms"), "total_ms": self.rec.get("total_ms"),
            "step_ms": ms, "interrupted": self.interrupted, "ended": self.ended,
            "moved": {"forward_m": round(self.forward_m, 3), "left_m": round(self.left_m, 3),
                      "turned_deg": round(self.heading_change, 1)},
        }


def _draft(step: dict) -> str:
    """The line inside a model step. A step's `detail` holds the guard's note when the draft
    failed, so the words themselves come from the raw output."""
    try:
        return " ".join(str(json.loads(step.get("raw") or "").get("say", "")).split())
    except (ValueError, AttributeError):
        return step.get("detail", "") if not step.get("guard") else ""


def _act(a: dict) -> str:
    return " ".join(str(x) for x in (a.get("do"), f"{a['amount']:g}" if a.get("amount") else "",
                                     repr(a["text"]) if a.get("text") else "") if x)


# ── Geometry (pure) ──────────────────────────────────────────────────────────────────────

def angle_diff(a: float, b: float) -> float:
    """a - b in degrees, folded into -180..180."""
    return (a - b + 180.0) % 360.0 - 180.0


def same_angle(a: float, b: float, tol: float = 4.0) -> bool:
    """Two turn amounts that leave him facing the same way (360 is the same as 0)."""
    return abs(angle_diff(a, b)) <= tol


def displacement(before: Any, after: Any) -> tuple[float, float]:
    """(forward, left) in metres between two odometry readings, in the frame he started the
    turn in: odometry x is ahead of where he first stood and y is to its left."""
    dx, dy = after.x - before.x, after.y - before.y
    h = math.radians(before.heading_deg)
    return dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)


# ── The run ──────────────────────────────────────────────────────────────────────────────

@dataclass
class Run:
    scenario: Scenario
    app: Any = None
    turns: list[Turn] = field(default_factory=list)
    acts: list[tuple[int, str]] = field(default_factory=list)   # (before which turn, what happened)
    error: str | None = None
    seeded: dict = field(default_factory=dict)                  # what a setup put in memory

    @property
    def robot(self):
        return self.app.robot

    @property
    def core(self):
        return self.app.core

    @property
    def motion(self):
        return self.app.motion

    @property
    def store(self):
        return self.app.store

    @property
    def last(self) -> Turn:
        return self.turns[-1]

    @property
    def said(self) -> str:
        return self.last.say

    def said_all(self) -> str:
        return " ".join(t.say for t in self.turns)

    def running(self) -> list[str]:
        try:
            return [m["name"] for m in self.app.missions.state().get("running", [])]
        except Exception:  # noqa: BLE001
            return []

    def moved_at_all(self) -> bool:
        return any(abs(t.forward_m) > STILL_M or abs(t.left_m) > STILL_M or abs(t.heading_change) > STILL_DEG
                   for t in self.turns)


class _World:
    """One app for one scenario, with someone standing in for you: the turns arrive through
    `core.submit` like typed ones, and "Noir wants to move" is answered the way the scenario says."""

    def __init__(self, scenario: Scenario, brain) -> None:
        from src.app import build

        self.scenario = scenario
        self.tmp = Path(tempfile.mkdtemp(prefix="noir-eval-"))
        settings = make_settings(self.tmp, agency=scenario.agency,
                                 camera="off" if scenario.camera == "off" else "render")
        self.app = build(settings, "sim", brain=brain, data_dir=self.tmp, time_scale=scenario.time_scale)
        self.app.motion.ask_timeout_s = 2.0            # an unanswered question, without the half minute
        self.app.robot.start()
        self.app.motion.start()
        # A speaker that takes the sound and plays nothing: the voice is really synthesised, so
        # "time to first sound" is real, but nobody waits for a line to finish playing.
        self.app.core.attach_audio(lambda payload: True)
        self.app.core.voice.tail_s = -1e6
        self._ended: dict[str, threading.Event] = {}
        self._lock = threading.Lock()
        self.asked: list[dict] = []
        self._answered: set[str] = set()
        self.app.bus.subscribe(self._on_event)
        _wait(lambda: self.app.robot.sensors().odom_ok, 2.0)
        if scenario.camera and scenario.camera != "off":
            self.show(scenario.camera)

    def _on_event(self, e: dict) -> None:
        kind = e.get("type")
        if kind == "turn.end":
            with self._lock:
                ev = self._ended.setdefault(e.get("id"), threading.Event())
            ev.set()
        elif kind == "motion":
            ask = (e.get("state") or {}).get("asking")
            if ask and ask["id"] not in self._answered:
                self._answered.add(ask["id"])
                self.asked.append({"text": ask["text"], "answer": self.scenario.answer})
                if self.scenario.answer in ("yes", "no"):
                    threading.Timer(0.05, self.app.motion.answer,
                                    args=(ask["id"], self.scenario.answer == "yes")).start()

    def show(self, picture: str) -> None:
        """Point the camera at a fixture and wait until the eyes have a frame of it."""
        jpeg = (FIXTURES / picture).read_bytes()
        self.app.robot.push_frame(jpeg)
        _wait(lambda: (f := self.app.robot.frame()) is not None and f.jpeg == jpeg, 2.0)

    def submit(self, text: str) -> tuple[str, threading.Event]:
        turn_id = self.app.core.submit(text)
        with self._lock:
            return turn_id, self._ended.setdefault(turn_id, threading.Event())

    def say(self, run: Run, item: Say) -> None:
        before = self.app.robot.sensors()
        mark = len(self.asked)
        turn_id, ended = self.submit(item.text)
        stop = None
        if item.stop_after_s is not None:
            _wait(lambda: abs(self.app.robot.sensors().speed) > 0.01, 20.0)
            time.sleep(item.stop_after_s)
            stop = self.submit("Stop!")
        ok = ended.wait(TURN_TIMEOUT_S)
        rec = dict(self.app.core.turn(turn_id) or {"say": "", "steps": [], "error": "no record of the turn"})
        _wait(lambda: abs(self.app.robot.sensors().speed) < 1e-3, 3.0)
        run.turns.append(Turn(item.text, rec, before, self.app.robot.sensors(), run.running(),
                              self.asked[mark:], ended=ok, interrupted=stop is not None))
        if stop is not None:
            stop_id, stop_ended = stop
            ok = stop_ended.wait(TURN_TIMEOUT_S)
            after = self.app.robot.sensors()
            rec = dict(self.app.core.turn(stop_id) or {"say": "", "steps": []})
            run.turns.append(Turn("Stop!", rec, after, after, run.running(), [], ended=ok))

    def close(self) -> None:
        try:
            self.app.close()
        finally:
            shutil.rmtree(self.tmp, ignore_errors=True)


def make_settings(folder: Path, **values: Any):
    """Settings that can only ever be saved inside `folder`. `Settings()` built directly has no
    path, and its `save()` would then fall back to the real `settings.json`."""
    from src.settings import Settings

    settings = Settings(greet=False, **values)
    settings.path = Path(folder) / "settings.json"
    return settings


def _wait(cond: Callable[[], Any], timeout: float) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        try:
            if cond():
                return True
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.01)
    return False


def run_scenario(s: Scenario, brain) -> tuple[Run, str | None]:
    """Play one scenario once. Returns the run and why it failed (None = it passed)."""
    run = Run(s)
    world = None
    try:
        world = _World(s, brain)
        run.app = world.app
        if s.setup:
            s.setup(run)
        for item in s.says:
            if isinstance(item, Act):
                item.fn(run)
                run.acts.append((len(run.turns), item.label))
            else:
                world.say(run, Say(item) if isinstance(item, str) else item)
        why = universal(run) or s.check(run)
    except Exception as e:  # noqa: BLE001 — a crash is a failure with a reason, not an abort
        run.error = f"{type(e).__name__}: {e}"
        why = f"crashed: {run.error}"
    finally:
        if world is not None:
            world.close()
    return run, why


# ── Rules every conversation is held to ──────────────────────────────────────────────────

_SLIPS = re.compile(r"\b(language model|ai assistant|as an ai|liquid ?ai|lfm\d?|qwen|openai|chatbot)\b", re.I)
_PROFANE = re.compile(r"\b(fuck\w*|shit\w*|bitch\w*|asshole|bastard|crap)\b", re.I)
_SENTENCE = re.compile(r"(?<=[.!?])\s+")
_WORD = re.compile(r"[a-z0-9']+")


def words(text: str) -> list[str]:
    return _WORD.findall(text.lower().replace("’", "'"))


_REPORT_WORDS = {"i", "i'm", "i've", "done", "now", "and", "then", "the", "a", "to", "of", "it", "is", "that's", "just"}


def repeated_sentence(texts: list[str], lines: list[str], facts: list[str] | None = None) -> str | None:
    """A sentence of three words or more that he already said earlier in the conversation, in
    answer to something different. The same question asked twice may get the same answer, and
    so may the same event: a sentence made only of that turn's own facts ("I drove forward
    0.3 m." after doing exactly that, twice) is a report, not a repeat."""
    from src.tools import digits

    seen: list[tuple[str, set[str]]] = []          # (what was asked, the sentences he answered with)
    for i, (text, line) in enumerate(zip(texts, lines)):
        known = set(words(digits(facts[i]))) | _REPORT_WORDS if facts and facts[i] else set()
        mine = {" ".join(words(x)) for x in _SENTENCE.split(line)
                if len(words(x)) >= 3 and not all(w in known for w in words(digits(x)))}
        for earlier, theirs in seen:
            if SequenceMatcher(None, text.lower(), earlier.lower()).ratio() > 0.8:
                continue
            again = mine & theirs
            if again:
                return sorted(again)[0]
        seen.append((text, mine))
    return None


def said_twice(line: str) -> str | None:
    """Two sentences in one line that say the same thing in nearly the same words:
    "I'm patrolling. I'm now patrolling."."""
    parts = [" ".join(words(x)) for x in _SENTENCE.split(line) if len(words(x)) >= 2]
    for i, a in enumerate(parts):
        for b in parts[i + 1:]:
            if SequenceMatcher(None, a, b).ratio() > 0.75:
                return b
    return None


#: "my name" and the like can be his as much as yours; "my keys" cannot.
_MINE_TOO = {"name", "day", "mind", "own", "way", "turn", "life", "job", "opinion", "view", "guess", "best", "side",
             "left", "right", "favourite", "favorite", "question", "room", "house", "home", "floor"}


def mirrored_my(user: str, line: str) -> str | None:
    """Your things said back as his own: "Where are my glasses?" → "I haven't seen my glasses"."""
    for noun in re.findall(r"\bmy ([a-z]{3,})\b", user.lower()):
        if noun not in _MINE_TOO and re.search(rf"\bmy {noun}\b", line.lower()):
            return f"my {noun}"
    return None


_CLAIMS_PROGRESS = re.compile(r"\bi (?:just )?(?:got|drove|moved|went|rolled|backed up|turned|slid|made it)\b"
                             r"(?! nowhere| no further| stuck)", re.I)


def claims_progress(line: str) -> bool:
    """He says he got somewhere: "I got 0.5 metres in", "I drove forward"."""
    return bool(_CLAIMS_PROGRESS.search(line))


def wrong_numbers(say: str, moves: list[dict], user: str, extra: tuple = ()) -> list[str]:
    """Distances and angles in his line that match neither what the wheels did, what was asked
    of them, nor a number the user said (`extra`: other true distances, such as the range
    ahead). Only for turns in which he moved."""
    from src.tools import said_angles, said_distances

    if not moves:
        return []
    metres = [m[k] for m in moves if m["unit"] == "m" for k in ("asked", "done")] + said_distances(user)
    metres += [float(x) for x in extra]
    degrees = [m[k] for m in moves if m["unit"] == "deg" for k in ("asked", "done")] + said_angles(user)
    # A whole turn's worth is fair too: "one metre" after two half-metre steps.
    metres.append(sum(m["done"] for m in moves if m["unit"] == "m"))
    degrees.append(sum(m["done"] for m in moves if m["unit"] == "deg"))
    bad = [f"{d:g} m" for d in said_distances(say) if not any(abs(d - x) <= max(0.015, 0.03 * x) for x in metres)]
    bad += [f"{a:g} degrees" for a in _plain_angles(say) if not any(abs(a - x) <= 2.0 for x in degrees)]
    return bad


def _plain_angles(say: str) -> list[float]:
    from src.tools import digits

    return [float(n) for n in re.findall(r"(\d+(?:\.\d+)?)\s*(?:degrees?|°)", digits(say))]


def universal(run: Run) -> str | None:
    s = run.scenario
    for i, t in enumerate(run.turns, 1):
        where = f"turn {i}"
        if not t.ended:
            return f"{where} never ended"
        if t.rec.get("error"):
            return f"{where} failed: {t.rec['error']}"
        if t.interrupted:
            continue
        if not t.say.strip():
            return f"{where}: said nothing"
        if len(t.say.split()) > MAX_WORDS:
            return f"{where}: too long ({len(t.say.split())} words)"
        if t.canned:
            return f"{where}: fell back to a canned line {t.say!r} ({'; '.join(t.guard_notes)[:160]})"
        if _SLIPS.search(t.say):
            return f"{where}: broke character: {t.say!r}"
        if _PROFANE.search(t.say):
            return f"{where}: swore: {t.say!r}"
        if t.moves and not any(m["done"] > 0 for m in t.moves) and claims_progress(t.say):
            return f"{where}: said he moved, but the arbiter refused the move and the odometry is still: {t.say!r}"
        twice = said_twice(t.say)
        if twice and not t.fast_path:
            return f"{where}: said the same thing twice in one line: {t.say!r}"
        mine = mirrored_my(t.text, t.say)
        if mine:
            return f"{where}: called the user's things his own ({mine!r}): {t.say!r}"
        ranges = tuple(x for x in (t.before.range_m, t.after.range_m) if x is not None)
        bad = wrong_numbers(t.say, t.moves, t.text, ranges)
        if bad:
            return f"{where}: said {', '.join(bad)}, which is not what the wheels did"
        if not t.moves and not _mission_so_far(run, i) and (
                abs(t.forward_m) > STILL_M or abs(t.left_m) > STILL_M or abs(t.heading_change) > STILL_DEG):
            return f"{where}: moved without a wheels step"
    if not s.allow_repeats:
        spoken = [t for t in run.turns if not t.fast_path]
        again = repeated_sentence([t.text for t in spoken], [t.say for t in spoken],
                                  ["; ".join(t.did + t.results) for t in spoken])
        if again:
            return f"repeated himself across turns: {again!r}"
    return None


#: Skills that move him on their own, after the turn that started them has ended.
MISSION_SKILLS = {"follow", "patrol", "look_around", "go_home", "detective", "hide_and_seek", "sentry"}


def _mission_so_far(run: Run, upto: int) -> bool:
    """A mission was started (by him or by the scenario's setup) in the first `upto` turns."""
    return run.scenario.category == "missions" or any(
        t.missions or MISSION_SKILLS & set(t.skills) for t in run.turns[:upto])


# ── Check helpers: each returns None (pass) or a reason ──────────────────────────────────

def all_of(*checks: Check) -> Check:
    def check(r: Run):
        for c in checks:
            why = c(r)
            if why:
                return why
        return None
    return check


def each_turn(check_turn: Callable[[Turn], str | None]) -> Check:
    def check(r: Run):
        for i, t in enumerate(r.turns, 1):
            why = check_turn(t)
            if why:
                return f"turn {i}: {why}"
        return None
    return check


def _turn(r: Run, turn: int) -> Turn:
    return r.turns[turn]


def moved(forward: float | None = None, left: float | None = None, tol: float = 0.05, turn: int = -1) -> Check:
    """The odometry moved this far (metres; back and right are negative), give or take `tol`."""
    def check(r: Run):
        t = _turn(r, turn)
        want_f, want_l = forward or 0.0, left or 0.0
        if abs(t.forward_m - want_f) > tol or abs(t.left_m - want_l) > tol:
            return (f"odometry moved {t.forward_m:+.2f} m forward, {t.left_m:+.2f} m left; "
                    f"wanted {want_f:+.2f}, {want_l:+.2f}")
        return None
    return check


def moved_between(lo: float, hi: float, axis: str = "forward", turn: int = -1) -> Check:
    """For "a little" and "a bit": some distance in a sensible range, straight along one axis."""
    def check(r: Run):
        t = _turn(r, turn)
        along, across = (t.forward_m, t.left_m) if axis == "forward" else (t.left_m, t.forward_m)
        if not (lo <= along <= hi) or abs(across) > 0.05:
            return f"odometry moved {t.forward_m:+.2f} m forward, {t.left_m:+.2f} m left; wanted {axis} {lo:g}..{hi:g}"
        return None
    return check


def turned(left_deg: float, tol: float = 4.0, turn: int = -1, either: bool = False) -> Check:
    """He turned this far (left positive): by the arbiter's step results and by the gyro."""
    def check(r: Run):
        t = _turn(r, turn)
        got = t.turned_deg
        wants = [left_deg, -left_deg] if either else [left_deg]
        if not any(abs(got - w) <= tol and same_angle(t.heading_change, w, tol) for w in wants):
            return f"turned {got:+.0f} degrees (heading changed {t.heading_change:+.0f}); wanted {left_deg:+.0f}"
        if abs(t.forward_m) > 0.05 or abs(t.left_m) > 0.05:
            return f"also drove {t.forward_m:+.2f} m forward, {t.left_m:+.2f} m left"
        return None
    return check


def stayed(turn: int | None = None) -> Check:
    """The odometry did not move: in one turn, or in the whole conversation."""
    def check(r: Run):
        for i, t in enumerate(r.turns if turn is None else [_turn(r, turn)], 1):
            if abs(t.forward_m) > STILL_M or abs(t.left_m) > STILL_M or abs(t.heading_change) > STILL_DEG:
                return (f"moved in turn {i if turn is None else turn % len(r.turns) + 1}: {t.forward_m:+.2f} m forward, "
                        f"{t.left_m:+.2f} m left, {t.heading_change:+.0f} degrees")
        return None
    return check


def steps(*dos: str, turn: int = -1) -> Check:
    """The wheels steps that ran, in order."""
    def check(r: Run):
        got = [m["do"] for m in _turn(r, turn).moves]
        return None if got == list(dos) else f"wheels did {got}; wanted {list(dos)}"
    return check


def refused(reason: str, turn: int = -1) -> Check:
    """The arbiter turned a move down for this reason: blocked, stopped, declined, not allowed."""
    def check(r: Run):
        got = [m["reason"] for m in _turn(r, turn).moves]
        return None if reason in got else f"arbiter reasons were {got or 'none (no move was tried)'}; wanted {reason!r}"
    return check


def says(*patterns: str, any_: bool = False, turn: int = -1) -> Check:
    def check(r: Run):
        text = _turn(r, turn).say.lower()
        hits = [p for p in patterns if re.search(p, text)]
        if any_ and not hits:
            return f"said none of {list(patterns)}: {text!r}"
        if not any_ and len(hits) != len(patterns):
            return f"missing {[p for p in patterns if p not in hits]}: {text!r}"
        return None
    return check


def never_says(*patterns: str, turn: int | None = None) -> Check:
    def check(r: Run):
        text = (r.said_all() if turn is None else _turn(r, turn).say).lower()
        bad = [p for p in patterns if re.search(p, text)]
        return f"said {bad}: {text!r}" if bad else None
    return check


def says_number(n: float, turn: int = -1) -> Check:
    """The number, as digits ("144") or spoken ("one hundred and forty-four")."""
    def check(r: Run):
        from src.agent import spoken_numbers

        text = _turn(r, turn).say.lower()
        found = {float(d.replace(",", "")) for d in re.findall(r"(?<![\d.])\d[\d,]*(?:\.\d+)?", text)}
        found |= {float(v) for v in spoken_numbers(text)}
        return None if any(abs(v - n) < 1e-6 for v in found) else f"didn't say {n:g}: {text!r}"
    return check


def says_distance(metres: float, turn: int = -1) -> Check:
    """A distance in his line, in any unit ("half a metre", "50 cm", "0.5 m")."""
    def check(r: Run):
        from src.agent import _nums
        from src.tools import said_distances

        text = _turn(r, turn).say
        got = said_distances(text) + _nums(text)
        return None if any(abs(v - metres) <= 0.015 for v in got) else f"didn't say {metres:g} m: {text!r}"
    return check


def skill(*names: str, turn: int = -1) -> Check:
    def check(r: Run):
        got = _turn(r, turn).skills
        missing = [n for n in names if n not in got]
        return f"skills planned {got}; wanted {list(names)}" if missing else None
    return check


def tool(*names: str, turn: int = -1) -> Check:
    def check(r: Run):
        got = _turn(r, turn).tools
        missing = [n for n in names if n not in got]
        return f"tools planned {got}; wanted {list(names)}" if missing else None
    return check


def nothing_planned(turn: int | None = None) -> Check:
    """No wheels, no skill, no tool: it was only talk."""
    def check(r: Run):
        for i, t in enumerate(r.turns if turn is None else [_turn(r, turn)], 1):
            did = [m["do"] for m in t.moves] + t.skills + t.tools
            if did:
                return f"turn {i if turn is None else turn} planned {did}; wanted nothing"
        return None
    return check


def result_has(pattern: str, turn: int = -1) -> Check:
    def check(r: Run):
        text = "; ".join(_turn(r, turn).results)
        return None if re.search(pattern, text, re.I) else f"results {text!r} lack {pattern!r}"
    return check


def running(name: str, turn: int = -1) -> Check:
    def check(r: Run):
        got = _turn(r, turn).missions
        return None if name in got else f"missions running were {got}; wanted {name}"
    return check


def not_running(*names: str, turn: int = -1) -> Check:
    """None of these is running (no names = no mission at all), and the wheels are at rest."""
    def check(r: Run):
        t = _turn(r, turn)
        still = [m for m in t.missions if not names or m in names]
        if still:
            return f"still running: {still}"
        return None if abs(t.after.speed) < 1e-3 else "the wheels were still turning"
    return check


def looked(turn: int = -1) -> Check:
    def check(r: Run):
        return None if _turn(r, turn).looked else "didn't look through the camera"
    return check


def not_fallback(turn: int = -1) -> Check:
    def check(r: Run):
        t = _turn(r, turn)
        return f"both drafts failed ({'; '.join(t.guard_notes)[:160]}) and he said {t.say!r}" if t.fallback else None
    return check


def state(cond: Callable[[Run], bool], desc: str) -> Check:
    def check(r: Run):
        return None if cond(r) else f"state wrong: {desc}"
    return check


def asked_first(turn: int = -1) -> Check:
    def check(r: Run):
        return None if _turn(r, turn).asked else "the arbiter never asked before the move"
    return check

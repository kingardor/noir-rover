"""What Noir can do besides drive and look: timers, facts about you, arithmetic, chance, the
clock, and the plain-words helpers his tools speak through.

The planners pick these; the turn runs them before he speaks, and their results go into his
line ("That's 391.", "I drove 0.2 of 0.5 m and stopped: something is in the way."). A 2B
model can't be trusted with sums, distances or remembering across restarts, so the tools do
the part that has to be right and the model only phrases it.
"""

from __future__ import annotations

import ast
import json
import math
import operator
import random
import re
import threading
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timedelta
from difflib import SequenceMatcher
from pathlib import Path
from typing import Callable

MAX_TIMERS = 10
MAX_TIMER_S = 24 * 3600
MAX_FACTS = 50
MAX_STEP_M = 3.0          # one wheels step, either way
MAX_STEP_DEG = 360.0


# ── Timers ──────────────────────────────────────────────────────────────────

@dataclass
class Timer:
    id: int
    label: str
    seconds: float
    ends_at: float

    def left(self) -> float:
        return max(0.0, self.ends_at - time.time())

    def to_dict(self) -> dict:
        return {**asdict(self), "left": round(self.left(), 1)}


def say_duration(seconds: float) -> str:
    """5 → "5 seconds", 90 → "1 minute 30 seconds", 3600 → "1 hour"."""
    seconds = int(round(seconds))
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    parts = [f"{v} {unit}{'' if v == 1 else 's'}" for v, unit in ((h, "hour"), (m, "minute"), (s, "second")) if v]
    return " ".join(parts) or "0 seconds"


class Timers:
    """Countdowns. `on_done(timer)` is called from the timer thread when one rings."""

    def __init__(self, on_done: Callable[[Timer], None], on_change: Callable[[], None] = lambda: None) -> None:
        self._on_done = on_done
        self._on_change = on_change
        self._timers: dict[int, Timer] = {}
        self._next = 1
        self._lock = threading.Lock()
        self._closed = threading.Event()
        threading.Thread(target=self._run, name="timers", daemon=True).start()

    def set(self, seconds: float, label: str = "") -> tuple[Timer | None, str]:
        seconds = float(seconds)
        if seconds <= 0:
            return None, "no duration given"
        if seconds > MAX_TIMER_S:
            return None, "longer than a day"
        with self._lock:
            if len(self._timers) >= MAX_TIMERS:
                return None, f"already {MAX_TIMERS} timers running"
            t = Timer(self._next, label.strip()[:40], seconds, time.time() + seconds)
            self._timers[t.id] = t
            self._next += 1
        self._on_change()
        return t, ""

    def cancel(self, label: str = "", *, timer_id: int | None = None) -> list[Timer]:
        """Cancel the timer that best matches `label`; all of them if label is "all" or there's
        only one; nothing if it's ambiguous."""
        with self._lock:
            timers = list(self._timers.values())
            if not timers:
                return []
            if timer_id is not None:
                gone = [self._timers[timer_id]] if timer_id in self._timers else []
            elif label.strip().lower() in ("all", "every", "everything", "all timers"):
                gone = timers
            elif not label.strip():
                gone = timers if len(timers) == 1 else []   # "cancel the timer" with two: ask which
            else:
                best = max(timers, key=lambda t: _similar(label, t.label))
                gone = [best] if _similar(label, best.label) >= 0.5 else []
            for t in gone:
                del self._timers[t.id]
        if gone:
            self._on_change()
        return gone

    def active(self) -> list[Timer]:
        with self._lock:
            return sorted(self._timers.values(), key=lambda t: t.ends_at)

    def describe(self, timers: list[Timer] | None = None) -> str:
        if timers is None:
            timers = self.active()
        if not timers:
            return "no timers running"
        return "; ".join(f"{t.label or 'timer'}: {say_duration(t.left())} left" for t in timers)

    def close(self) -> None:
        self._closed.set()

    def _run(self) -> None:
        while not self._closed.wait(0.25):
            now = time.time()
            with self._lock:
                due = [t for t in self._timers.values() if t.ends_at <= now]
                for t in due:
                    del self._timers[t.id]
            for t in due:
                self._on_change()
                self._on_done(t)


_DURATION = re.compile(r"(\d+(?:\.\d+)?)\s*(hours?|hrs?|h|minutes?|mins?|m|seconds?|secs?|s)\b", re.I)
_UNIT = {"h": 3600, "m": 60, "s": 1}


def parse_duration(text: str) -> float:
    """"10 minutes" → 600, "1 hour 30 minutes" → 5400, "" → 0."""
    return sum(float(n) * _UNIT[u[0].lower()] for n, u in _DURATION.findall(digits(text or "")))


def strip_duration(text: str) -> str:
    """The label without any duration in it: "10 minutes for tea" → "tea"."""
    label = _DURATION.sub("", digits(text or ""))
    label = re.sub(r"^\s*(for|a|an|timer|the)\b\s*", "", label.strip(), flags=re.I)
    return " ".join(label.split()).strip(" ,.-")


def biggest_number(text: str) -> float:
    nums = [float(n) for n in re.findall(r"\d+(?:\.\d+)?", digits(text or ""))]
    return max(nums) if nums else 0


# ── Facts about you ─────────────────────────────────────────────────────────

class Facts:
    """Facts the user told him, kept in `data/facts.json` (git-ignored) across restarts. Shown
    to the line step every turn. Not to be confused with `memory.py`, which is what he saw."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self._lock = threading.Lock()
        try:
            self.facts: list[str] = [str(f) for f in json.loads(path.read_text())][:MAX_FACTS]
        except (OSError, json.JSONDecodeError, TypeError):
            self.facts = []

    def remember(self, fact: str) -> str:
        fact = " ".join(fact.split()).strip(" .")
        if not fact:
            return "nothing to remember"
        with self._lock:
            # A newer fact about the same thing replaces the old one ("my name is Sam" → "... Alex").
            for i, old in enumerate(self.facts):
                if _same_subject(old, fact):
                    self.facts[i] = fact
                    break
            else:
                self.facts.append(fact)
                del self.facts[:-MAX_FACTS]
            self._save()
        return f"remembered: {fact}"

    def forget(self, about: str) -> str:
        about = about.strip().lower()
        with self._lock:
            if about in ("all", "everything", "everything about me"):
                n, self.facts = len(self.facts), []
                self._save()
                return f"forgot all {n} facts"
            if not self.facts:
                return "there was nothing to forget"
            best = max(self.facts, key=lambda f: _similar(about, f) + _shared_words(about, f))
            if _similar(about, best) < 0.45 and not _shared_words(about, best):
                return f"nothing matching '{about}'"
            self.facts.remove(best)
            self._save()
        return f"forgot: {best}"

    def remove(self, index: int) -> None:
        with self._lock:
            if 0 <= index < len(self.facts):
                del self.facts[index]
                self._save()

    def _save(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.write_text(json.dumps(self.facts, indent=2))
        except OSError:
            pass   # kept in memory for this run; nothing to gain by failing the turn


_STOP = {"the", "that", "this", "and", "about", "what", "their", "they", "them", "with", "your", "you", "my", "me",
         "is", "was", "are", "thing", "things", "fact", "remember", "forget"}


def _shared_words(a: str, b: str) -> int:
    words = lambda t: {w for w in re.findall(r"[a-z']+", t.lower()) if len(w) >= 3 and w not in _STOP}  # noqa: E731
    return len(words(a) & words(b))


def _similar(a: str, b: str) -> float:
    return SequenceMatcher(None, a.lower(), b.lower()).ratio()


_SUBJECT = re.compile(r"^(?:the user'?s?|my|their|user'?s?)?\s*(favou?rite \w+|name|birthday|age|job|dog'?s? name|"
                      r"cat'?s? name|\w+'?s? name)\b", re.I)


def _same_subject(old: str, new: str) -> bool:
    a, b = _SUBJECT.match(old), _SUBJECT.match(new)
    return bool(a and b and a.group(1).lower() == b.group(1).lower())


# ── Arithmetic ──────────────────────────────────────────────────────────────

_OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv,
        ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod, ast.Pow: operator.pow,
        ast.USub: operator.neg, ast.UAdd: operator.pos}
_FUNCS = {"sqrt": math.sqrt, "abs": abs, "round": round, "min": min, "max": max,
          "sin": lambda x: math.sin(math.radians(x)), "cos": lambda x: math.cos(math.radians(x)),
          "log": math.log10, "ln": math.log}
_CONSTS = {"pi": math.pi, "e": math.e}


def calculate(expression: str) -> str:
    """A safe arithmetic evaluator (no eval). Accepts what a model writes: "17*23", "15% of 80",
    "2^10", "sqrt(144)", "1,200 / 4", "12 x 3"."""
    expr = expression.lower().strip().rstrip("=?. ")
    expr = re.sub(r"^(what'?s|what is|calculate|compute|work out|how much is)\s+", "", expr)
    expr = re.sub(r"(\d),(\d{3})", r"\1\2", expr)
    expr = re.sub(r"(\d+(?:\.\d+)?)\s*%\s*of\s*", r"(\1/100)*", expr)
    expr = expr.replace("^", "**").replace("×", "*").replace("÷", "/")
    expr = re.sub(r"(?<=\d)\s*x\s*(?=\d)", "*", expr)
    expr = re.sub(r"\b(times|multiplied by)\b", "*", expr)
    expr = re.sub(r"\b(divided by|over)\b", "/", expr)
    expr = re.sub(r"\bplus\b", "+", expr)
    expr = re.sub(r"\bminus\b", "-", expr)
    expr = re.sub(r"\bsquare root of\b", "sqrt", expr)
    try:
        value = _eval(ast.parse(expr, mode="eval").body)
    except ZeroDivisionError:
        return "can't divide by zero"
    except Exception:  # noqa: BLE001 — anything unparseable
        return f"couldn't work out '{expression}'"
    if isinstance(value, float):
        if math.isinf(value) or math.isnan(value):
            return "too big to say"
        value = round(value, 4)   # spoken: "6.2832", not "6.283185307"
        if value == int(value) and abs(value) < 1e15:
            value = int(value)
    return f"{expression.strip()} = {value:,}" if isinstance(value, int) else f"{expression.strip()} = {value:g}"


def _eval(node):
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)) and not isinstance(node.value, bool):
        return node.value
    if isinstance(node, ast.BinOp) and type(node.op) in _OPS:
        left, right = _eval(node.left), _eval(node.right)
        if isinstance(node.op, ast.Pow) and abs(right) > 100:
            raise ValueError("exponent too large")
        return _OPS[type(node.op)](left, right)
    if isinstance(node, ast.UnaryOp) and type(node.op) in _OPS:
        return _OPS[type(node.op)](_eval(node.operand))
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in _FUNCS:
        return _FUNCS[node.func.id](*[_eval(a) for a in node.args])
    if isinstance(node, ast.Name) and node.id in _CONSTS:
        return _CONSTS[node.id]
    raise ValueError("unsupported")


# ── Chance ──────────────────────────────────────────────────────────────────

_rng = random.SystemRandom()


def flip_coin() -> str:
    return f"the coin landed on {_rng.choice(['heads', 'tails'])}"


def roll_dice(sides: float = 6) -> str:
    sides = int(sides) if sides and 2 <= int(sides) <= 1000 else 6
    return f"rolled a {_rng.randint(1, sides)} on a {sides}-sided die"


def pick_number(top: float = 10) -> str:
    top = int(top) if top and 1 < int(top) <= 1_000_000 else 10
    return f"picked {_rng.randint(1, top)} (from 1 to {top})"


# ── Clock ───────────────────────────────────────────────────────────────────

def clock(t: datetime) -> str:
    return f"{t.strftime('%I').lstrip('0')}:{t.strftime('%M %p').lower()}"


def now_phrase(now: datetime | None = None) -> str:
    now = now or datetime.now()
    return f"It is {now.strftime('%A')} {now.day} {now.strftime('%B %Y')}, {clock(now)}."


def when_phrase(ts: float, now: datetime | None = None) -> str:
    """When a sighting happened, the way you'd say it: "just now", "today at 3:14 pm",
    "yesterday at 9:02 am", "on Monday at 6:40 pm", "on 12 November at 8:00 am"."""
    now = now or datetime.now()
    then = datetime.fromtimestamp(ts)
    if (now - then).total_seconds() < 90:
        return "just now"
    if then.date() == now.date():
        return f"today at {clock(then)}"
    if then.date() == (now - timedelta(days=1)).date():
        return f"yesterday at {clock(then)}"
    if (now - then).days < 6:
        return f"on {then.strftime('%A')} at {clock(then)}"
    return f"on {then.day} {then.strftime('%B')} at {clock(then)}"


# ── Distances and angles: the user's own numbers ────────────────────────────

_WORD_NUM = {"zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7, "eight": 8,
             "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "thirteen": 13, "fourteen": 14, "fifteen": 15,
             "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19, "twenty": 20, "thirty": 30,
             "forty": 40, "fifty": 50, "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90}
_NUMWORD = "|".join(sorted(_WORD_NUM, key=len, reverse=True)) + "|hundred"


def digits(text: str) -> str:
    """Number words to digits: "forty five degrees" → "45 degrees", "zero point five" → "0.5"."""
    def repl(m: re.Match) -> str:
        words = re.findall(r"[a-z]+", m.group(0).lower())
        total, current = 0, 0
        for w in words:
            if w == "hundred":
                current = (current or 1) * 100
            elif w in _WORD_NUM:
                current += _WORD_NUM[w]
        return str(total + current)

    text = re.sub(rf"\b(?:{_NUMWORD})(?:[\s-]+(?:{_NUMWORD}))*\b", repl, text, flags=re.I)
    text = re.sub(r"\b(\d+)\s+point\s+(\d+)\b", r"\1.\2", text, flags=re.I)     # "zero point five"
    return re.sub(r"(?<![\d.])\bpoint\s+(\d+)\b", r"0.\1", text, flags=re.I)


_FRACTIONS = [
    (r"\b(?:one|1|a)\s+(?:and\s+a\s+half|point\s+five)\s+(metres?|meters?)\b", r"1.5 m"),
    (r"\b(?:a|one|1)\s+(?:metre|meter)\s+and\s+a\s+half\b", "1.5 m"),
    (r"\bhalf\s+(?:a\s+)?(?:metre|meter)\b", "0.5 m"),
    (r"\b(?:a\s+)?quarter\s+(?:of\s+)?(?:a\s+)?(?:metre|meter)\b", "0.25 m"),
    (r"\b(?:a|one)\s+(?:metre|meter)\b", "1 m"),
    (r"\b(?:a|one)\s+(?:foot)\b", "1 ft"),
    (r"\b(\d+)\s+and\s+a\s+half\s+(metres?|meters?)\b", r"\1.5 m"),
]
_DISTANCE = re.compile(r"(\d+(?:\.\d+)?)\s*(cm|centimet(?:re|er)s?|mm|millimet(?:re|er)s?|m|metres?|meters?|"
                       r"ft|feet|foot|inch(?:es)?)\b", re.I)
_ANGLE = re.compile(r"(\d+(?:\.\d+)?)\s*(?:degrees?|degs?|°)", re.I)
_ANGLE_PHRASES = [
    (re.compile(r"\b(full (circle|turn|spin|rotation)|all the way (a)?round|spin (a)?round|a whole turn|360)\b", re.I), 360.0),
    (re.compile(r"\b(turn (a)?round|about[- ]face|face the other way|behind you|half (a )?turn|u-?turn)\b", re.I), 180.0),
    (re.compile(r"\bquarter( of a)? turn\b", re.I), 90.0),
]


def said_distances(text: str) -> list[float]:
    """Distances in the user's words, in metres, in order: "half a metre" → [0.5],
    "20 cm then 1 m" → [0.2, 1.0], "two feet" → [0.61]."""
    t = digits(text or "")
    for pattern, repl in _FRACTIONS:
        t = re.sub(pattern, repl, t, flags=re.I)
    return [round(float(n) * _metres_per(unit), 3) for n, unit in _DISTANCE.findall(t)]


def _metres_per(unit: str) -> float:
    u = unit.lower()
    if u.startswith(("cm", "centi")):
        return 0.01
    if u.startswith(("mm", "milli")):
        return 0.001
    if u in ("ft", "feet", "foot"):
        return 0.3048
    if u.startswith("inch"):
        return 0.0254
    return 1.0


def said_angles(text: str) -> list[float]:
    """Angles in the user's words, in degrees: "45 degrees" → [45], "turn around" → [180]."""
    t = digits(text or "")
    found = [float(n) for n in _ANGLE.findall(t)]
    if found:
        return found
    for pattern, degrees in _ANGLE_PHRASES:
        if pattern.search(t):
            return [degrees]
    return []


def number(value: float, places: int = 2) -> str:
    """0.5 → "0.5", 1.0 → "1", 0.333 → "0.33"."""
    return f"{round(float(value), places):g}"


# ── Moves in plain words ────────────────────────────────────────────────────

#: What each wheels step is, in words, and the unit its amount is in.
MOVES = {
    "forward": ("drive forward", "drove forward", "m"),
    "back": ("back up", "backed up", "m"),
    "slide_left": ("slide left", "slid left", "m"),
    "slide_right": ("slide right", "slid right", "m"),
    "turn_left": ("turn left", "turned left", "deg"),
    "turn_right": ("turn right", "turned right", "deg"),
}


def amount_words(amount: float, unit: str) -> str:
    return f"{number(amount)} m" if unit == "m" else f"{number(amount, 0)} degrees"


def describe_step(do: str, amount: float) -> str:
    """"drive forward 0.5 m", "turn left 90 degrees"."""
    verb, _, unit = MOVES[do]
    return f"{verb} {amount_words(amount, unit)}"


def move_phrase(do: str, amount: float, result) -> str:
    """One wheels step and its `contracts.MoveResult`, as the sentence he must report.

    "drove forward 0.5 m" · "drove forward 0.2 of 0.5 m and stopped: something is in the way" ·
    "didn't drive forward 0.5 m: you said no"."""
    verb, past, unit = MOVES[do]
    asked = amount_words(amount, unit)
    done = float(getattr(result, "done", 0.0) or 0.0)
    reason = getattr(result, "reason", "") or ""
    if getattr(result, "ok", False) and not reason:
        return f"{past} {amount_words(done or amount, unit)}"
    part = f"{past} {number(done, 2 if unit == 'm' else 0)} of {asked}"
    if reason == "blocked":
        return (f"{part} and stopped: something is in the way" if done > 0
                else f"didn't {verb} {asked}: something is in the way")
    if reason == "stopped":
        return f"{part} and stopped because Stop was pressed" if done > 0 else f"didn't {verb} {asked}: Stop is on"
    if reason == "taken":
        return f"{part} and stopped: you took the wheel"
    if reason == "cancelled":
        return f"{part} and stopped: the move was cancelled"
    if reason == "declined":
        return f"didn't {verb} {asked}: you said no"
    if reason == "not allowed":
        return f"didn't {verb} {asked}: I'm not allowed to drive on my own right now"
    return f"tried to {verb} {asked} but the move failed after {amount_words(done, unit)}"

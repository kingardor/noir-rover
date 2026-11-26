"""Small stand-ins for the body, built from src/contracts.py, and a scripted model.

Nothing here needs a robot, a microphone or Ollama."""

from __future__ import annotations

import json
import threading
from types import SimpleNamespace

from src.contracts import Box, FaceSeen, Look, MoveResult, Scene, Sensors, Sighting


class FakeRobot:
    kind = "sim"

    def __init__(self) -> None:
        self.state = Sensors(range_m=1.2, battery_pct=80.0, odom_ok=True)

    def sensors(self) -> Sensors:
        return self.state


class FakeMotion:
    """Records every call. `results` is a queue of MoveResults (or callables taking the asked
    amount); when empty every move goes exactly as asked."""

    def __init__(self) -> None:
        self.calls: list[tuple] = []
        self.results: list = []
        self.started = threading.Event()
        self.hold = None             # an Event: moves wait on it (or on the cancel) before returning

    def _result(self, asked: float, unit: str, cancel) -> MoveResult:
        self.started.set()
        if self.hold is not None:
            while not self.hold.is_set():
                if cancel is not None and cancel.wait(0.01):
                    return MoveResult(ok=False, done=0.0, asked=asked, unit=unit, reason="cancelled", mode="fake")
        if self.results:
            r = self.results.pop(0)
            return r(asked) if callable(r) else r
        return MoveResult(ok=True, done=asked, asked=asked, unit=unit, mode="fake")

    def move(self, source, forward_m=0.0, right_m=0.0, label="", cancel=None) -> MoveResult:
        self.calls.append(("move", source, round(forward_m, 3), round(right_m, 3)))
        return self._result(abs(forward_m) or abs(right_m), "m", cancel)

    def turn(self, source, left_deg, label="", cancel=None) -> MoveResult:
        self.calls.append(("turn", source, round(left_deg, 3)))
        return self._result(abs(left_deg), "deg", cancel)

    def stop(self, latch: bool = True) -> None:
        self.calls.append(("stop", latch))

    def moves(self) -> list[tuple]:
        return [c for c in self.calls if c[0] in ("move", "turn")]


class FakeEyes:
    def __init__(self) -> None:
        self.questions: list[str | None] = []
        self.scene = Scene(caption="a hallway floor with a red shoe", objects=["red shoe", "rug"], people=0)
        self.answer: str | None = "A red shoe on a rug."
        self.camera = True
        self.seen: list[FaceSeen] = []

    def look(self, question=None):
        self.questions.append(question)
        if not self.camera:
            return None
        return Look(frame_id=7, ts=0.0, jpeg=b"\xff\xd8", scene=self.scene, answer=self.answer, took_ms=12.0)

    def faces(self):
        return list(self.seen)

    def locate(self, names):
        return []

    def latest(self):
        return None


def face(name: str | None) -> FaceSeen:
    return FaceSeen(name=name, score=0.5, box=Box(label="person", x1=0.1, y1=0.1, x2=0.3, y2=0.4, kind="person"))


class FakeMemory:
    def __init__(self) -> None:
        self.hits: dict[str, list[Sighting]] = {}
        self.names: list[str] = ["Alice", "Bob"]
        self.queries: list[str] = []

    def recall(self, query, since=None, limit=5):
        self.queries.append(query)
        return list(self.hits.get(query.lower(), []))

    def last_seen(self, query, since=None):
        return next((h for h in self.recall(query, since) if h.label.casefold() == query.casefold()), None)

    def known_names(self):
        return list(self.names)

    def record_event(self, text, frame_id=None):
        return Sighting(id=1, ts=0.0, kind="event", label=text)


class FakeMissions:
    def __init__(self) -> None:
        self.started: list[tuple[str, dict]] = []
        self.stopped = 0
        self.reply = {"ok": True, "why": ""}
        self.running: list[dict] = []

    def start(self, name, **params):
        self.started.append((name, params))
        if self.reply.get("ok"):
            self.running = [{"name": name, "since": 0, "status": "running", "params": params}]
        return dict(self.reply)

    def stop(self, name=None):
        self.stopped += 1
        self.running = []

    def state(self):
        return {"running": list(self.running), "available": []}


class Recorder:
    """Subscribes to the bus and keeps every event."""

    def __init__(self, bus) -> None:
        self.events: list[dict] = []
        self._lock = threading.Lock()
        bus.subscribe(self._add)

    def _add(self, event: dict) -> None:
        with self._lock:
            self.events.append(event)

    def of(self, type_: str) -> list[dict]:
        with self._lock:
            return [e for e in self.events if e["type"] == type_]

    def types(self) -> list[str]:
        with self._lock:
            return [e["type"] for e in self.events]


def fake_response(raw: str):
    return SimpleNamespace(message=SimpleNamespace(content=raw), eval_count=7)


def act(do: str, amount: float = 0, text: str = "") -> dict:
    return {"do": do, "amount": amount, "text": text}


class ScriptedChat:
    """Stands in for Brain.chat. Answers by which schema is asked for, from queues the test
    fills, and records every call (messages included) for assertions.

    `plan` holds one list of actions per turn; the wheels, skills and tools planners each take
    their own part of it."""

    def __init__(self) -> None:
        self.plan: list[list[dict]] = []
        self.mood: list[str] = []
        self.speak: list = []
        self.single: list = []
        self.calls: list[dict] = []
        self._lock = threading.Lock()
        self._plan_uses = 0

    def __call__(self, messages, schema, temperature, num_predict):
        from src.agent import SKILLS, TOOLS, WHEELS

        props = (schema or {}).get("properties", {})
        with self._lock:
            if "actions" in props or "do" in props:
                enum = tuple((props["actions"]["items"]["properties"] if "actions" in props else props)["do"]["enum"])
                which = {WHEELS: "wheels", SKILLS: "skills", TOOLS: "tools"}[enum]
                allowed = {"wheels": WHEELS, "skills": SKILLS, "tools": TOOLS}[which]
                item = self.plan[0] if self.plan else []
                self._plan_uses += 1
                if self._plan_uses == 3:
                    self._plan_uses = 0
                    if self.plan:
                        self.plan.pop(0)
                part = [a for a in item if a["do"] in allowed]
                self.calls.append({"kind": "plan", "which": which, "messages": messages, "temperature": temperature})
                if which == "skills":           # one pick, not a list
                    first = part[0] if part else {"do": "none", "text": ""}
                    raw = json.dumps({"do": first["do"], "text": first.get("text", "")})
                else:
                    raw = json.dumps({"actions": part})
                return raw, fake_response(raw)
            if list(props) == ["mood"]:
                kind, q = "mood", self.mood
            elif "say" in props:
                kind, q = "speak", self.speak
            else:
                kind, q = "single", self.single
            self.calls.append({"kind": kind, "messages": messages, "temperature": temperature})
            item = q.pop(0) if q else None
        if kind == "mood":
            raw = json.dumps({"mood": item or "neutral"})
        elif isinstance(item, str):
            raw = item  # a raw (possibly broken) model output
        else:
            raw = json.dumps(item or {"mood": "neutral", "say": "Okay."})
        return raw, fake_response(raw)

    def kinds(self) -> list[str]:
        return [c["kind"] for c in self.calls]

    def speaks(self) -> list[dict]:
        return [c for c in self.calls if c["kind"] == "speak"]

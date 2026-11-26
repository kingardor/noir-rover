"""The turn: ears → wake gate → plan → tools, wheels, eyes, memory, missions → the line → voice.

One turn at a time, on one worker thread. Everything he does in a turn happens BEFORE he
speaks, so his line can say what actually happened: "I drove 0.2 of 0.5 m and stopped,
something is in the way" is a result he has to report, not hide. Every stage is a step in the
turn's record (`GET /api/turns/{id}`) and an event on the bus, so the Cockpit and the Lab can
show where the time went, every model call's raw output and every check on his line.

Stop is never a turn: "stop" heard anywhere, with or without his name, stops the wheels and
any mission at once, ends the turn in progress and only then queues a short "Stopped.".

Moves go through `contracts.Motion` with source "noir"; he never touches the robot's wheels.
"""

from __future__ import annotations

import itertools
import logging
import math
import queue
import random
import re
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable

import numpy as np

from src import tools
from src.agent import Agent, CANCEL_CLARIFY, CANCEL_REFERENCE, Line, Plan, report_question
from src.audio.asr import Ear
from src.audio.listener import Listener
from src.audio.voice import Voice
from src.audio.wake import WakeMatcher
from src.brain import Brain
from src.contracts import MoveResult, Sensors
from src.settings import ROOT, Settings

log = logging.getLogger("core")

MAX_TURNS_KEPT = 60
MAX_IGNORED_KEPT = 12
MAX_TEXT = 500
LOW_BATTERY_PCT = 20

SUMMONED_LINES = ["Yes?", "I'm listening.", "Go on.", "Here."]
NOTHING_SAID = "I haven't said anything yet."
#: What each mission is called once it is running, and once it has been stopped.
MISSION_WORDS = {
    "follow": ("following {who}", "following"),
    "patrol": ("patrolling{route}", "the patrol"),
    "look_around": ("looking around the room", "looking around"),
    "go_home": ("heading home to the dock", "going home"),
    "sentry": ("keeping watch", "keeping watch"),
    "detective": ("doing a detective round{route}", "the detective round"),
    "hide_and_seek": ("playing hide and seek: I count first, then I come looking", "the game of hide and seek"),
}
TIMER_LINES = ["Your {label}timer is done.", "Time's up{for_label}.", "That's your {label}timer."]

STOP_WORDS = re.compile(
    r"^\W*(?:(?:hey|ok|okay|no|wait|whoa|oh|please)\W+)*(?:please\W+)?"
    r"(?:emergency stop|stop(?: it| that| now| moving| driving| right there| right now| everything| all| following"
    r"(?: me)?)?|halt|freeze|whoa|abort|hold it|that'?s enough|enough)"
    r"(?:\W+(?:stop|now|please|right now|immediately|halt|freeze))*\W*$", re.I)
_ASKS_REPEAT = re.compile(r"^\W*(?:sorry\W+|what\W+)?(?:can you |could you |please )?(?:say that again|say it again|"
                          r"repeat that|repeat yourself|come again|pardon|what did you (?:just )?say|"
                          r"(?:i )?didn'?t (?:catch|hear) (?:that|you))\b", re.I)
_ASKS_TIME = re.compile(r"\b(what time|the time|time is it|what'?s the time|o'?clock)\b", re.I)
_ASKS_DAY = re.compile(r"\b(what day|what'?s the date|today'?s date|which day|what date|day is it|date today)\b", re.I)
_ASKS_BATTERY = re.compile(r"\b(battery|charge level|how charged|power level)\b", re.I)
_ASKS_RANGE = re.compile(
    r"\bhow (far|close)( away)? (is|are) (the |that |this |it\b|what'?s |whatever'?s |something |anything )?"
    r"(wall|thing|object|obstacle|it|that|door|chair|table|sofa|couch|box|in front|ahead|nearest|closest)|"
    r"\bhow far ahead\b|\b(distance|range) (to the (wall|nearest|thing|obstacle)|ahead|in front)|"
    r"\bhow much (room|space) (is there |do you have )?(ahead|in front)|\bhow close am i\b", re.I)
_ASKS_DRIVEN = re.compile(
    r"\bhow far (have|did|has) (you|noir) (driven|drive|gone|go|travell?ed|travel|moved|move|come|rolled)|"
    r"\b(distance|how much) (you'?ve |have you |did you )?(driven|travell?ed|covered|drove)|\bodometer\b", re.I)
_PERSON_WORDS = {"me", "you", "him", "her", "them", "us"}
#: Links that read the same from either end.
_MUTUAL = {"next to", "beside", "near", "by", "with"}


def _now_ms(origin: float) -> int:
    return round((time.time() - origin) * 1000)


class Core:
    def __init__(self, robot, motion, eyes, memory, missions, bus, settings: Settings,
                 introduce: Callable[[str], dict] | None = None, *, brain: Brain | None = None,
                 voice: Voice | None = None, data_dir: Path | None = None) -> None:
        self.robot = robot
        self.motion = motion
        self.eyes = eyes
        self.memory = memory
        self.missions = missions
        self.bus = bus
        self.settings = settings
        self.introduce = introduce
        self.brain = brain or Brain()
        self.agent = Agent(self.brain, settings.persona_text())
        self.ear = Ear(self.brain.client, self.brain.model)
        self.voice = voice or Voice(synth=self.brain.speech)
        self.voice.voice = settings.voice
        self.voice.volume = settings.volume
        self.wake = WakeMatcher([settings.wake_word])
        self.listener = Listener(self._on_utterance, self._on_listener_event,
                                 threshold=settings.vad_threshold, end_pause_s=settings.end_pause_s)
        data = data_dir or ROOT / "data"
        self.facts = tools.Facts(data / "facts.json")
        self.timers = tools.Timers(on_done=lambda t: self._jobs.put(("timer", t.label)))

        self.ignored: list[dict] = []
        self.follow_until = 0.0
        self.muted = False
        self._turns: list[dict] = []
        self._turns_lock = threading.Lock()
        self._history_since = 0.0
        self._jobs: queue.Queue = queue.Queue()
        self._ear_jobs: queue.Queue = queue.Queue()
        self._abort = threading.Event()
        self._closed = threading.Event()
        self._speaking = 0
        self._speak_lock = threading.Lock()
        self._busy = False
        self._ptt = False
        self._mic_sink = None
        self._mic_lock = threading.Lock()
        self._voice_state = {"state": "idle", "heard": ""}
        self._driven = 0.0
        self._last_xy: tuple[float, float] | None = None
        self._seq = itertools.count(1)
        for target, name in ((self._turn_worker, "turns"), (self._ear_worker, "ear"), (self._odometer, "odometer")):
            threading.Thread(target=target, name=name, daemon=True).start()

    # ── Public ──────────────────────────────────────────────────────────────

    @property
    def turns(self) -> list[dict]:
        """The most recent turn records, newest last."""
        with self._turns_lock:
            return list(self._turns)

    def turn(self, turn_id: str) -> dict | None:
        with self._turns_lock:
            return next((t for t in self._turns if t["id"] == turn_id), None)

    @property
    def voice_state(self) -> dict:
        return dict(self._voice_state)

    def submit(self, text: str, source: str = "typed", meta: dict | None = None) -> str:
        """Queue a turn. Returns its id at once; the answer arrives as turn.* events."""
        text = " ".join(str(text or "").split())[:MAX_TEXT]
        turn_id = self._new_id()
        if not text:
            return turn_id
        if self._is_stop(text):
            self._stop_now(turn_id, text, source)
            return turn_id
        self._jobs.put(("turn", turn_id, text, source, meta or {}))
        return turn_id

    def say(self, text: str, wait: bool = True) -> None:
        """Speak a line in his voice and show it as his (`contracts.Speaker`, for missions)."""
        text = " ".join(str(text or "").split())
        if not text:
            return
        if wait:
            self._line_turn(self._new_id(), "", "mission", text, "neutral")
        else:
            threading.Thread(target=self._line_turn, args=(self._new_id(), "", "mission", text, "neutral"),
                             daemon=True).start()

    def reset(self) -> None:
        """Forget the conversation so far (not the facts he was told to remember)."""
        self.agent.reset()
        self._history_since = time.time()

    def warm(self) -> bool:
        """Load the model, touch each of its jobs once, and say plainly what is missing."""
        ok = self.brain.warm()
        if ok:
            try:
                self.ear.warm_up()
                self.voice.warm()
                self.agent.plan("Hello.")
                self.agent.last = None
            except Exception as e:  # noqa: BLE001
                log.warning("warm-up step failed: %s", e)
        else:
            self.bus.publish("notice", level="bad",
                             text="The model isn't answering. Start Ollama and pull lfm3-omni, then retry.")
        if not self.listener.hands_free:
            self.bus.publish("notice", level="warn", text=self.listener.why)
        return ok

    def close(self) -> None:
        self._closed.set()
        self._abort.set()
        self.timers.close()
        self.agent.close()
        self.listener.set_enabled(False)
        self._jobs.put(None)
        self._ear_jobs.put(None)

    def apply_settings(self, patch: dict) -> list[str]:
        """Validate, save and apply a settings patch. Returns the names that changed."""
        changed = self.settings.update(patch)
        s = self.settings
        if "voice" in changed:
            self.voice.voice = s.voice
        if "volume" in changed:
            self.voice.volume = s.volume
        if "wake_word" in changed:
            self.wake = WakeMatcher([s.wake_word])
        if {"vad_threshold", "end_pause_s"} & set(changed):
            self.listener.configure(s.vad_threshold, s.end_pause_s)
        if "persona" in changed:
            self.agent.persona = s.persona_text()
        return changed

    # ── Audio in (from /ws/audio) ───────────────────────────────────────────

    def attach_audio(self, sink) -> Callable[[], None]:
        detach_speaker = self.voice.attach(sink)

        def detach():
            with self._mic_lock:
                if self._mic_sink is sink:
                    self.listener.reset_capture()
                    self._ptt = False
                    self._mic_sink = None
                detach_speaker()

        return detach

    def _claim_microphone(self, sink) -> None:
        if self._mic_sink is not sink:
            self.listener.reset_capture()
            self._ptt = False
            self._mic_sink = sink
            self.voice.prefer(sink)

    def hear(self, pcm: bytes, *, sink) -> None:
        with self._mic_lock:
            if self._mic_sink is None:
                self._claim_microphone(sink)
            if self._mic_sink is sink:
                self.listener.feed(pcm)

    def push_to_talk(self, down: bool, *, sink) -> None:
        with self._mic_lock:
            if down:
                self._claim_microphone(sink)
            if self._mic_sink is not sink or self._ptt == down:
                return
            self._ptt = down
            if down:
                self.listener.ptt_start()
            else:
                self.listener.ptt_stop()

    def set_muted(self, muted: bool) -> None:
        self.muted = muted
        self._update_listening()

    # ── Hearing ─────────────────────────────────────────────────────────────

    def _update_listening(self) -> None:
        self.listener.set_enabled(not self.muted and self._speaking == 0)

    def _on_listener_event(self, event: str) -> None:
        if event == "hearing" and not self._busy:
            self._set_voice("listening", "")
        elif event == "idle" and self._voice_state["state"] == "listening":
            self._set_voice("idle", "")

    def _on_utterance(self, audio: np.ndarray, meta: dict) -> None:
        # Called on the socket's thread: hand off to the ear thread.
        self._set_voice("thinking", "")
        self._ear_jobs.put((audio, meta))

    def _ear_worker(self) -> None:
        while not self._closed.is_set():
            job = self._ear_jobs.get()
            if job is None:
                return
            audio, meta = job
            started = time.time()
            try:
                text = self.ear.transcribe(audio)
            except Exception as e:  # noqa: BLE001 — model down: as if nothing was said
                log.warning("transcription failed: %s", e)
                text = ""
            meta = {**meta, "stt_s": round(time.time() - started, 3)}
            text = " ".join(text.split())[:MAX_TEXT]
            if text and self._is_stop(text):
                self._stop_now(self._new_id(), text, "voice")
                continue
            command = self._gate(text, meta)
            if command is None:
                if not self._busy:
                    self._set_voice("idle", "")
                continue
            self._set_voice("thinking", command or text)
            if command == "":
                self._jobs.put(("summons", self._new_id(), text, "voice", meta))
            else:
                self._jobs.put(("turn", self._new_id(), command, "voice", meta))

    def _gate(self, text: str, meta: dict) -> str | None:
        """Was this said to Noir? Returns the request, "" for a bare summons, None if not."""
        text = text.strip()
        if not text:
            return None
        command = self.wake.match(text)
        if meta.get("push_to_talk") or time.time() < self.follow_until:
            return text if command is None else command
        if command is None:
            # Kept in memory only (never written to disk) so the Lab can show near misses.
            self.ignored.append({"text": text, "near": round(self.wake.nearest(text), 2), "at": time.time()})
            del self.ignored[:-MAX_IGNORED_KEPT]
        return command

    def _is_stop(self, text: str) -> bool:
        command = self.wake.match(text)
        return bool(STOP_WORDS.match(text) or (command and STOP_WORDS.match(command)))

    def _stop_now(self, turn_id: str, text: str, source: str) -> None:
        """The fast path: wheels and missions stop now, without the model, then he says so."""
        # Raised first: the turn in progress sees it the moment its move returns, so it ends
        # without a line. Set after the wheels, it lost that race and the turn went on to
        # write "I got 0.3 m in and stopped" over the top of "Stopped.".
        self._abort.set()
        try:
            self.motion.stop(latch=True)
        except Exception as e:  # noqa: BLE001
            log.warning("motion.stop failed: %s", e)
        try:
            self.missions.stop()
        except Exception as e:  # noqa: BLE001
            log.warning("missions.stop failed: %s", e)
        self._abort.set()        # again: a turn that was queued may have started while the missions stopped
        # Anything queued behind the stop is dropped: "stop" means stop.
        kept = []
        while True:
            try:
                job = self._jobs.get_nowait()
            except queue.Empty:
                break
            if job and job[0] in ("turn", "summons"):
                self.bus.publish("turn.end", id=job[1], total_ms=0, first_sound_ms=None)
            else:
                kept.append(job)
        for job in kept:
            self._jobs.put(job)
        self._jobs.put(("stop", turn_id, text, source, {}))

    # ── The worker ──────────────────────────────────────────────────────────

    def _turn_worker(self) -> None:
        while not self._closed.is_set():
            job = self._jobs.get()
            if job is None:
                return
            kind = job[0]
            self._busy = True
            self._abort.clear()
            try:
                if kind == "turn":
                    self._run_turn(*job[1:])
                elif kind == "stop":
                    _, turn_id, text, source, _meta = job
                    self._line_turn(turn_id, text, source, "Stopped.", "alert",
                                    steps=[{"key": "stop", "kind": "tool", "label": "Stop",
                                            "detail": "wheels and missions stopped", "status": "done"}])
                elif kind == "summons":
                    _, turn_id, text, source, _meta = job
                    self._line_turn(turn_id, text, source, random.choice(SUMMONED_LINES), "neutral")
                elif kind == "timer":
                    label = job[1]
                    line = random.choice(TIMER_LINES).format(label=f"{label} " if label else "",
                                                             for_label=f" for your {label}" if label else "")
                    self._line_turn(self._new_id(), "", "timer", line, "alert")
            except Exception as e:  # noqa: BLE001 — one bad turn must not kill the worker
                log.exception("turn failed")
                self.bus.publish("notice", level="bad", text=f"A turn failed: {type(e).__name__}: {e}"[:200])
            finally:
                self._busy = False
                self.follow_until = time.time() + self.settings.follow_up_s
                if not self._ptt and self._voice_state["state"] != "listening":
                    self._set_voice("idle", "")

    # ── A turn ──────────────────────────────────────────────────────────────

    def _new_record(self, turn_id: str, text: str, source: str, origin: float) -> dict:
        return {"id": turn_id, "ts": origin, "text": text, "source": source, "say": "", "mood": "neutral",
                "steps": [], "checks": [], "look": None, "first_sound_ms": None, "total_ms": 0,
                "plan": None, "results": [], "did": [], "error": None}

    def _step(self, rec: dict, origin: float, key: str, kind: str, label: str, status: str,
              ms: int | None = None, detail: str = "", **extra: Any) -> None:
        """Add or update one row of the turn and tell the browser (same key updates the row)."""
        row = next((s for s in rec["steps"] if s["key"] == key), None)
        if row is None:
            row = {"key": key, "kind": kind, "label": label, "detail": "", "status": status,
                   "start_ms": _now_ms(origin), "ms": None, "tokens": None, "raw": None}
            rec["steps"].append(row)
        row.update({"label": label, "status": status, **extra})
        if detail:
            row["detail"] = str(detail)[:300]
        if ms is not None:
            row["ms"] = ms
        elif status != "run" and row["ms"] is None:
            row["ms"] = max(0, _now_ms(origin) - row["start_ms"])
        self.bus.publish("turn.step", id=rec["id"], step={k: row[k] for k in
                                                          ("key", "kind", "label", "detail", "status", "ms")})

    def _run_turn(self, turn_id: str, text: str, source: str, meta: dict) -> None:
        origin = meta.get("ended_at") or time.time()
        rec = self._new_record(turn_id, text, source, origin)
        self._keep(rec)
        self.brain.turn_started()
        try:
            self.bus.publish("turn.start", id=turn_id, text=text, source=source)
            if source == "voice" and meta.get("stt_s") is not None:
                self._step(rec, origin, "ear", "ear", "Transcribe", "done", round(meta["stt_s"] * 1000), text)
            self._set_voice("thinking", text)
            step = self._stepper(rec, origin)

            if _ASKS_REPEAT.search(text):
                # "Say that again?": say exactly that again. Asking the model gets a new line,
                # and with nothing said yet the planners took "again" for a move to repeat.
                mood, say = self._last_said() or ("neutral", NOTHING_SAID)
                line = Line(mood, say, True, [], [])
            else:
                running = self._running()
                target = self._cancel_target(rec, running) if CANCEL_REFERENCE.fullmatch(text.strip()) else None
                plan = self.agent.plan(text, running=running, cancel_target=target,
                                       on_step=lambda key, label, status, ms=None, detail="":
                                       step(key, "plan", label, status, ms, detail))
                self._file_model_steps(rec, origin, plan.steps)
                rec["plan"] = plan.to_dict()
                results, did, scene = self._act(rec, origin, text, plan)
                rec["results"], rec["did"] = results, did
                if self._abort.is_set():
                    rec["say"] = ""
                    return
                line = self.agent.speak(
                    text, context="" if any(r.startswith("haven't seen ") for r in results) else self._context(),
                    memory=list(self.facts.facts), results=results,
                    did=", then ".join(did), scene=scene, mood=plan.mood, known=self._known_names(),
                    on_step=lambda key, label, status, ms=None, detail="": step(key, "line", label, status, ms,
                                                                               detail))
                self._file_model_steps(rec, origin, line.steps)
                if self._abort.is_set():             # Stop arrived while the line was being written
                    rec["say"] = ""
                    return
                rec["checks"] = line.checks
                failed = [c for c in line.checks if not c["passed"]]
                note = ("fell back to a plain line" if line.fallback
                        else f"rewrote once: {failed[0]['note']}" if failed else "all passed")
                self._step(rec, origin, "check", "check", "Checks", "fail" if line.fallback else "done", 0, note)
                self.agent.remember(text, line.mood, line.say, "; ".join(did + results))
            rec["say"], rec["mood"] = line.say, line.mood
            self.bus.publish("turn.say", id=turn_id, text=line.say, mood=line.mood)
            self._speak(rec, origin, line.say)
        finally:
            self.brain.turn_done()
            rec["total_ms"] = _now_ms(origin)
            self.bus.publish("turn.end", id=turn_id, total_ms=rec["total_ms"], first_sound_ms=rec["first_sound_ms"])

    def _stepper(self, rec: dict, origin: float):
        def step(key, kind, label, status, ms=None, detail=""):
            self._step(rec, origin, key, kind, label, status, ms, detail)
        return step

    def _file_model_steps(self, rec: dict, origin: float, steps: list[dict]) -> None:
        """Copy each model call's raw output, tokens and real start time into the record."""
        for s in steps:
            row = next((r for r in rec["steps"] if r["key"] == s["key"]), None)
            if row is None:
                continue
            row["raw"], row["tokens"] = s.get("raw"), s.get("tokens")
            if s.get("started"):
                row["start_ms"] = max(0, round((s["started"] - origin) * 1000))
            if s.get("guard"):
                row["guard"] = s["guard"]

    def _line_turn(self, turn_id: str, text: str, source: str, say: str, mood: str,
                   steps: list[dict] | None = None) -> None:
        """A turn with a fixed line and no model: a summons, a timer, a stop, a mission's words."""
        origin = time.time()
        rec = self._new_record(turn_id, text, source, origin)
        self._keep(rec)
        self.brain.turn_started()
        try:
            self.bus.publish("turn.start", id=turn_id, text=text, source=source)
            for s in steps or []:
                self._step(rec, origin, s["key"], s["kind"], s["label"], s["status"], 0, s.get("detail", ""))
            rec["say"], rec["mood"] = say, mood
            self.bus.publish("turn.say", id=turn_id, text=say, mood=mood)
            self._speak(rec, origin, say)
        finally:
            self.brain.turn_done()
            rec["total_ms"] = _now_ms(origin)
            self.bus.publish("turn.end", id=turn_id, total_ms=rec["total_ms"], first_sound_ms=rec["first_sound_ms"])

    def _speak(self, rec: dict, origin: float, say: str) -> None:
        if not say or self._abort.is_set():
            return
        with self._speak_lock:
            self._speaking += 1
        self._update_listening()
        self._set_voice("speaking", "")
        self._step(rec, origin, "voice", "voice", "Speak", "run")
        try:
            started = time.time()
            spoken = self.voice.speak(say, rec["id"], self._abort)
            if spoken.first_audio_s is not None:
                rec["first_sound_ms"] = round((started + spoken.first_audio_s - origin) * 1000)
            detail = spoken.error or f"{spoken.audio_s:g} s of audio"
            self._step(rec, origin, "voice", "voice", "Speak", "fail" if spoken.error and not spoken.sentences
                       else "done", None, detail)
        finally:
            with self._speak_lock:
                self._speaking -= 1
            self.follow_until = time.time() + self.settings.follow_up_s
            self._update_listening()

    def _keep(self, rec: dict) -> None:
        with self._turns_lock:
            self._turns.append(rec)
            del self._turns[:-MAX_TURNS_KEPT]

    def _last_said(self) -> tuple[str, str] | None:
        if not self.agent.history:
            return None
        _, mood, say = self.agent.history[-1]
        return mood, say

    # ── Doing things, in the order that makes sense ─────────────────────────

    def _cancel_target(self, rec: dict, running: list[str]) -> dict | None:
        """Resolve 'it' from one actual action in the preceding turn, including its timer ID."""
        previous = next((r for r in reversed(self.turns) if r["id"] != rec["id"]), None)
        if not previous or previous["ts"] < self._history_since:
            return None
        steps = [s for s in previous["steps"] if s["kind"] in ("move", "look", "tool")]
        if len(steps) != 1 or steps[0]["status"] != "done":
            return None
        step = steps[0]
        ids = step.get("timer_ids", [])
        if len(ids) == 1:
            return {"do": "cancel_timer", "amount": 0.0, "text": "", "timer_id": ids[0]}
        mission = step["key"].removeprefix("skill.")
        if mission in MISSION_WORDS and mission in running:
            return {"do": "stop_mission", "amount": 0.0, "text": mission}
        return None

    def _act(self, rec: dict, origin: float, text: str, plan: Plan) -> tuple[list[str], list[str], str]:
        """Run the plan. Returns (results he must state, moves that went as asked, the scene)."""
        results: list[str] = []
        did: list[str] = []
        scene = ""
        skills = {s["do"]: s for s in plan.skills}
        if CANCEL_REFERENCE.fullmatch(text.strip()) and not (plan.tools or skills):
            return [CANCEL_CLARIFY], [], ""

        for i, a in enumerate(plan.tools):
            label = a["do"].replace("_", " ").capitalize()
            self._step(rec, origin, f"tool.{a['do']}", "tool", label, "run")
            timer_ids: list[int] = []
            result = self._tool(a, text, timer_ids)
            self._step(rec, origin, f"tool.{a['do']}", "tool", label, "done", None, result,
                       **({"timer_ids": timer_ids} if timer_ids else {}))
            if result:
                results.append(result)
        sensed = self._facts_asked_for(text)
        if sensed:
            self._step(rec, origin, "tool.sensors", "tool", "Read sensors", "done", 0, "; ".join(sensed))
            results += sensed

        # Before the wheels: stop a mission, learn a face while the person is in view, recall.
        for name in ("stop_mission", "remember_person", "recall"):
            if name in skills and not self._abort.is_set():
                results.append(self._skill(rec, origin, skills[name], text))

        for i, s in enumerate(plan.wheels):
            if self._abort.is_set():
                break
            phrase, ok = self._move(rec, origin, i, s)
            (did if ok else results).append(phrase)
            if not ok:
                break                                # the rest of a sequence no longer makes sense

        # After the wheels: look where he ended up, then start a mission.
        if "look" in skills and (_ASKS_TIME.search(text) or _ASKS_DAY.search(text)):
            del skills["look"]                       # the clock is read, not looked at
        if "look" in skills and not self._abort.is_set():
            scene_or_result = self._look(rec, origin, skills["look"], text)
            if scene_or_result.startswith("no picture"):
                results.append(scene_or_result)
            else:
                scene = scene_or_result
        for name in ("who_is_here", *MISSION_WORDS):
            if name in skills and not self._abort.is_set():
                results.append(self._skill(rec, origin, skills[name], text))
        return [r for r in results if r], did, scene

    _VECTORS = {"forward": (1, 0), "back": (-1, 0), "slide_left": (0, -1), "slide_right": (0, 1)}

    def _move(self, rec: dict, origin: float, i: int, s: dict) -> tuple[str, bool]:
        do, amount = s["do"], float(s["amount"])
        key = f"move.{i}"
        if do == "stop":
            self._step(rec, origin, key, "move", "Stop", "run")
            self.motion.stop(latch=False)
            self._step(rec, origin, key, "move", "Stop", "done", None, "stopped")
            return "stopped", True
        label = tools.describe_step(do, amount).capitalize()
        self._step(rec, origin, key, "move", label, "run")
        try:
            if do in self._VECTORS:
                fwd, right = self._VECTORS[do]
                result = self.motion.move("noir", forward_m=fwd * amount, right_m=right * amount, label=label,
                                          cancel=self._abort)
            else:
                result = self.motion.turn("noir", amount if do == "turn_left" else -amount, label=label,
                                          cancel=self._abort)
        except Exception as e:  # noqa: BLE001 — the arbiter should not raise, but a turn must survive it
            log.warning("move failed: %s", e)
            result = MoveResult(ok=False, asked=amount, unit=tools.MOVES[do][2], reason="failed")
        if not isinstance(result, MoveResult):
            result = MoveResult(ok=False, asked=amount, reason="failed")
        phrase = tools.move_phrase(do, amount, result)
        ok = bool(result.ok) and not result.reason
        self._step(rec, origin, key, "move", label, "done" if ok else "fail", None, phrase,
                   result=result.to_dict())
        return phrase, ok

    def _look(self, rec: dict, origin: float, skill: dict, text: str) -> str:
        """A fresh frame now, never a cached caption. Returns the scene in words, or a result."""
        look = self._fresh_look(rec, origin, skill.get("text") or text)
        if look is None:
            return "no picture: the camera isn't sending frames"
        return describe_scene(look.scene, look.answer)

    def _fresh_look(self, rec: dict, origin: float, question: str):
        self._step(rec, origin, "look", "look", "Look", "run")
        try:
            look = self.eyes.look(question)
        except Exception as e:  # noqa: BLE001
            log.warning("look failed: %s", e)
            look = None
        if look is None:
            self._step(rec, origin, "look", "look", "Look", "fail", None, "no picture")
            return None
        rec["look"] = {"frame_id": look.frame_id, "scene": look.scene.to_dict()}
        scene = describe_scene(look.scene, look.answer)
        self._step(rec, origin, "look", "look", "Look", "done", round(look.took_ms) if look.took_ms else None, scene,
                   frame_id=look.frame_id)
        return look

    def _skill(self, rec: dict, origin: float, s: dict, text: str) -> str:
        do, arg = s["do"], (s.get("text") or "").strip()
        label = do.replace("_", " ").capitalize()
        key = f"skill.{do}"
        self._step(rec, origin, key, "tool", label, "run")
        try:
            result = self._who_in_view(rec, origin) if do == "who_is_here" else self._run_skill(do, arg, text)
        except Exception as e:  # noqa: BLE001 — a broken part must not end the conversation
            log.warning("%s failed: %s", do, e)
            result = f"couldn't {label.lower()}: something went wrong"
        failed = result.startswith(("couldn't", "can't", "no picture"))
        self._step(rec, origin, key, "tool", label, "fail" if failed else "done", None, result)
        return result

    def _who_in_view(self, rec: dict, origin: float) -> str:
        faces = self.eyes.faces()
        known = list(dict.fromkeys(f.name for f in faces if f.name))
        strangers = sum(1 for f in faces if not f.name)
        if not faces:
            # A back, silhouette, or distant person may have no detectable face.
            # Use the current picture for presence; identity stays with the face recognizer.
            count = (rec.get("look") or {}).get("scene", {}).get("people", 0)
            if count <= 0:
                look = self._fresh_look(rec, origin, "Is a person visible in this frame? Answer yes, no, or unclear.")
                if look is None:
                    return "no picture: the camera isn't sending frames"
                count = look.scene.people
                answer = (look.answer or "").strip().lower()
                if count == 0 and re.match(r"^no\b", answer):
                    return "nobody in view"
                if count <= 0 and re.match(r"^yes\b", answer):
                    return "in view: someone I don't recognize"
                if count <= 0 or re.match(r"^no\b", answer):
                    return "I can't tell whether anyone is in this picture"
            strangers = count
        parts = known + ([f"{_count_words(strangers)} {'person' if strangers == 1 else 'people'} "
                          f"I don't know"] if strangers else [])
        return "in view: " + (" and ".join(parts) if len(parts) <= 2 else ", ".join(parts[:-1]) + " and " + parts[-1])

    def _run_skill(self, do: str, arg: str, text: str) -> str:
        if do == "recall":
            query = arg or text
            h = self.memory.last_seen(query)
            if h is None:
                return f"haven't seen {query}"
            out = f"last saw {h.label} {tools.when_phrase(h.ts)}"
            if h.place:
                out += f", place: {h.place}"
            near = self._seen_with(h.label)
            if near:
                out += f", it was {near}"
            if h.caption:
                out += f" ({h.caption})"
            return out
        if do == "remember_person":
            if not arg:
                return "couldn't learn a face: I need a name first"
            if self.introduce is None:
                return f"can't learn {arg}'s face right now"
            r = self.introduce(arg) or {}
            if not r.get("ok"):
                return f"couldn't store {arg}'s face: {r.get('why') or 'no face in view'}"
            got, wanted = r.get("captured"), r.get("wanted")
            return f"stored {arg}'s face" + (f" ({got} of {wanted} pictures)" if got and wanted else "")
        if do == "stop_mission":
            running = self._running()
            if CANCEL_REFERENCE.fullmatch(text.strip()):
                if arg not in running:
                    return "that mission has already ended"
                self.missions.stop(arg)
                return "stopped " + MISSION_WORDS[arg][1]
            self.missions.stop()
            return f"stopped {' and '.join(MISSION_WORDS.get(n, ('', n.replace('_', ' ')))[1] for n in running)}" \
                if running else "stopped: no mission was running"
        if do in MISSION_WORDS:
            params: dict = {}
            if do == "follow" and arg and arg.lower() not in _PERSON_WORDS:
                params["person"] = arg
            if do in ("patrol", "detective") and arg:
                params["route"] = arg
            r = self.missions.start(do, **params) or {}
            what = MISSION_WORDS[do][0].format(who=params.get("person", "you"),
                                               route=f" the {arg} route" if params.get("route") else "")
            if r.get("ok"):
                return f"I'm now {what}"          # first person: "started following you" got turned around
            return f"couldn't start {what}: {r.get('why') or 'it would not start'}"
        return ""

    # ── Tools ───────────────────────────────────────────────────────────────

    def _tool(self, a: dict, said: str, timer_ids: list[int]) -> str:
        """Run one tool; the returned sentence is what he then tells the user.

        Numbers and names the user actually said beat the ones the model wrote: a small model
        copies values from its examples ("pick a number from 1 to 100" came back as 42)."""
        do, amount, text = a["do"], a.get("amount") or 0, a.get("text") or ""
        if do == "set_timer":
            heard = tools.parse_duration(said)
            seconds = heard or amount or tools.parse_duration(text)
            label = tools.strip_duration(text)
            timer, err = self.timers.set(seconds, label)
            if not timer:
                return f"couldn't set the timer: {err}; ask how long it should be" if err == "no duration given" \
                    else f"couldn't set the timer: {err}"
            timer_ids.append(timer.id)
            return f"timer set{' for ' + timer.label if timer.label else ''}: {tools.say_duration(timer.seconds)}"
        if do == "cancel_timer":
            before = self.timers.active()
            if re.fullmatch(r"(?:please )?(?:cancel|stop|delete|remove) (?:my |the |that |this )?"
                            r"(?:timer|alarm)(?:,? please)?[.!?]*", said.strip(), re.I):
                text = ""
            if text.lower() in ("all", "every", "everything", "all timers") and not re.search(
                    r"\b(?:all|every|everything)\b", said, re.I):
                text = ""
            gone = self.timers.cancel(text, timer_id=a.get("timer_id"))
            if a.get("timer_id") is not None and not gone:
                return "that timer is no longer running"
            if not before:
                return "there were no timers to cancel"
            if not gone:
                return f"not sure which timer to cancel; running: {self.timers.describe()}"
            return "cancelled " + ", ".join(f"the {t.label} timer" if t.label else "the timer" for t in gone)
        if do == "check_timers":
            active = self.timers.active()
            timer_ids.extend(t.id for t in active)
            return self.timers.describe(active)
        if do == "remember":
            return self.facts.remember(text)
        if do == "forget":
            out = self.facts.forget(text)
            if out.startswith("nothing matching") and said:
                out = self.facts.forget(re.sub(r"^\W*(please\W+)?forget\W+", "", said, flags=re.I))
            return out
        if do == "calculate":
            return tools.calculate(text)
        if do == "flip_coin":
            return tools.flip_coin()
        if do == "roll_dice":
            return tools.roll_dice(tools.biggest_number(said) or amount or tools.biggest_number(text) or 6)
        if do == "pick_number":
            return tools.pick_number(tools.biggest_number(said) or amount or tools.biggest_number(text) or 10)
        if do in ("volume_up", "volume_down"):
            step = 0.25 if do == "volume_up" else -0.25
            self.apply_settings({"volume": self.settings.volume + step})
            return f"volume is now {round(self.settings.volume * 100)}%"
        return ""

    def _facts_asked_for(self, text: str) -> list[str]:
        """The clock, the date, the battery, the range ahead and the distance driven, when
        asked: read from the clock and the sensors, never the model's guess."""
        from datetime import datetime

        now, out = datetime.now(), []
        if _ASKS_TIME.search(text):
            out.append(f"the time is {tools.clock(now)}")
        if _ASKS_DAY.search(text):
            out.append(f"today is {now.strftime('%A')} {now.day} {now.strftime('%B')}")
        s = self._sensors()
        subject = report_question(text)
        if subject == "activity":
            missions = self.missions.state().get("running", [])
            if missions:
                activities = []
                for mission in missions:
                    params = mission.get("params") or {}
                    name = mission.get("name", "")
                    route = params.get("route")
                    activity = MISSION_WORDS.get(name, (name.replace("_", " "),))[0]
                    activities.append(activity.format(who=params.get("person") or "you",
                                                      route=f" along {route}" if route else "").split(":")[0])
                out.append("I'm currently " + " and ".join(activities))
            elif s.charging:
                out.append("I'm charging on the dock")
            elif s.speed > 0.01:
                out.append("I'm moving right now")
            else:
                out.append("I'm here listening, ready for your next request")
        elif subject:
            out.append(self._recent_action(subject == "last_move"))
        if _ASKS_BATTERY.search(text):
            out.append("no battery reading right now" if s.battery_pct is None else
                       f"battery is at {round(s.battery_pct)}%{' and charging' if s.charging else ''}")
        if _ASKS_RANGE.search(text):
            out.append("no range reading right now" if s.range_m is None else
                       f"the nearest thing ahead is {tools.number(s.range_m)} m away")
        if not subject and _ASKS_DRIVEN.search(text):
            line = f"driven {tools.number(self._driven, 1)} m since I started"
            if s.odom_ok:
                line += f", and I'm {tools.number(math.hypot(s.x, s.y), 1)} m from where I started"
            out.append(line)
        return out

    def _recent_action(self, movement_only: bool) -> str:
        """Read the last completed action from its execution record, including refusals."""
        for rec in reversed(self.turns):
            if rec["ts"] < self._history_since:
                break
            for step in reversed(rec["steps"]):
                if step["status"] not in ("done", "fail") or not step["detail"]:
                    continue
                if step["kind"] == "move" and step.get("result"):
                    return step["detail"]
                if not movement_only and step["kind"] in ("move", "look", "tool") and step["key"] != "tool.sensors":
                    return step["detail"]
        return ("I haven't recorded a wheel move in this conversation" if movement_only else
                "I haven't recorded an action in this conversation")

    def _context(self) -> str:
        s = self._sensors()
        bits = [tools.now_phrase()]
        if s.battery_pct is not None:
            bits.append(f"Battery {round(s.battery_pct)}%{' and charging' if s.charging else ''}.")
            if s.battery_pct < LOW_BATTERY_PCT and not s.charging:
                bits.append("Your battery is LOW: you want your dock.")
        if s.range_m is not None:
            bits.append(f"The nearest thing ahead is {tools.number(s.range_m)} m away.")
        if s.odom_ok:
            bits.append(f"You have driven {tools.number(self._driven, 1)} m since you were switched on."
                        if self._driven >= 0.05 else "You have not moved since you were switched on.")
        try:
            running = [MISSION_WORDS.get(n, (n.replace("_", " "),))[0].format(who="someone", route="").split(":")[0]
                       for n in self._running()]
        except Exception:  # noqa: BLE001
            running = []
        if running:
            bits.append(f"You are busy {' and '.join(running)}.")
        if self.timers.active():
            bits.append(f"Timers running: {self.timers.describe()}.")
        return " ".join(bits)

    def _running(self) -> list[str]:
        """The missions running now, by name."""
        try:
            return [m["name"] for m in (self.missions.state() or {}).get("running", []) if m.get("name")]
        except Exception:  # noqa: BLE001
            return []

    def _seen_with(self, label: str) -> str:
        """What memory links the thing to ("next to lamp"), when the store keeps such links."""
        things, thing = getattr(self.memory, "things", None), getattr(self.memory, "thing", None)
        if not callable(things) or not callable(thing):
            return ""
        try:
            row = next((t for t in things() if t.get("label") == label), None)
            links = (thing(row["id"]) or {}).get("connections", []) if row else []
        except Exception:  # noqa: BLE001 — a search extra must never cost the answer
            return ""
        out = []
        for c in links:
            other, pred = (c.get("other") or {}).get("label"), c.get("predicate")
            if not other or not pred or pred == "seen with":
                continue
            # "mug next to lamp" read from the lamp's side is still "next to"; "keys on rug" is not "on".
            out.append(f"{pred} {other}" if c.get("direction") == "out" or pred in _MUTUAL else f"with {other}")
        return " and ".join(dict.fromkeys(out[:3]))

    def _known_names(self) -> list[str]:
        try:
            return list(self.memory.known_names())
        except Exception:  # noqa: BLE001
            return []

    def _sensors(self) -> Sensors:
        try:
            return self.robot.sensors() or Sensors()
        except Exception:  # noqa: BLE001 — robot off
            return Sensors()

    # ── The odometer: how far he has driven, for "how far have you gone?" ───

    def _odometer(self) -> None:
        while not self._closed.wait(0.25):
            self._odometer_tick(self._sensors())

    def _odometer_tick(self, s: Sensors) -> None:
        if not s.odom_ok:
            self._last_xy = None
            return
        if self._last_xy is not None:
            step = math.hypot(s.x - self._last_xy[0], s.y - self._last_xy[1])
            if step < 0.5:                # a jump is a reset or a glitch, not driving
                self._driven += step
        self._last_xy = (s.x, s.y)

    # ── Helpers ─────────────────────────────────────────────────────────────

    def _new_id(self) -> str:
        return f"{next(self._seq)}-{uuid.uuid4().hex[:6]}"

    def _set_voice(self, state: str, heard: str) -> None:
        new = {"state": state, "heard": heard}
        if new != self._voice_state:
            self._voice_state = new
            self.bus.publish("voice", state=state, heard=heard)


def describe_scene(scene, answer: str | None = None) -> str:
    """A look in words for the line: caption, things, people, hazard, and the answer if any."""
    bits = []
    if scene.caption:
        bits.append(scene.caption.rstrip("."))
    if scene.objects:
        bits.append("things: " + ", ".join(scene.objects))
    bits.append(f"people: {scene.people}")
    if scene.hazard and scene.hazard != "none":
        bits.append(f"hazard: {scene.hazard}")
    if answer:
        bits.append(f"answer to the question: {answer.rstrip('.')}")
    return "; ".join(bits)


def _count_words(n: int) -> str:
    return {1: "one", 2: "two", 3: "three", 4: "four", 5: "five"}.get(n, str(n))

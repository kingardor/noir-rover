"""DEVELOPMENT AID ONLY: a stand-in for the app's server, for building and testing the web UI.

It serves `web/` and answers every request in docs/API.md with canned data (Alice, Bob and the
mug live here, never in `web/`), streams a drawn camera picture on /ws/video and a scripted
event stream on /ws/events. The real app must never import this file.

    uv run python -m tests.ui.dev_server --port 8013

Scenarios for screenshots: POST /dev/scenario/{name} with name one of
stopped, blocked, asking, lowbattery, listening, signal_lost, speaking, empty, reset.
"""

from __future__ import annotations

import argparse
import asyncio
import io
import json
import math
import struct
import time
import wave
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from PIL import Image, ImageDraw, ImageFilter

WEB = Path(__file__).resolve().parents[2] / "web"
GEARS = {"fine": (0.22, 3.0), "cruise": (0.25, 4.0), "boost": (1.4, 10.0)}


def now() -> float:
    return time.time()


def at(hours_ago: float) -> float:
    return now() - hours_ago * 3600


# ── The drawn camera picture ──────────────────────────────────────────────────────────────
W, H = 960, 540
# Where things sit in the drawn picture, in fractions of the frame (also used for crops).
PLACES = {
    "mug": (0.30, 0.68, 0.44, 0.89),
    "person": (0.63, 0.17, 0.72, 0.58),
    "face": (0.655, 0.18, 0.705, 0.30),
    "door": (0.58, 0.08, 0.80, 0.70),
    "chair": (0.02, 0.40, 0.24, 0.86),
    "dock": (0.86, 0.80, 0.99, 0.97),
    "blinds": (0.05, 0.05, 0.30, 0.34),
    "plant": (0.84, 0.36, 0.98, 0.78),
}


def draw_scene(tint: tuple[int, int, int] = (0, 0, 0)) -> Image.Image:
    img = Image.new("RGB", (W, H), (14, 14, 17))
    d = ImageDraw.Draw(img)
    for y in range(0, int(H * 0.62)):  # wall
        v = 26 - int(12 * y / (H * 0.62))
        d.line([(0, y), (W, y)], fill=(v + tint[0], v + tint[1], v + 2 + tint[2]))
    for y in range(int(H * 0.62), H):  # floor
        v = 18 + int(22 * (y - H * 0.62) / (H * 0.38))
        d.line([(0, y), (W, y)], fill=(v + 6, v + 3, v))
    x1, y1, x2, y2 = [int(a * b) for a, b in zip(PLACES["door"], (W, H, W, H))]
    d.rectangle([x1, y1, x2, y2], fill=(196, 160, 104))  # the lit doorway
    d.polygon([(x1, y2), (x2, y2), (x2 + 60, H), (x1 - 40, H)], fill=(80, 64, 44))
    px1, py1, px2, py2 = [int(a * b) for a, b in zip(PLACES["person"], (W, H, W, H))]
    d.rounded_rectangle([px1 + 6, py1 + 60, px2 - 6, py2], radius=18, fill=(22, 20, 22))
    d.ellipse([px1 + 14, py1 + 6, px2 - 14, py1 + 60], fill=(24, 22, 24))
    bx1, by1, bx2, by2 = [int(a * b) for a, b in zip(PLACES["blinds"], (W, H, W, H))]
    for i in range(by1, by2, 9):
        d.line([(bx1, i), (bx2, i)], fill=(70, 74, 86), width=4)
    cx1, cy1, cx2, cy2 = [int(a * b) for a, b in zip(PLACES["chair"], (W, H, W, H))]
    d.rounded_rectangle([cx1 + 20, cy1, cx2 - 30, cy1 + 120], radius=12, fill=(34, 34, 40))
    d.rectangle([cx1 + 10, cy1 + 120, cx2 - 10, cy1 + 150], fill=(40, 40, 46))
    d.line([(cx1 + 60, cy1 + 150), (cx1 + 60, cy2)], fill=(50, 50, 56), width=8)
    mx1, my1, mx2, my2 = [int(a * b) for a, b in zip(PLACES["mug"], (W, H, W, H))]
    d.rounded_rectangle([mx1 + 30, my1 + 20, mx2 - 40, my2 - 10], radius=10, fill=(214, 210, 200))
    d.arc([mx2 - 56, my1 + 40, mx2 - 16, my1 + 80], 270, 90, fill=(214, 210, 200), width=8)
    kx1, ky1, kx2, ky2 = [int(a * b) for a, b in zip(PLACES["dock"], (W, H, W, H))]
    d.rounded_rectangle([kx1, ky1, kx2, ky2], radius=8, fill=(30, 32, 36), outline=(90, 96, 110), width=3)
    lx1, ly1, lx2, ly2 = [int(a * b) for a, b in zip(PLACES["plant"], (W, H, W, H))]
    d.rectangle([lx1 + 30, ly2 - 60, lx2 - 30, ly2], fill=(60, 44, 36))
    d.ellipse([lx1, ly1, lx2, ly2 - 50], fill=(30, 46, 38))
    return img.filter(ImageFilter.GaussianBlur(1.2))


BASE = draw_scene()


def jpeg(img: Image.Image, quality: int = 72) -> bytes:
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=quality)
    return buf.getvalue()


def live_frame(t: float) -> bytes:
    img = BASE.copy()
    d = ImageDraw.Draw(img)
    # a slow flicker in the doorway so the picture visibly moves
    v = int(8 * math.sin(t * 2))
    x1, y1, x2, _ = [int(a * b) for a, b in zip(PLACES["door"], (W, H, W, H))]
    d.rectangle([x1, y1, x2, y1 + 6], fill=(200 + v, 164 + v, 108))
    d.text((12, H - 22), time.strftime("%H:%M:%S", time.localtime(t)), fill=(120, 120, 130))
    return jpeg(img)


# Saved frames: frame_id -> what is in it (a place name from PLACES) and a tint.
FRAMES = {101: "mug", 102: "person", 103: "door", 104: "chair", 105: "dock", 106: "blinds",
          107: "plant", 108: "face", 109: "mug", 110: "mug", 111: "mug", 112: "person"}


# ── Canned data (the only place Alice and Bob live) ───────────────────────────────────────
def thing(id_, kind, label, first_h, last_h, count, place, frame_id):
    return {"id": id_, "kind": kind, "label": label, "first_seen": at(first_h), "last_seen": at(last_h),
            "count": count, "place": place, "frame_id": frame_id}


def make_things():
    return [
        thing(1, "thing", "Mug", 50, 0.6, 9, "study floor", 101),
        thing(2, "person", "Alice", 160, 0.6, 14, "doorway", 102),
        thing(3, "thing", "Doorway", 170, 0.55, 41, "study", 103),
        thing(4, "thing", "Desk chair", 170, 0.7, 38, "study", 104),
        thing(5, "thing", "Dock", 170, 0.1, 22, "study", 105),
        thing(6, "thing", "Blinds", 170, 0.7, 30, "window", 106),
        thing(7, "thing", "Plant", 120, 25, 27, "hallway", 107),
        thing(8, "event", "Alice came in", 0.6, 0.6, 1, "doorway", 112),
        thing(9, "event", "Mug first seen", 50, 50, 1, "study floor", 109),
    ]


EDGES = [
    {"a": 1, "b": 4, "predicate": "next to", "count": 9, "last_ts": at(0.6)},
    {"a": 1, "b": 2, "predicate": "left by", "count": 2, "last_ts": at(0.6)},
    {"a": 2, "b": 3, "predicate": "came through", "count": 6, "last_ts": at(0.6)},
    {"a": 6, "b": 4, "predicate": "behind", "count": 4, "last_ts": at(0.7)},
    {"a": 7, "b": 3, "predicate": "near", "count": 3, "last_ts": at(25)},
    {"a": 5, "b": 4, "predicate": "near", "count": 2, "last_ts": at(0.1)},
    {"a": 8, "b": 2, "predicate": "about", "count": 1, "last_ts": at(0.6)},
    {"a": 9, "b": 1, "predicate": "about", "count": 1, "last_ts": at(50)},
]


def sighting(id_, hours, kind, label, caption, frame_id, place, score=None):
    return {"id": id_, "ts": at(hours), "kind": kind, "label": label, "caption": caption,
            "frame_id": frame_id, "place": place, "x": 1.2, "y": 0.4, "score": score}


def make_settings():
    return {"voice": "male-british-english", "volume": 0.6, "wake_word": "Noir",
            "persona": "You are Noir, a rover with a detective's patience. Dry, brief, first person. "
                       "You report what you saw, not what you guess.",
            "top_speed": 0.25, "stop_distance": 0.3, "agency": "ask", "greet": True,
            "face_threshold": 0.35, "turn_sign": "left", "camera": "drawn room",
            "voices": ["male-british-english", "male-american-english", "female-british-english",
                       "female-american-english"]}


AVAILABLE = [
    {"name": "follow", "title": "Follow", "about": "Keep one person in frame and stay close.", "new": False,
     "params": {"person": "Alice", "distance_m": 0.8}},
    {"name": "patrol", "title": "Patrol", "about": "Drive a route saved on the robot and note what changed.",
     "new": False, "params": {"route": "Evening round"}},
    {"name": "look_around", "title": "Look around", "about": "Turn a full circle and write down what's there.",
     "new": False, "params": {"frames": 8}},
    {"name": "sentry", "title": "Sentry", "about": "Watch while nobody's home. Message you if something changes.",
     "new": True, "params": {"after_min": 20, "send_to": "phone"}},
    {"name": "detective", "title": "Detective", "about": "A slow patrol, narrated out loud. Fills the casebook.",
     "new": True, "params": {"route": "Evening round"}},
    {"name": "hide_and_seek", "title": "Hide and seek", "about": "Counts to thirty, then comes to find you.",
     "new": True, "params": {"count": 30}},
]


class Dev:
    """Everything the fake app knows. One instance, mutated by requests and scenarios."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.empty = False
        self.sensors = {"range_m": 0.82, "battery_pct": 78.0, "charging": False, "full": False, "x": 3.41,
                        "y": 1.02, "heading_deg": 127.0, "odom_ok": True, "speed": 0.0, "yaw_rate": 0.0,
                        "tilt_deg": 0.4, "ts": now(), "battery_left_s": 6600}
        self.link = {"kind": "sim", "connected": True, "camera": True, "frame_age": 0.04, "latency_ms": 12.0,
                     "detail": ""}
        self.motion = {"wheel": None, "latched": False, "blocked": False, "range_m": 0.82, "gear": "cruise",
                       "agency": "ask", "action": None, "asking": None}
        self.voice = {"state": "idle", "heard": ""}
        self.settings = make_settings()
        self.running: list[dict] = []
        self.routes = [{"name": "Evening round", "saved": "19 Nov"}, {"name": "Morning lap", "saved": "21 Nov"}]
        self.things = make_things()
        self.people = [
            {"id": 1, "name": "Alice", "known": True, "first_seen": at(160), "last_seen": at(0.6), "count": 14,
             "photos": 5, "best_match": 0.71, "frame_id": 108},
            {"id": 2, "name": "Bob", "known": True, "first_seen": at(150), "last_seen": at(50), "count": 3,
             "photos": 0, "best_match": 0.64, "frame_id": None},
            {"id": 3, "name": None, "known": False, "first_seen": at(1.1), "last_seen": at(1.1), "count": 1,
             "photos": 0, "best_match": None, "frame_id": None},
        ]
        self.introduce = {"captured": 0, "wanted": 5}
        self.turns = [
            {"id": "t1", "ts": at(0.3), "text": "Noir, whose mug is that?",
             "say": "Yours. Third night running it's been left on the floor. Half empty, gone cold.",
             "mood": "dry", "total_ms": 1610},
        ]
        self.drive_until = 0.0
        self.video_paused_until = 0.0
        self.diary_written: dict[str, dict] = {}

    def state(self) -> dict:
        return {"robot": "sim", "link": self.link, "sensors": self.sensors, "motion": self.motion,
                "voice": self.voice, "missions": self.missions(), "model": {"name": "lfm3-omni", "ready": True},
                "settings": self.settings, "version": "dev"}

    def missions(self) -> dict:
        avail = [dict(a) for a in AVAILABLE]
        return {"running": self.running, "available": avail, "routes": self.routes,
                "last_run": None if self.empty else {
                    "name": "Evening round", "ts": at(0.5), "distance_m": 14.0, "seconds": 250,
                    "trail": [[0.0, 0.0], [0.8, 1.9], [2.9, 1.1], [4.3, 1.5], [5.4, 1.1], [4.7, 0.5], [3.4, 0.9],
                              [0.0, 0.0]],
                    "notes": [
                        {"n": 1, "x": 0.8, "y": 1.9, "ts": at(0.5), "place": "Desk", "text": "mug on the floor again"},
                        {"n": 2, "x": 2.9, "y": 1.1, "ts": at(0.49), "place": "Study door", "text": "Alice came in"},
                        {"n": 3, "x": 4.3, "y": 1.5, "ts": at(0.48), "place": "Hallway", "text": "nothing new"},
                        {"n": 4, "x": 5.4, "y": 1.1, "ts": at(0.47), "place": "Window", "text": "blinds down"},
                    ]}}


dev = Dev()


# ── Event fan-out ─────────────────────────────────────────────────────────────────────────
class Hub:
    def __init__(self) -> None:
        self.queues: set[asyncio.Queue] = set()
        self.audio: set[WebSocket] = set()

    def publish(self, type_: str, **data) -> None:
        ev = {"type": type_, "ts": now(), **data}
        for q in list(self.queues):
            if q.qsize() < 500:
                q.put_nowait(ev)


hub = Hub()


def publish_motion() -> None:
    hub.publish("motion", state=dev.motion)


def wav_tone(seconds: float = 0.5, freq: float = 220.0, rate: int = 24000) -> bytes:
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        n = int(seconds * rate)
        w.writeframes(b"".join(struct.pack("<h", int(3000 * math.sin(2 * math.pi * freq * i / rate)
                                                     * min(1, i / 800, (n - i) / 800))) for i in range(n)))
    return buf.getvalue()


async def speak(turn_id: str, sentences: list[str]) -> None:
    for seq, _ in enumerate(sentences):
        for ws in list(hub.audio):
            try:
                await ws.send_text(json.dumps({"type": "audio", "id": turn_id, "seq": seq, "sample_rate": 24000}))
                await ws.send_bytes(wav_tone(0.35, 200 + 30 * seq))
            except Exception:  # noqa: BLE001
                hub.audio.discard(ws)
    for ws in list(hub.audio):
        try:
            await ws.send_text(json.dumps({"type": "audio_end", "id": turn_id}))
        except Exception:  # noqa: BLE001
            hub.audio.discard(ws)


async def run_turn(text: str, source: str = "typed", turn_id: str | None = None) -> str:
    turn_id = turn_id or f"t{int(now() * 1000)}"
    hub.publish("voice", state="thinking", heard="")
    hub.publish("turn.start", id=turn_id, text=text, source=source)
    await asyncio.sleep(0.15)
    hub.publish("turn.step", id=turn_id, step={"key": "look", "kind": "look", "label": "Looking at the camera",
                                                "detail": "", "status": "run", "ms": None})
    await asyncio.sleep(0.25)
    hub.publish("turn.step", id=turn_id, step={"key": "look", "kind": "look", "label": "Looked at the camera",
                                                "detail": "", "status": "done", "ms": 212})
    hub.publish("turn.step", id=turn_id, step={"key": "recall", "kind": "recall",
                                                "label": "Searched memory for “mug”", "detail": "3 hits",
                                                "status": "done", "ms": 18})
    say = "Same mug, same spot. I'd leave it."
    hub.publish("turn.say", id=turn_id, text=say, mood="dry")
    hub.publish("voice", state="speaking", heard="")
    await speak(turn_id, [say])
    await asyncio.sleep(0.6)
    hub.publish("turn.end", id=turn_id, total_ms=1240, first_sound_ms=980)
    hub.publish("voice", state="idle", heard="")
    dev.turns.insert(0, {"id": turn_id, "ts": now(), "text": text, "say": say, "mood": "dry", "total_ms": 1240})
    return turn_id


def demo_burst() -> list[dict]:
    """What a fresh page sees right away: who is in view, a look, and the conversation so far."""
    if dev.empty:
        return []
    t = now()
    evs = [
        {"type": "faces", "ts": t, "faces": [{"name": "Alice", "score": 0.71, "ts": t, "box": {
            "label": "Alice", "x1": 0.63, "y1": 0.17, "x2": 0.72, "y2": 0.58, "kind": "person", "score": 0.71}}]},
        {"type": "look", "ts": t, "look": {"frame_id": 101, "ts": t, "scene": {
            "caption": "A mug on the floor near a desk chair.", "objects": ["mug", "desk chair"], "people": 1,
            "hazard": "none", "relations": []}, "answer": None, "took_ms": 212},
         "boxes": [{"label": "Mug", "x1": 0.30, "y1": 0.68, "x2": 0.44, "y2": 0.89, "kind": "thing", "score": None}]},
        {"type": "turn.start", "ts": t, "id": "t1", "text": "Noir, whose mug is that?", "source": "voice"},
        {"type": "turn.step", "ts": t, "id": "t1", "step": {"key": "look", "kind": "look",
                                                           "label": "Looked at the camera", "detail": "",
                                                           "status": "done", "ms": 212}},
        {"type": "turn.step", "ts": t, "id": "t1", "step": {"key": "recall", "kind": "recall",
                                                           "label": "Searched memory for “mug”",
                                                           "detail": "3 hits", "status": "done", "ms": 18}},
        {"type": "turn.say", "ts": t, "id": "t1", "mood": "dry",
         "text": "Yours. Third night running it's been left on the floor. Half empty, gone cold."},
        {"type": "turn.end", "ts": t, "id": "t1", "total_ms": 1610, "first_sound_ms": 1330},
        {"type": "turn.start", "ts": t, "id": "t2", "text": "Go take a closer look.", "source": "voice"},
        {"type": "turn.step", "ts": t, "id": "t2", "step": {"key": "move", "kind": "move",
                                                           "label": "Driving forward 0.50 m",
                                                           "detail": "0.19 / 0.50", "status": "run", "ms": None}},
    ]
    return evs


# ── Background loops ──────────────────────────────────────────────────────────────────────
async def telemetry_loop() -> None:
    while True:
        await asyncio.sleep(0.2)
        s = dev.sensors
        s["ts"] = now()
        if now() > dev.drive_until and s["speed"]:
            s["speed"] = 0.0
            s["yaw_rate"] = 0.0
            if dev.motion["wheel"] == "you":
                dev.motion["wheel"] = None
                publish_motion()
        act = dev.motion.get("action")
        if act and act.get("progress", 0) < 1 and not dev.motion["latched"]:
            act["done"] = round(min(act["asked"], act["done"] + 0.002), 3)
            act["progress"] = act["done"] / act["asked"]
        if now() < dev.video_paused_until:
            continue
        hub.publish("telemetry", sensors=s, link=dev.link)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    task = asyncio.create_task(telemetry_loop())
    yield
    task.cancel()


app = FastAPI(lifespan=lifespan)


def bad(why: str, status: int = 400) -> JSONResponse:
    return JSONResponse({"ok": False, "why": why}, status_code=status)


async def body(request: Request) -> dict:
    try:
        return await request.json()
    except Exception:  # noqa: BLE001
        return {}


# ── Sockets ───────────────────────────────────────────────────────────────────────────────
@app.websocket("/ws/events")
async def ws_events(ws: WebSocket) -> None:
    await ws.accept()
    q: asyncio.Queue = asyncio.Queue()
    hub.queues.add(q)
    await ws.send_text(json.dumps({"type": "hello", "ts": now(), "state": dev.state()}))
    for ev in demo_burst():
        await ws.send_text(json.dumps(ev))

    async def pump() -> None:
        while True:
            ev = await q.get()
            await ws.send_text(json.dumps(ev))

    sender = asyncio.create_task(pump())
    try:
        while True:
            msg = json.loads(await ws.receive_text())
            kind = msg.get("type")
            if kind == "ping":
                await ws.send_text(json.dumps({"type": "pong", "t": msg.get("t")}))
            elif kind == "drive":
                if dev.motion["latched"]:
                    continue
                lin, turn = GEARS[dev.motion["gear"]]
                fwd = float(msg.get("forward", 0))
                if dev.motion["blocked"] and fwd > 0:
                    fwd = 0.0
                dev.sensors["speed"] = round(abs(fwd) * lin, 2)
                dev.sensors["yaw_rate"] = round(float(msg.get("turn_left", 0)) * turn * 10, 1)
                dev.sensors["heading_deg"] = (dev.sensors["heading_deg"] + float(msg.get("turn_left", 0)) * 2) % 360
                dev.drive_until = now() + 0.4
                if dev.motion["wheel"] != "you":
                    dev.motion["wheel"] = "you"
                    publish_motion()
            elif kind == "stop":
                do_stop()
            elif kind == "gear" and msg.get("gear") in GEARS:
                dev.motion["gear"] = msg["gear"]
                publish_motion()
    except (WebSocketDisconnect, RuntimeError, ValueError):
        pass
    finally:
        sender.cancel()
        hub.queues.discard(q)


@app.websocket("/ws/video")
async def ws_video(ws: WebSocket) -> None:
    await ws.accept()
    try:
        while True:
            if now() >= dev.video_paused_until:
                t = now()
                await ws.send_bytes(struct.pack(">d", t) + live_frame(t))
            await asyncio.sleep(1 / 15)
    except (WebSocketDisconnect, RuntimeError):
        pass


@app.websocket("/ws/audio")
async def ws_audio(ws: WebSocket) -> None:
    await ws.accept()
    hub.audio.add(ws)
    heard = "Noir, go and see who's at the door"
    try:
        while True:
            msg = await ws.receive()
            if msg.get("type") == "websocket.disconnect":
                break
            if msg.get("text"):
                m = json.loads(msg["text"])
                if m.get("type") == "ptt" and m.get("down"):
                    dev.voice = {"state": "listening", "heard": ""}
                    hub.publish("voice", **dev.voice)
                    for i in range(1, len(heard.split()) + 1):
                        await asyncio.sleep(0.12)
                        hub.publish("voice", state="listening", heard=" ".join(heard.split()[:i]))
                elif m.get("type") == "ptt":
                    dev.voice = {"state": "idle", "heard": ""}
                    asyncio.create_task(run_turn(heard, "voice"))
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        hub.audio.discard(ws)


# ── State and driving ─────────────────────────────────────────────────────────────────────
def do_stop() -> None:
    dev.motion.update(latched=True, wheel=None, action=None)
    dev.sensors["speed"] = 0.0
    dev.running.clear()
    publish_motion()
    hub.publish("mission", state=dev.missions())


@app.get("/api/state")
def get_state():
    return dev.state()


@app.post("/api/stop")
def post_stop():
    do_stop()
    return {"ok": True}


@app.post("/api/release")
def post_release():
    dev.motion["latched"] = False
    publish_motion()
    return {"ok": True}


@app.post("/api/cancel")
def post_cancel():
    dev.motion["action"] = None
    if dev.motion["wheel"] == "noir":
        dev.motion["wheel"] = None
    publish_motion()
    return {"ok": True}


@app.post("/api/answer")
async def post_answer(request: Request):
    b = await body(request)
    dev.motion["asking"] = None
    if b.get("allow"):
        dev.motion["wheel"] = "noir"
        dev.motion["action"] = {"label": "Driving forward 1.50 m", "source": "noir", "progress": 0.0,
                                "done": 0.0, "asked": 1.5, "unit": "m"}
    publish_motion()
    return {"ok": True}


@app.post("/api/home")
def post_home():
    dev.motion.update(wheel="noir", action={"label": "Going back to the dock", "source": "noir", "progress": 0.0,
                                           "done": 0.0, "asked": 2.1, "unit": "m"})
    publish_motion()
    return {"ok": True}


@app.post("/robot/move")
def robot_move():
    return {"ok": True}


@app.post("/robot/stop")
def robot_stop():
    return {"ok": True}


# ── Talking ───────────────────────────────────────────────────────────────────────────────
@app.post("/api/say")
async def post_say(request: Request):
    text = str((await body(request)).get("text", "")).strip()
    if not text:
        return bad("Type something first.")
    turn_id = f"t{int(now() * 1000)}"
    asyncio.create_task(run_turn(text, "typed", turn_id))
    return {"ok": True, "id": turn_id}


@app.get("/api/turns")
def get_turns(limit: int = 20):
    return [] if dev.empty else dev.turns[:limit]


@app.get("/api/turns/{turn_id}")
def get_turn(turn_id: str):
    t = next((t for t in dev.turns if t["id"] == turn_id), None)
    if t is None:
        return bad("No such turn.", 404)
    steps = [
        ("hear", "hear", "Hear", 0, 180, 9, t["text"]),
        ("plan_move", "plan", "Plan the move", 180, 150, 6, '{"move": "stay"}'),
        ("plan_tools", "plan", "Plan the tools", 180, 140, 14, '{"tools": ["look", "recall"], "query": "mug"}'),
        ("mood", "plan", "Read the mood", 180, 120, 4, '{"mood": "curious"}'),
        ("look", "look", "Look", 330, 220, 41, '{"caption": "A mug on the floor near a desk chair."}'),
        ("recall", "tool", "Search memory", 330, 18, 0, '[{"label": "mug", "ts": 1764190440}]'),
        ("write", "write", "Write the line", 550, 330, 27, json.dumps({"say": t["say"], "mood": t["mood"]})),
        ("check", "check", "Check the line", 880, 4, 0, '{"passed": 4, "of": 4}'),
        ("voice", "voice", "Voice, first sound", 880, 450, 0, ""),
    ]
    return {"id": t["id"], "ts": t["ts"], "text": t["text"], "source": "voice", "say": t["say"], "mood": t["mood"],
            "steps": [{"key": k, "kind": kind, "label": lab, "detail": "", "start_ms": s, "ms": ms, "tokens": tok,
                       "raw": raw} for k, kind, lab, s, ms, tok, raw in steps],
            "checks": [{"name": "Numbers match the evidence", "passed": True, "note": ""},
                       {"name": "Names are ones he knows", "passed": True, "note": ""},
                       {"name": "No promise he can't keep", "passed": True, "note": ""},
                       {"name": "Not repeating himself", "passed": True, "note": ""}],
            "look": {"frame_id": 101, "scene": {"caption": "A mug on the floor near a desk chair. A person stands "
                                                           "in a lit doorway.",
                                                "objects": ["mug", "desk chair", "doorway"], "people": 1,
                                                "hazard": "none", "relations": [["mug", "next to", "desk chair"]]}},
            "first_sound_ms": 1330, "total_ms": t["total_ms"]}


@app.post("/api/turns/reset")
def reset_turns():
    dev.turns = []
    return {"ok": True}


# ── Memory ────────────────────────────────────────────────────────────────────────────────
def in_range(t: dict, rng: str) -> bool:
    limit = {"tonight": 12, "week": 7 * 24}.get(rng)
    return limit is None or t["last_seen"] >= at(limit)


@app.get("/api/memory/things")
def memory_things(range: str = "week", kinds: str = "thing,person,event"):  # noqa: A002
    if dev.empty:
        return []
    ks = set(kinds.split(","))
    items = [t for t in dev.things if t["kind"] in ks and in_range(t, range)]
    return sorted(items, key=lambda t: -t["last_seen"])


@app.get("/api/memory/graph")
def memory_graph(range: str = "week"):  # noqa: A002
    nodes = [] if dev.empty else [t for t in dev.things if in_range(t, range)]
    ids = {n["id"] for n in nodes}
    edges = [e for e in EDGES if e["a"] in ids and e["b"] in ids]
    return {"nodes": nodes, "edges": edges, "counts": {"sightings": 0 if dev.empty else 214,
                                                       "things": len([n for n in nodes if n["kind"] == "thing"]),
                                                       "people": len([n for n in nodes if n["kind"] == "person"]),
                                                       "since": at(170)}}


@app.get("/api/memory/things/{thing_id}")
def memory_thing(thing_id: int):
    t = next((t for t in dev.things if t["id"] == thing_id), None)
    if t is None:
        return bad("I don't have that any more.", 404)
    sightings = [sighting(1000 + i, h, t["kind"], t["label"], f"{t['label']} on the {t['place']}",
                          t["frame_id"] if i == 0 else [109, 110, 111][i % 3] if t["id"] == 1 else t["frame_id"],
                          t["place"]) for i, h in enumerate([0.6, 25, 26, 50])]
    conns = []
    for e in EDGES:
        if thing_id in (e["a"], e["b"]):
            other = next(o for o in dev.things if o["id"] == (e["b"] if e["a"] == thing_id else e["a"]))
            conns.append({"predicate": e["predicate"], "other": other, "note": f"{e['count']} times"})
    note = "Same mug, same spot, three nights. Somebody has a habit." if thing_id == 1 else None
    return {"thing": t, "sightings": sightings, "connections": conns, "note": note}


@app.get("/api/memory/search")
def memory_search(q: str = ""):
    ql = q.lower()
    hits = [sighting(2000 + t["id"], (now() - t["last_seen"]) / 3600, t["kind"], t["label"],
                     f"{t['label']} on the {t['place']}", t["frame_id"], t["place"], 0.62)
            for t in dev.things if any(w in t["label"].lower() for w in ql.split()) or ql in t["place"]]
    answer = f"Last saw the {hits[0]['label'].lower()} on the {hits[0]['place']}." if hits else None
    return {"hits": hits, "answer": answer}


@app.post("/api/memory/things/{thing_id}/forget")
def memory_forget(thing_id: int):
    dev.things = [t for t in dev.things if t["id"] != thing_id]
    return {"ok": True}


@app.get("/api/frames/{name}")
def frame(name: str, crop: str | None = None):
    try:
        frame_id = int(name.removesuffix(".jpg"))
    except ValueError:
        return bad("No such frame.", 404)
    place = FRAMES.get(frame_id)
    if place is None:
        return bad("No such frame.", 404)
    img = BASE
    box = crop.split(",") if crop else None
    if box is None:
        x1, y1, x2, y2 = PLACES[place]
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        half_w = max(x2 - x1, 0.12) * 0.8
        half_h = half_w * 16 / 9 * 3 / 4
        box = [cx - half_w, cy - half_h, cx + half_w, cy + half_h]
    try:
        fx1, fy1, fx2, fy2 = [min(1, max(0, float(v))) for v in box]
    except ValueError:
        return bad("Bad crop.")
    img = img.crop((int(fx1 * W), int(fy1 * H), max(int(fx2 * W), int(fx1 * W) + 2),
                    max(int(fy2 * H), int(fy1 * H) + 2)))
    return Response(jpeg(img, 80), media_type="image/jpeg")


# ── Casebook ──────────────────────────────────────────────────────────────────────────────
def day_str(days_ago: int) -> str:
    return time.strftime("%Y-%m-%d", time.localtime(now() - days_ago * 86400))


@app.get("/api/diary/days")
def diary_days():
    if dev.empty:
        return []
    rows = [(0, 4.2, 3, 1, True), (1, 6.8, 1, 2, True), (2, 3.1, 5, 1, True), (3, 0.0, 0, 0, False),
            (4, 9.4, 2, 2, True), (5, 5.0, 4, 1, True)]
    return [{"date": day_str(d), "distance_m": m, "new_things": n, "people": p, "has_entry": e}
            for d, m, n, p, e in rows]


def entry(date: str) -> dict:
    stats = {"distance_m": 4.2, "awake_s": 4320, "people": 1, "new_things": 3, "conversations": 6,
             "battery_used": 22}
    if date == day_str(3):
        return {"date": date, "empty": True, "stats": {**stats, "distance_m": 0.0, "people": 0, "new_things": 0,
                                                        "conversations": 0, "awake_s": 0, "battery_used": 0},
                "timeline": []}
    t0 = time.mktime(time.strptime(date, "%Y-%m-%d")) + 21 * 3600
    return {
        "date": date, "title": "The mug again.",
        "paragraphs": [
            {"text": "Left the dock at 21:02. The study was as I left it, apart from one mug. Third night running "
                     "it was on the floor by the desk chair. Same spot, half empty, cold.", "cites": [1, 2]},
            {"text": "At 21:14 Alice came to the doorway and asked whose mug it was. I said hers. She didn't argue. "
                     "I drove half a metre in for a closer look and stopped 0.3 m short.", "cites": [3, 4]},
            {"text": "I was back on the dock by 22:14. Nobody picked up the mug.", "cites": [5]},
        ],
        "cites": [{"n": 1, "frame_id": 105, "label": "Dock", "ts": t0 + 120},
                  {"n": 2, "frame_id": 101, "label": "Mug · floor", "ts": t0 + 540},
                  {"n": 3, "frame_id": 102, "label": "Alice · doorway", "ts": t0 + 840},
                  {"n": 4, "frame_id": 109, "label": "Mug · close", "ts": t0 + 960},
                  {"n": 5, "frame_id": 105, "label": "Dock", "ts": t0 + 4440}],
        "stats": stats,
        "timeline": [{"ts": t0 + 120, "text": "Left the dock", "cite": 1},
                     {"ts": t0 + 540, "text": "Looked around the study", "cite": 2},
                     {"ts": t0 + 840, "text": "Alice in the doorway", "cite": 3},
                     {"ts": t0 + 900, "text": "Asked about the mug", "cite": None},
                     {"ts": t0 + 960, "text": "Drove 0.5 m, stopped at 0.30 m", "cite": 4},
                     {"ts": t0 + 4440, "text": "Back on the dock", "cite": 5}],
        "written_at": t0 + 4500,
    }


@app.get("/api/diary")
def diary(date: str):
    return entry(date)


@app.post("/api/diary/write")
async def diary_write(request: Request):
    b = await body(request)
    await asyncio.sleep(0.4)
    return entry(b.get("date") or day_str(0))


@app.post("/api/diary/listen")
def diary_listen():
    return {"ok": True}


# ── People ────────────────────────────────────────────────────────────────────────────────
@app.get("/api/people")
def people():
    if dev.empty:
        return {"people": [], "recent": [], "threshold": dev.settings["face_threshold"],
                "greet": dev.settings["greet"]}
    recent = [{"name": "Alice", "ts": at(0.6), "place": "Study", "match": 0.71, "frame_id": 108},
              {"name": "Alice", "ts": at(0.7), "place": "Doorway", "match": 0.69, "frame_id": 102},
              {"name": None, "ts": at(1.1), "place": "Hallway", "match": None, "frame_id": None},
              {"name": "Bob", "ts": at(50), "place": "Hallway", "match": 0.64, "frame_id": None}]
    return {"people": dev.people, "recent": recent, "threshold": dev.settings["face_threshold"],
            "greet": dev.settings["greet"]}


@app.post("/api/people/introduce")
async def introduce(request: Request):
    name = str((await body(request)).get("name", "")).strip()
    if not name:
        return bad("Type their name first.")
    dev.introduce["captured"] = min(dev.introduce["wanted"], dev.introduce["captured"] + 1)
    return {"ok": True, "person": {"id": 9, "name": name}, **dev.introduce}


@app.post("/api/people/{pid}/name")
async def name_person(pid: int, request: Request):
    name = str((await body(request)).get("name", "")).strip()
    for p in dev.people:
        if p["id"] == pid:
            p.update(name=name, known=True)
    return {"ok": True}


@app.post("/api/people/{pid}/forget")
def forget_person(pid: int):
    dev.people = [p for p in dev.people if p["id"] != pid]
    return {"ok": True}


# ── Missions ──────────────────────────────────────────────────────────────────────────────
@app.get("/api/missions")
def missions():
    return dev.missions()


@app.post("/api/missions/{name}/start")
async def mission_start(name: str, request: Request):
    params = await body(request)
    if dev.motion["latched"]:
        return bad("Stop is on. Release it first.", 409)
    dev.running = [{"name": name, "since": now(), "status": "Starting", "params": params}]
    dev.motion["wheel"] = "mission"
    publish_motion()
    hub.publish("mission", state=dev.missions())
    return {"ok": True}


@app.post("/api/missions/{name}/stop")
def mission_stop(name: str):
    dev.running = [r for r in dev.running if r["name"] != name]
    if dev.motion["wheel"] == "mission":
        dev.motion["wheel"] = None
    publish_motion()
    hub.publish("mission", state=dev.missions())
    return {"ok": True}


@app.post("/api/routes/record")
async def record_route(request: Request):
    name = str((await body(request)).get("name", "")).strip()
    if not name:
        return bad("Give the route a name.")
    dev.routes.append({"name": name, "saved": time.strftime("%d %b")})
    return {"ok": True}


# ── Lab and Setup ─────────────────────────────────────────────────────────────────────────
@app.get("/api/lab")
def lab():
    return {"eyes": {"camera_age_ms": 41, "change_check_ms": 80, "caption_ms": 220, "skipped_pct": 86,
                     "search_ms": 18},
            "sensors": dev.sensors,
            "scorecard": {"driving": None, "conversation": None, "memory": None, "speech": None}}


@app.post("/api/evals/run")
async def evals_run():
    async def progress():
        await asyncio.sleep(0.8)
        hub.publish("notice", level="info", text="Evals started. This takes a few minutes.")
    asyncio.create_task(progress())
    return {"ok": True}


@app.get("/api/settings")
def get_settings():
    return dev.settings


@app.post("/api/settings")
async def post_settings(request: Request):
    b = await body(request)
    for k, v in b.items():
        if k in dev.settings and k != "persona":
            dev.settings[k] = v
    return dev.settings


def check(key, title, state, detail, reading="", actions=()):
    return {"key": key, "title": title, "state": state, "detail": detail, "reading": reading,
            "actions": [{"id": a, "label": lab} for a, lab in actions]}


@app.get("/api/setup")
def setup():
    computer = [check("model", "Model", "ready", "lfm3-omni is loaded and warm", "2.6 GB"),
                check("embed", "Memory search", "ready", "embeddinggemma is loaded", "0.7 GB"),
                check("mic", "Microphone", "ready", "Allowed in this browser"),
                check("speaker", "Speaker", "ready", "Volume 60%", "", [("speaker_test", "Test")]),
                check("pad", "Controller", "waiting", "No controller connected")]
    robot = [check("ros", "ROS environment", "ready", "ros_env found, Scout message types built"),
             check("name", "Robot name", "ready", "linaro-alip resolves to 10.42.0.1"),
             check("reach", "Robot reachable", "attention",
                   "No answer from 10.42.0.1. Is the USB-C cable in and the robot on?", "",
                   [("retry", "Try again")]),
             check("bridge", "Bridge", "waiting", "Starts when the robot answers"),
             check("body", "Camera, wheels and sensors", "waiting", "Checked once the bridge is up"),
             check("turn", "Turning direction", "waiting",
                   "Checked once on first connection: he turns a little and you confirm which way")]
    return {"computer": computer, "robot": robot, "ready": False}


@app.post("/api/setup/{action}")
async def setup_action(action: str):
    if action == "speaker_test":
        asyncio.create_task(speak(f"test{int(now())}", ["test"]))
    return {"ok": True}


@app.post("/api/sim/{action}")
async def sim_action(action: str, request: Request):
    b = await body(request)
    if action == "obstacle":
        ahead = float(b.get("ahead_m", 0.18))
        dev.sensors["range_m"] = ahead
        dev.motion.update(range_m=ahead, blocked=ahead < dev.settings["stop_distance"])
        publish_motion()
    elif action == "drain":
        dev.sensors["battery_pct"] = float(b.get("to_pct", 12))
        dev.sensors["battery_left_s"] = 600
    elif action == "drop_link":
        dev.video_paused_until = now() + float(b.get("seconds", 5))
    elif action == "reset":
        dev.reset()
        publish_motion()
    hub.publish("notice", level="info", text=f"Simulator: {action.replace('_', ' ')}.")
    return {"ok": True}


# ── Access ────────────────────────────────────────────────────────────────────────────────
@app.post("/api/pair/start")
def pair_start():
    return {"code": "482913", "address": "http://noir.local:8012", "expires": now() + 300}


@app.post("/api/pair")
def pair():
    return {"ok": True}


@app.get("/api/pair/devices")
def pair_devices():
    return []


@app.post("/api/pair/devices/{device_id}/forget")
def pair_forget(device_id: str):
    return {"ok": True}


# ── Scenarios, for screenshots ────────────────────────────────────────────────────────────
@app.post("/dev/scenario/{name}")
async def scenario(name: str):
    if name == "reset":
        dev.reset()
    elif name == "empty":
        dev.reset()
        dev.empty = True
    elif name == "stopped":
        do_stop()
    elif name == "blocked":
        dev.sensors["range_m"] = 0.18
        dev.motion.update(range_m=0.18, blocked=True)
    elif name == "asking":
        dev.motion.update(wheel="noir", asking={"id": "ask1",
                                                "text": "Drive 1.5 m into the hallway to look at the cat."})
    elif name == "lowbattery":
        dev.sensors.update(battery_pct=12.0, battery_left_s=600)
    elif name == "listening":
        dev.voice = {"state": "listening", "heard": "Noir, go and see who's at the"}
        hub.publish("voice", **dev.voice)
    elif name == "speaking":
        dev.voice = {"state": "speaking", "heard": ""}
        hub.publish("voice", **dev.voice)
    elif name == "acting":
        dev.motion.update(wheel="noir", action={"label": "Driving forward 0.50 m", "source": "noir",
                                                "progress": 0.38, "done": 0.19, "asked": 0.5, "unit": "m"})
    elif name == "signal_lost":
        dev.video_paused_until = now() + 30
    else:
        return bad("Unknown scenario.", 404)
    publish_motion()
    return {"ok": True}


app.mount("/", StaticFiles(directory=WEB, html=True), name="web")


def main() -> None:
    import uvicorn

    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--port", type=int, default=8013)
    a = p.parse_args()
    uvicorn.run(app, host="127.0.0.1", port=a.port, log_level="warning")


if __name__ == "__main__":
    main()

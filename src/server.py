"""The browser's way in: the Cockpit's files, three sockets and `/api` (contract: docs/API.md).

    uv run python -m src.server [--robot sim|scout] [--host 127.0.0.1] [--port 8012] [--lan]

- `/ws/video`  newest camera frame only. Each socket has a one-frame slot; a frame that arrives
               before the last one went out replaces it. Video is never queued.
- `/ws/events` every bus event, through a bounded queue per socket (a slow browser loses the
               oldest events, never holds up the robot), plus drive, stop, gear and ping in.
- `/ws/audio`  `src.audio.ws.audio_socket`.

Access. By default the app binds 127.0.0.1. Whatever the binding, a request that comes from
another page (its Origin is not this server) or names a host this computer isn't is refused,
so a website open in the same browser cannot drive the robot. With `--lan` the app listens on
every interface: this computer is always allowed, anyone else needs the pairing cookie, which a
six-digit code from `POST /api/pair/start` buys for five minutes. The page's own files and
`POST /api/pair` are open, so a phone can load the page and type the code.

Every failure is `{"ok": false, "why": "plain sentence"}` with a 4xx. No stack traces leave.
"""

from __future__ import annotations

import argparse
import asyncio
import dataclasses
import hashlib
import hmac
import ipaddress
import json
import logging
import secrets
import socket
import struct
import subprocess
import sys
import threading
import time
from contextlib import asynccontextmanager
from datetime import date as Date
from pathlib import Path
from typing import Any, Callable
from urllib.parse import urlparse

from fastapi import Depends, FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from starlette.exceptions import HTTPException as StarletteHTTPException

from src import diary
from src.audio.ws import audio_socket
from src.memory import local_date
from src.settings import ROOT

log = logging.getLogger("server")

WEB = ROOT / "web"
EVENTS_QUEUE = 256              # events waiting for one slow browser; the oldest go first
PAIR_COOKIE = "noir_pair"
CODE_TTL_S = 300.0
CODE_TRIES = 5                  # wrong codes before every open code is withdrawn
COOKIE_AGE_S = 365 * 24 * 3600
SEEN_SAVE_S = 60.0              # a paired phone's "last seen" is written at most this often
PROTECTED = ("/api/", "/robot/", "/ws/")
OPEN = {("POST", "/api/pair")}
THIS_COMPUTER_ONLY = ("/api/pair/start", "/api/pair/devices")
LOOPBACK_NAMES = {"localhost", "127.0.0.1", "::1"}
SIM_ACTIONS = ("obstacle", "clear", "drain", "drop_link", "room", "person", "reset")


class Refused(Exception):
    """A request we answer with a plain sentence and a 4xx."""

    def __init__(self, status: int, why: str, **extra: Any) -> None:
        super().__init__(why)
        self.status, self.why, self.extra = status, why, extra


def _refuse(status: int, why: str, **extra: Any) -> JSONResponse:
    return JSONResponse({"ok": False, "why": why, **extra}, status_code=status)


def _jsonable(value: Any) -> Any:
    """For json.dumps: dataclasses, numpy numbers, sets; pictures are never sent as text."""
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return dataclasses.asdict(value)
    if isinstance(value, (bytes, bytearray)):
        return None
    if isinstance(value, (set, frozenset, tuple)):
        return list(value)
    for attr in ("item", "tolist"):              # numpy scalars and arrays
        if hasattr(value, attr):
            try:
                return getattr(value, attr)()
            except Exception:  # noqa: BLE001
                break
    return str(value)


def _dumps(value: Any) -> str:
    return json.dumps(value, default=_jsonable)


def _json(value: Any, status: int = 200) -> Response:
    return Response(_dumps(value), status_code=status, media_type="application/json")


# ── Access ────────────────────────────────────────────────────────────────────────────────

def _host_only(host: str | None) -> str:
    """"192.168.1.5:8012" → "192.168.1.5"; "[::1]:8012" → "::1"."""
    if not host:
        return ""
    host = host.strip().lower()
    if host.startswith("["):
        return host[1:host.find("]")] if "]" in host else host[1:]
    return host.rsplit(":", 1)[0] if host.count(":") == 1 else host


def _is_loopback(addr: str | None) -> bool:
    try:
        return ipaddress.ip_address((addr or "").split("%")[0]).is_loopback
    except ValueError:
        return False


def _is_ip(text: str) -> bool:
    try:
        ipaddress.ip_address(text)
        return True
    except ValueError:
        return False


def lan_address() -> str:
    """This computer's address on the local network (no packet is sent)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def _this_computer_names() -> set[str]:
    names = set(LOOPBACK_NAMES)
    try:
        hostname = socket.gethostname().lower()
        names |= {hostname, hostname.split(".")[0], hostname.split(".")[0] + ".local"}
        names |= set(socket.gethostbyname_ex(hostname)[2])
    except OSError:
        pass
    names.add(lan_address())
    return names


class Access:
    """Who may use the app. `lan=False`: this computer only. `lan=True`: this computer, and
    phones holding the pairing cookie. Either way, other pages and foreign host names are refused."""

    def __init__(self, lan: bool = False, path: Path | None = None, port: int = 8012,
                 clock: Callable[[], float] = time.time, hosts: set[str] | None = None) -> None:
        self.lan = lan
        self.path = path or ROOT / "data" / "paired.json"
        self.port = port
        self.clock = clock
        self.hosts = {h.lower() for h in (hosts if hosts is not None else
                                          (_this_computer_names() if lan else LOOPBACK_NAMES))}
        # This computer's own addresses count as this computer, even when it opens the LAN URL.
        self.own_ips = {h for h in self.hosts if _is_ip(h)}
        self._lock = threading.Lock()
        self._codes: dict[str, float] = {}
        self._tries = 0
        self._devices: list[dict] = self._load()
        self._saved_at = 0.0

    # Paired devices, kept in data/paired.json. Only a hash of each cookie is stored.
    def _load(self) -> list[dict]:
        try:
            data = json.loads(self.path.read_text())
            return [d for d in data if isinstance(d, dict) and d.get("id") and d.get("token")]
        except (OSError, ValueError, TypeError):
            return []

    def _save(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.write_text(json.dumps(self._devices, indent=2))
            self._saved_at = self.clock()
        except OSError as e:
            log.warning("could not save paired devices: %s", e)

    @staticmethod
    def _hash(token: str) -> str:
        return hashlib.sha256(token.encode()).hexdigest()

    def devices(self) -> list[dict]:
        with self._lock:
            return [{k: d.get(k) for k in ("id", "name", "paired_at", "last_seen")} for d in self._devices]

    def forget(self, device_id: str) -> bool:
        with self._lock:
            before = len(self._devices)
            self._devices = [d for d in self._devices if d["id"] != device_id]
            if len(self._devices) == before:
                return False
            self._save()
            return True

    def _device(self, cookie: str | None) -> dict | None:
        if not cookie:
            return None
        digest = self._hash(cookie)
        with self._lock:
            for d in self._devices:
                if hmac.compare_digest(d["token"], digest):
                    now = self.clock()
                    d["last_seen"] = now
                    if now - self._saved_at > SEEN_SAVE_S:
                        self._save()
                    return d
        return None

    # Codes
    def start_code(self, scheme: str = "http") -> dict:
        code = f"{secrets.randbelow(10 ** 6):06d}"
        expires = self.clock() + CODE_TTL_S
        with self._lock:
            self._codes = {code: expires}            # one code at a time; a new one replaces it
            self._tries = 0
        return {"code": code, "address": f"{scheme}://{lan_address()}:{self.port}", "expires": expires}

    def pair(self, code: str, user_agent: str = "") -> tuple[str | None, str]:
        """(cookie, "") on success, (None, why) otherwise. A code works once."""
        code = "".join(ch for ch in str(code or "") if ch.isdigit())
        now = self.clock()
        with self._lock:
            self._codes = {c: t for c, t in self._codes.items() if t > now}
            if not self._codes:
                return None, "There is no code open. Show a new one in Setup on the computer."
            match = next((c for c in self._codes if hmac.compare_digest(c, code)), None)
            if match is None:
                self._tries += 1
                if self._tries >= CODE_TRIES:
                    self._codes.clear()
                    return None, "Too many wrong codes. Show a new one in Setup on the computer."
                return None, "That code isn't right."
            del self._codes[match]
            token = secrets.token_urlsafe(32)
            self._devices.append({"id": secrets.token_hex(4), "name": _device_name(user_agent),
                                  "token": self._hash(token), "paired_at": now, "last_seen": now})
            self._save()
        return token, ""

    def is_this_computer(self, client: str | None) -> bool:
        return _is_loopback(client) or (client or "") in self.own_ips

    # The rule, for requests and sockets alike
    def check(self, method: str, path: str, client: str | None, headers: Any, cookies: Any) -> tuple[int, str] | None:
        """None if allowed, else (status, why)."""
        if not path.startswith(PROTECTED):
            return None                               # the page's own files
        if _host_only(headers.get("host")) not in self.hosts:
            return 403, "This app only answers to this computer's own address."
        origin = headers.get("origin")
        if origin is not None and (origin == "null" or urlparse(origin).netloc.lower() != (headers.get("host") or "").lower()):
            return 403, "Requests from other pages are refused."
        if (headers.get("sec-fetch-site") or "") == "cross-site":
            return 403, "Requests from other pages are refused."
        if self.is_this_computer(client):
            return None
        if not self.lan:
            return 403, "Only this computer can use the app. Start it with --lan to pair a phone."
        if path.startswith(THIS_COMPUTER_ONLY):
            return 403, "Only the computer running the app can do that."
        if (method, path) in OPEN:
            return None
        if self._device(cookies.get(PAIR_COOKIE)) is None:
            return 401, "Pair this phone first: open Setup on the computer and show a pairing code."
        return None


def _device_name(user_agent: str) -> str:
    ua = user_agent or ""
    for needle, name in (("iPhone", "iPhone"), ("iPad", "iPad"), ("Android", "Android phone"),
                         ("Macintosh", "Mac"), ("Windows", "Windows computer"), ("Linux", "Linux computer")):
        if needle in ua:
            return name
    return "Phone"


# ── Sockets: fan-out from robot threads to the event loop ────────────────────────────────

class FrameSlot:
    """Holds at most one frame: a new one replaces one not yet sent. Loop thread only."""

    def __init__(self) -> None:
        self.frame = None
        self._ready = asyncio.Event()

    def put(self, frame) -> None:
        self.frame = frame
        self._ready.set()

    async def get(self):
        while True:
            await self._ready.wait()
            self._ready.clear()
            frame, self.frame = self.frame, None
            if frame is not None:
                return frame


class VideoFan:
    def __init__(self, robot) -> None:
        self.loop: asyncio.AbstractEventLoop | None = None
        self.slots: set[FrameSlot] = set()
        try:
            robot.on_frame(self._on_frame)
        except Exception:  # noqa: BLE001 — no camera: the socket simply stays quiet
            pass

    def _on_frame(self, frame) -> None:            # the robot's camera thread
        loop = self.loop
        if loop is None or not self.slots:
            return
        try:
            loop.call_soon_threadsafe(self._offer, frame)
        except RuntimeError:                       # the loop has closed
            pass

    def _offer(self, frame) -> None:
        for slot in list(self.slots):
            slot.put(frame)


class EventFan:
    def __init__(self, bus) -> None:
        self.loop: asyncio.AbstractEventLoop | None = None
        self.queues: set[asyncio.Queue] = set()
        self.unsubscribe = bus.subscribe(self._on_event)

    def _on_event(self, event: dict) -> None:      # any thread
        loop = self.loop
        if loop is None or not self.queues:
            return
        try:
            text = _dumps(event)
            loop.call_soon_threadsafe(self._offer, text)
        except (RuntimeError, TypeError, ValueError):
            pass

    def _offer(self, text: str) -> None:
        for q in list(self.queues):
            if q.full():
                try:
                    q.get_nowait()                 # a slow browser loses the oldest
                except asyncio.QueueEmpty:
                    pass
            q.put_nowait(text)


async def send_frame(ws: WebSocket, frame) -> None:
    """8 bytes of big-endian float64 timestamp, then the JPEG."""
    await ws.send_bytes(struct.pack(">d", float(frame.ts)) + frame.jpeg)


# ── Little helpers for the routes ────────────────────────────────────────────────────────

async def body(request: Request) -> dict:
    """The JSON body as a dict; {} when there is none."""
    raw = await request.body()
    if not raw.strip():
        return {}
    try:
        data = json.loads(raw)
    except (ValueError, UnicodeDecodeError):
        raise Refused(400, "That request isn't JSON I can read.")
    if not isinstance(data, dict):
        raise Refused(400, "That request isn't JSON I can read.")
    return data


def _num(data: dict, key: str, default: float | None = None) -> float:
    value = data.get(key, default)
    try:
        if isinstance(value, bool):
            raise TypeError
        out = float(value)
    except (TypeError, ValueError):
        raise Refused(400, f"{key} must be a number.")
    if out != out or out in (float("inf"), float("-inf")):
        raise Refused(400, f"{key} must be a number.")
    return out


def _date(value: str | None) -> str:
    if not value:
        return local_date(time.time())
    try:
        return Date.fromisoformat(str(value)).isoformat()
    except ValueError:
        raise Refused(400, "Dates look like 2026-11-26.")


def _scorecard() -> dict:
    """From evals/results/latest.json if the evals have run; nulls otherwise, never guesses."""
    out: dict = {k: None for k in ("driving", "conversation", "memory", "speech")}
    try:
        data = json.loads((ROOT / "evals" / "results" / "latest.json").read_text())
    except (OSError, ValueError):
        return out
    source = data.get("scorecard", data) if isinstance(data, dict) else {}
    for key in out:
        v = source.get(key) if isinstance(source, dict) else None
        if isinstance(v, dict) and "score" in v and "of" in v:
            out[key] = {"score": v.get("score"), "of": v.get("of"), "when": v.get("when", data.get("when"))}
    return out


# ── The app ───────────────────────────────────────────────────────────────────────────────

def create_app(noir, *, lan: bool = False, port: int = 8012, access: Access | None = None,
               start: bool = True) -> FastAPI:
    """The FastAPI app around a built `src.app.App`. `start` runs `noir.start()` / `close()`
    with the server's lifespan."""
    access = access or Access(lan=lan, path=noir.data_dir / "paired.json", port=port)
    events = EventFan(noir.bus)
    video = VideoFan(noir.robot)
    evals: dict = {"proc": None}

    @asynccontextmanager
    async def lifespan(_api: FastAPI):
        loop = asyncio.get_running_loop()
        events.loop = video.loop = loop
        if start:
            noir.start()
        try:
            yield
        finally:
            events.loop = video.loop = None
            if start:
                await asyncio.to_thread(noir.close)

    api = FastAPI(title="Noir", docs_url=None, redoc_url=None, openapi_url=None, lifespan=lifespan)
    api.state.noir, api.state.access = noir, access

    # ── Errors: a plain sentence, never a stack trace ─────────────────────────────────

    @api.exception_handler(Refused)
    async def _refused(_request: Request, e: Refused):
        return _refuse(e.status, e.why, **e.extra)

    @api.exception_handler(RequestValidationError)
    async def _invalid(_request: Request, _e: RequestValidationError):
        return _refuse(400, "That request isn't in a shape I understand.")

    @api.exception_handler(StarletteHTTPException)
    async def _http(_request: Request, e: StarletteHTTPException):
        why = {404: "There's nothing at that address.", 405: "That address doesn't take that kind of request."}
        return _refuse(e.status_code if 400 <= e.status_code < 500 else 400,
                       why.get(e.status_code, "That request can't be answered."))

    @api.exception_handler(Exception)
    async def _crash(_request: Request, e: Exception):
        log.exception("request failed")
        return _refuse(500, "Something went wrong on my side. It's in the app's log.")

    # ── Access and caching ────────────────────────────────────────────────────────────

    @api.middleware("http")
    async def _guard(request: Request, call_next):
        refused = access.check(request.method, request.url.path, request.client.host if request.client else None,
                               request.headers, request.cookies)
        if refused:
            return _refuse(*refused)
        response = await call_next(request)
        path = request.url.path
        if path == "/" or path.endswith((".html", ".js", ".css")):
            # A few small local files: always revalidate, so an edit shows on reload.
            response.headers["Cache-Control"] = "no-cache"
        elif path.startswith("/api/") and "cache-control" not in response.headers:
            response.headers["Cache-Control"] = "no-store"
        return response

    async def ws_allowed(ws: WebSocket) -> bool:
        refused = access.check("GET", ws.url.path, ws.client.host if ws.client else None, ws.headers, ws.cookies)
        if refused:
            await ws.close(code=4401 if refused[0] == 401 else 4403)
            return False
        return True

    # ── Sockets ───────────────────────────────────────────────────────────────────────

    @api.websocket("/ws/video")
    async def ws_video(ws: WebSocket) -> None:
        if not await ws_allowed(ws):
            return
        await ws.accept()
        slot = FrameSlot()
        video.slots.add(slot)
        first = noir._safe(noir.robot.frame)
        if first is not None:
            slot.put(first)

        async def pump() -> None:
            while True:
                await send_frame(ws, await slot.get())

        task = asyncio.create_task(pump())
        try:
            while True:
                msg = await ws.receive()
                if msg.get("type") == "websocket.disconnect":
                    break
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            video.slots.discard(slot)
            task.cancel()

    @api.websocket("/ws/events")
    async def ws_events(ws: WebSocket) -> None:
        if not await ws_allowed(ws):
            return
        await ws.accept()
        q: asyncio.Queue = asyncio.Queue(maxsize=EVENTS_QUEUE)
        events.queues.add(q)
        try:
            hello = {"type": "hello", "ts": time.time(), "state": await asyncio.to_thread(noir.state)}
            await ws.send_text(_dumps(hello))
        except Exception:  # noqa: BLE001 — the socket went away while the state was read
            events.queues.discard(q)
            return

        async def pump() -> None:
            while True:
                await ws.send_text(await q.get())

        task = asyncio.create_task(pump())
        try:
            while True:
                try:
                    msg = json.loads(await ws.receive_text())
                except ValueError:
                    continue
                if isinstance(msg, dict):
                    await _inbound(ws, msg)
        except (WebSocketDisconnect, RuntimeError, KeyError):
            pass
        finally:
            events.queues.discard(q)
            task.cancel()

    async def _inbound(ws: WebSocket, msg: dict) -> None:
        kind = msg.get("type")
        if kind == "drive":
            def drive() -> None:
                try:
                    f, r, t = (float(msg.get(k, 0.0) or 0.0) for k in ("forward", "right", "turn_left"))
                except (TypeError, ValueError):
                    return
                noir.motion.drive("you", f, r, t)
            await asyncio.to_thread(drive)
        elif kind == "stop":
            await asyncio.to_thread(_stop, True)
        elif kind == "gear":
            gear = msg.get("gear")
            await asyncio.to_thread(noir.apply_settings, {"gear": gear})
        elif kind == "ping":
            await ws.send_text(_dumps({"type": "pong", "t": msg.get("t")}))

    def _stop(latch: bool) -> None:
        noir.motion.stop(latch=latch)
        # Missions end on a latched Stop by themselves; this also ends any that only watch.
        threading.Thread(target=noir._safe, args=(noir.missions.stop,), name="stop-missions", daemon=True).start()

    @api.websocket("/ws/audio")
    async def ws_audio(ws: WebSocket) -> None:
        if not await ws_allowed(ws):
            return
        await audio_socket(ws, noir.core)

    # ── State and driving ─────────────────────────────────────────────────────────────

    @api.get("/api/state")
    def get_state():
        return _json(noir.state())

    @api.post("/api/stop")
    def post_stop():
        _stop(True)
        return {"ok": True}

    @api.post("/api/release")
    def post_release():
        noir.motion.release()
        return {"ok": True}

    @api.post("/api/cancel")
    def post_cancel():
        noir.motion.cancel()
        return {"ok": True}

    @api.post("/api/answer")
    def post_answer(data: dict = Depends(body)):
        ask_id = str(data.get("id") or "")
        if not ask_id:
            raise Refused(400, "Which question? The id is missing.")
        noir.motion.answer(ask_id, bool(data.get("allow")), bool(data.get("always")))
        return {"ok": True}

    @api.post("/api/home")
    def post_home():
        res = noir.missions.start("go_home")
        if not res.get("ok"):
            raise Refused(409, res.get("why") or "He can't go home right now.")
        return {"ok": True}

    @api.post("/robot/move")
    def robot_move(data: dict = Depends(body)):
        x, y, rotate = _num(data, "x", 0.0), _num(data, "y", 0.0), _num(data, "rotate", 0.0)
        hold = _num(data, "duration_ms", 400.0) / 1000.0
        if hold <= 0:
            raise Refused(400, "duration_ms must be more than zero.")
        ok = noir.motion.drive_raw("you", forward_mps=y, right_mps=x, turn_units=rotate, hold_s=hold)
        if not ok:
            if noir.motion.state().latched:
                raise Refused(409, "Stop is on. Release it first.")
            raise Refused(409, "The robot didn't take that command.")
        return {"ok": True}

    @api.post("/robot/stop")
    def robot_stop():
        noir.motion.stop(latch=False)
        return {"ok": True}

    # ── Talking ───────────────────────────────────────────────────────────────────────

    @api.post("/api/say")
    def post_say(data: dict = Depends(body)):
        text = " ".join(str(data.get("text") or "").split())
        if not text:
            raise Refused(400, "Type something first.")
        return {"ok": True, "id": noir.core.submit(text, "typed")}

    @api.get("/api/turns")
    def get_turns(limit: int = 20):
        limit = max(1, min(200, limit))
        rows = [{k: t.get(k) for k in ("id", "ts", "text", "say", "mood", "total_ms")}
                for t in reversed(noir.core.turns)]
        return _json(rows[:limit])

    @api.get("/api/turns/{turn_id}")
    def get_turn(turn_id: str):
        rec = noir.core.turn(turn_id)
        if rec is None:
            raise Refused(404, "There's no turn with that id.")
        return _json(rec)

    @api.post("/api/turns/reset")
    def reset_turns():
        noir.core.reset()
        return {"ok": True}

    # ── Memory ────────────────────────────────────────────────────────────────────────

    @api.get("/api/memory/things")
    def memory_things(range: str = "all", kinds: str = "thing,person,event"):  # noqa: A002
        return _json(noir.store.things(range, [k.strip() for k in kinds.split(",") if k.strip()]))

    @api.get("/api/memory/graph")
    def memory_graph(range: str = "all"):  # noqa: A002
        return _json(noir.store.graph(range))

    @api.get("/api/memory/things/{thing_id}")
    def memory_thing(thing_id: int):
        out = noir.store.thing(thing_id)
        if out is None:
            raise Refused(404, "I have nothing on that any more.")
        return _json(out)

    @api.get("/api/memory/search")
    def memory_search(q: str = ""):
        q = " ".join(q.split())
        if not q:
            return {"hits": [], "answer": None}
        return _json(noir.store.search(q))

    @api.post("/api/memory/things/{thing_id}/forget")
    def memory_forget(thing_id: int):
        if not noir.store.forget_thing(thing_id):
            raise Refused(404, "I have nothing on that any more.")
        return {"ok": True}

    @api.get("/api/frames/{name}")
    def get_frame(name: str, crop: str | None = None):
        try:
            frame_id = int(name.removesuffix(".jpg"))
        except ValueError:
            raise Refused(404, "There's no picture with that id.")
        box = None
        if crop:
            try:
                box = tuple(float(v) for v in crop.split(","))
            except ValueError:
                raise Refused(400, "crop is four fractions: x1,y1,x2,y2.")
            if len(box) != 4:
                raise Refused(400, "crop is four fractions: x1,y1,x2,y2.")
        data = noir.store.frame_jpeg(frame_id, box)
        if not data:
            raise Refused(404, "There's no picture with that id.")
        return Response(data, media_type="image/jpeg", headers={"Cache-Control": "private, max-age=3600"})

    # ── Casebook ──────────────────────────────────────────────────────────────────────

    @api.get("/api/diary/days")
    def diary_days():
        return _json(noir.store.days())

    @api.get("/api/diary")
    def get_diary(date: str | None = None):
        day = _date(date)
        entry = diary.read_entry(day, noir.store)
        if entry.get("empty") and not entry.get("line"):
            d = Date.fromisoformat(day)
            entry["line"] = f"Nothing in the casebook for {d:%A} {d.day} {d:%B} yet."
        return _json(entry)

    @api.post("/api/diary/write")
    def diary_write(data: dict = Depends(body)):
        return _json(diary.write_entry(_date(data.get("date")), noir.store, noir.brain))

    @api.post("/api/diary/listen")
    def diary_listen(data: dict = Depends(body)):
        entry = diary.read_entry(_date(data.get("date")), noir.store)
        if entry.get("empty"):
            raise Refused(409, entry.get("line") or "There's no entry for that day yet. Write it first.")
        text = " ".join([entry.get("title") or ""] + [p.get("text", "") for p in entry.get("paragraphs") or []])
        noir.core.say(text, wait=False)
        return {"ok": True}

    # ── People ────────────────────────────────────────────────────────────────────────

    @api.get("/api/people")
    def get_people():
        s = noir.settings
        return _json(noir.store.people(threshold=s.face_threshold, greet=s.greet))

    @api.post("/api/people/introduce")
    def people_introduce(data: dict = Depends(body)):
        name = " ".join(str(data.get("name") or "").split())
        if not name:
            raise Refused(400, "Type their name first.")
        out = noir.introduce(name)
        if not out.get("ok"):
            raise Refused(409, out.get("why") or "I couldn't store that face.",
                          **{k: out.get(k) for k in ("person", "captured", "wanted")})
        return _json(out)

    @api.post("/api/people/{person_id}/name")
    def people_name(person_id: int, data: dict = Depends(body)):
        name = " ".join(str(data.get("name") or "").split())
        if not name:
            raise Refused(400, "Type a name first.")
        person = noir.store.name_person(person_id, name)
        if person is None:
            raise Refused(404, "I don't know that person any more.")
        return _json({"ok": True, "person": person})

    @api.post("/api/people/{person_id}/forget")
    def people_forget(person_id: int):
        if not noir.store.forget_person(person_id):
            raise Refused(404, "I don't know that person any more.")
        return {"ok": True}

    # ── Missions ──────────────────────────────────────────────────────────────────────

    @api.get("/api/missions")
    def get_missions():
        return _json(noir.missions.state())

    @api.post("/api/missions/{name}/start")
    def mission_start(name: str, data: dict = Depends(body)):
        res = noir.missions.start(name, **{str(k): v for k, v in data.items()})
        if not res.get("ok"):
            raise Refused(409, res.get("why") or "That mission wouldn't start.")
        return {"ok": True}

    @api.post("/api/missions/{name}/stop")
    def mission_stop(name: str):
        noir.missions.stop(name)
        return {"ok": True}

    @api.post("/api/routes/record")
    def routes_record(data: dict = Depends(body)):
        name = " ".join(str(data.get("name") or "").split())
        if not name:
            raise Refused(400, "Give the route a name.")
        res = noir._safe(noir.robot.route_save, name) or {}
        if not res.get("ok"):
            raise Refused(409, res.get("why") or res.get("error") or "The robot didn't save that route.")
        return _json(res)

    # ── Lab and Setup ─────────────────────────────────────────────────────────────────

    @api.get("/api/lab")
    def get_lab():
        return _json({"eyes": noir.eyes.lab(), "sensors": noir.sensors().to_dict(), "scorecard": _scorecard()})

    @api.post("/api/evals/run")
    def evals_run():
        if not (ROOT / "evals" / "run.py").exists():
            raise Refused(404, "The evals aren't written yet.")
        proc = evals["proc"]
        if proc is not None and proc.poll() is None:
            raise Refused(409, "The evals are already running.")
        proc = subprocess.Popen([sys.executable, "-m", "evals.run"], cwd=str(ROOT),
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        evals["proc"] = proc
        noir.bus.publish("notice", level="info", text="The evals are running. This takes a few minutes.")

        def watch() -> None:
            code = proc.wait()
            noir.bus.publish("notice", level="info" if code == 0 else "warn",
                             text="The evals are done." if code == 0 else "The evals stopped on an error.")

        threading.Thread(target=watch, name="evals-watch", daemon=True).start()
        return {"ok": True}

    @api.get("/api/settings")
    def get_settings():
        return _json(noir.settings_dict())

    @api.post("/api/settings")
    def post_settings(data: dict = Depends(body)):
        changed = noir.apply_settings(data)
        return _json({**noir.settings_dict(), "changed": changed})

    @api.get("/api/setup")
    def get_setup():
        return _json(noir.setup())

    @api.post("/api/setup/{action}")
    def setup_action(action: str, data: dict = Depends(body)):
        if action == "retry":
            noir.warm()
            noir.publish_setup()
            return {"ok": True}
        if action == "reconnect":
            return noir.reconnect()
        if action == "speaker_test":
            res = noir.speaker_test()
            if not res["ok"]:
                raise Refused(409, res["why"])
            return res
        if action == "turn_check":
            res = noir.turn_check()
            if not res.get("ok"):
                raise Refused(409, res.get("why") or "He didn't turn.")
            return _json(res)
        if action == "turn_answer":
            went = str(data.get("went") or "").lower()
            if went not in ("left", "right"):
                raise Refused(400, "Say which way he went: left or right.")
            return noir.turn_answer(went)
        raise Refused(404, "Setup doesn't have that action.")

    @api.post("/api/sim/{action}")
    def sim_action(action: str, data: dict = Depends(body)):
        robot = noir.robot
        if noir.kind != "sim" or not hasattr(robot, "place_obstacle"):
            raise Refused(404, "That only works with the simulator.")
        if action == "obstacle":
            res = robot.place_obstacle(_num(data, "ahead_m", 0.5))
        elif action == "clear":
            res = robot.clear_obstacles()
        elif action == "drain":
            res = robot.drain(_num(data, "to_pct", 12.0))
        elif action == "drop_link":
            res = robot.drop_link(_num(data, "seconds", 5.0))
        elif action == "room":
            res = robot.set_room(str(data.get("name") or ""))
        elif action == "person":
            name = " ".join(str(data.get("name") or "").split())
            if not name:
                raise Refused(400, "Give the person a name.")
            if data.get("remove"):
                res = robot.remove_person(name)
            else:
                res = robot.add_person(name, _num(data, "x", 2.0), _num(data, "y", 1.2))
        elif action == "reset":
            res = robot.reset()
        else:
            raise Refused(404, f"The simulator can do: {', '.join(SIM_ACTIONS)}.")
        if not res.get("ok"):
            raise Refused(400, res.get("why") or "The simulator didn't do that.")
        return _json(res)

    # ── Access ────────────────────────────────────────────────────────────────────────

    @api.post("/api/pair/start")
    def pair_start(request: Request):
        if not access.lan:
            raise Refused(409, "Start the app with --lan to pair a phone.")
        return access.start_code(request.url.scheme)

    @api.post("/api/pair")
    def pair(request: Request, data: dict = Depends(body)):
        token, why = access.pair(str(data.get("code") or ""), request.headers.get("user-agent", ""))
        if token is None:
            raise Refused(403, why)
        response = JSONResponse({"ok": True})
        response.set_cookie(PAIR_COOKIE, token, max_age=COOKIE_AGE_S, httponly=True, secure=request.url.scheme == "https",
                            samesite="strict", path="/")
        return response

    @api.get("/api/pair/devices")
    def pair_devices():
        return access.devices()

    @api.post("/api/pair/devices/{device_id}/forget")
    def pair_forget(device_id: str):
        if not access.forget(device_id):
            raise Refused(404, "There's no paired device with that id.")
        return {"ok": True}

    # ── The page ──────────────────────────────────────────────────────────────────────

    @api.get("/")
    def index():
        return FileResponse(WEB / "index.html", headers={"Cache-Control": "no-cache"})

    if WEB.is_dir():
        api.mount("/", StaticFiles(directory=WEB), name="web")
    return api


def main(argv: list[str] | None = None) -> None:
    import uvicorn

    from src.app import build
    from src.settings import Settings

    p = argparse.ArgumentParser(description="Noir: the app and the Cockpit.")
    p.add_argument("--robot", choices=("sim", "scout"), default=None, help="the body (default: settings)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8012)
    p.add_argument("--lan", action="store_true", help="listen on every interface; phones need a pairing code")
    p.add_argument("--certfile", help="TLS certificate chain for this server")
    p.add_argument("--keyfile", help="private key for the TLS certificate")
    args = p.parse_args(argv)
    if bool(args.certfile) != bool(args.keyfile):
        p.error("--certfile and --keyfile must be supplied together")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    logging.getLogger("httpx").setLevel(logging.WARNING)     # one line per model call is noise

    host = "0.0.0.0" if args.lan else args.host
    if not args.lan and not _is_loopback(host) and host != "localhost":
        log.warning("binding %s without --lan: only this computer will be let in", host)
    settings = Settings.load()
    noir = build(settings, args.robot)
    api = create_app(noir, lan=args.lan, port=args.port)
    scheme = "https" if args.certfile else "http"
    where = f"{scheme}://{lan_address() if args.lan else '127.0.0.1'}:{args.port}"
    print(f"Noir ({noir.kind}) on {where}", flush=True)
    uvicorn.run(api, host=host, port=args.port, log_level="warning", ws_ping_interval=20,
                ssl_certfile=args.certfile, ssl_keyfile=args.keyfile, proxy_headers=False)


if __name__ == "__main__":
    main()

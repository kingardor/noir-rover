#!/usr/bin/env python3
"""The bridge: the only program in Noir that speaks ROS.

It runs inside the RoboStack environment (`ros_env`) next to `scoutros.py`, which is frozen:
it is the only code that has ever driven the Scout. This file is the robot half of the old
`bridge-api.py` and nothing else. It listens on this computer only and talks to one client,
the app, over one socket (`WS /link`) plus a few plain HTTP calls for precise moves, patrol and
debugging.

What it keeps from the build that drove the robot:
- A drive command is held by re-publishing it at 30 Hz until it expires; exactly one zero is
  published when it does, and nothing while idle (a stream of zeros once broke all other motion).
- One zero is also published each time the motor node connects to this bridge: if an earlier
  bridge died mid-command, the robot may still be rolling on it.
- Every command is checked here again, as the last line of defence: finite numbers, 1.5 m/s,
  12 turn units, holds of at most 1 s.
- The firmware's precise turn is tried first; when it fails (it returned -1 on this hardware)
  the gyro-integrated turn from 7 May takes over.

What it adds: "is ROS up" is checked every 2 s by a watchdog instead of on every command (the
check is a round trip to the robot's ROS master), frames are pushed as they arrive, and if the
app's socket closes the hold is cancelled at once, because nobody is driving any more.

Run it with scripts/start_bridge.sh, which sources the catkin workspace first.
"""

import asyncio
import json
import logging
import math
import struct
import threading
import time
from contextlib import asynccontextmanager
from typing import Callable, Optional

from fastapi import FastAPI, HTTPException, WebSocket
from pydantic import BaseModel

from scoutros import CAMERA_TOPIC, CMD_VEL_TOPIC, ScoutROS

log = logging.getLogger("bridge")

HOST = "127.0.0.1"
PORT = 8011

# Limits carried over from the build that drove the real robot (src/contracts.py has the same).
MAX_LINEAR = 1.5          # m/s, x and y
MAX_TURN = 12.0           # firmware turn units
HOLD_S = 0.4              # default hold for a drive command
HOLD_MAX_S = 1.0          # nothing may ask for longer
HOLD_HZ = 30              # re-publish rate while a command is held
MAX_TURN_RAD = 2 * math.pi  # one precise turn is at most a full circle

# The gyro turn, as it was on 7 May (history 0ce5589, dropped in 4c6fecf).
TURN_SPEED = 1.5          # turn units while turning
TURN_NOISE = 0.05         # rad/s; the gyro reads about 0.003 at rest
TURN_DONE = 0.95          # stop at 95% of the angle: the robot coasts a little

WATCH_S = 2.0             # how often the watchdog asks the ROS master
FRAME_POLL_S = 0.01       # how often the socket looks for a new camera frame
SENSORS_S = 0.1           # sensors pushed about 10 times a second


def check_twist(x, y, rotate) -> str:
    """'' if the command may be published, else the reason it may not."""
    for v in (x, y, rotate):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            return "not_finite"
    if abs(x) > MAX_LINEAR or abs(y) > MAX_LINEAR or abs(rotate) > MAX_TURN:
        return "magnitude_exceeded"
    return ""


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in values)


def _yaw_from_quat(o: dict) -> float:
    """Yaw (rotation about Z) from a quaternion dict {x, y, z, w}."""
    x, y, z, w = o["x"], o["y"], o["z"], o["w"]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _angle_delta(prev: float, cur: float) -> float:
    """Shortest signed path from prev to cur, wrapped to (-pi, pi]."""
    d = cur - prev
    while d > math.pi:
        d -= 2 * math.pi
    while d <= -math.pi:
        d += 2 * math.pi
    return d


class Bridge:
    """The hold loop, the checks, the watchdog and the turn, around one ScoutROS."""

    def __init__(self, ros: ScoutROS, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep):
        self.ros = ros
        self.clock = clock
        self.sleep = sleep
        self.ros_connected = False      # refreshed by the watchdog, never per command
        self._lock = threading.Lock()
        self._held = (0.0, 0.0, 0.0)
        self._expires = 0.0
        self._zero_due = False          # a held command ended and its one zero is not out yet
        self._wheels_linked = False     # the motor node is subscribed to our /cmd_vel publisher
        self._gen = 0                   # bumped by every cancel, so a running turn can see it
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []

    # ── lifecycle ──────────────────────────────────────────────────────────────────────────

    def start(self) -> None:
        for name, target in (("bridge-hold", self._hold_loop), ("bridge-watchdog", self._watch_loop)):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)

    def close(self) -> None:
        self._stop.set()
        self.cancel()

    # ── the hold ───────────────────────────────────────────────────────────────────────────

    def hold(self, x: float, y: float, rotate: float, hold_s: float = HOLD_S) -> tuple[bool, str]:
        """Publish a checked command now and keep re-publishing it until `hold_s` runs out."""
        why = check_twist(x, y, rotate)
        if why:
            return False, why
        if not _finite(hold_s):
            return False, "not_finite"
        hold_s = min(max(float(hold_s), 0.0), HOLD_MAX_S)
        return self._hold(float(x), float(y), float(rotate), hold_s)

    def _hold(self, x: float, y: float, rotate: float, hold_s: float) -> tuple[bool, str]:
        # Published under the lock so the loop can never put an old command out after a cancel.
        with self._lock:
            if not self.ros.publish_twist(x, y, rotate):
                return False, "not_connected"
            self._held = (x, y, rotate)
            self._expires = self.clock() + hold_s
            self._zero_due = True
        return True, ""

    def cancel(self, always: bool = True) -> bool:
        """End any hold and publish one zero now. The loop then stays silent.

        `always=False` (the app's socket closing) publishes the zero only if a command was
        still in force: an idle robot gets nothing."""
        with self._lock:
            self._gen += 1
            moving = self._zero_due
            self._expires = 0.0
            self._zero_due = False
            self._held = (0.0, 0.0, 0.0)
            if not always and not moving:
                return True
            return self.ros.stop_robot()

    @property
    def holding(self) -> bool:
        with self._lock:
            return self.clock() < self._expires

    def tick(self) -> None:
        """One step of the hold loop: the held command, or the one zero, or nothing."""
        with self._lock:
            # The moment the motor node (re)connects to us, it may still be acting on the last
            # thing an earlier bridge told it: if that bridge died mid-command, nobody sent the
            # zero. So each new connection gets exactly one zero. One, not a stream.
            linked = self.cmd_vel_subscribers() > 0
            just_linked, self._wheels_linked = linked and not self._wheels_linked, linked
            if self.clock() < self._expires:
                self.ros.publish_twist(*self._held)
            elif self._zero_due or just_linked:
                self._zero_due = False
                self.ros.publish_twist(0.0, 0.0, 0.0)

    def _hold_loop(self) -> None:
        dt = 1.0 / HOLD_HZ
        due = self.clock()
        while not self._stop.is_set():
            due += dt
            self.sleep(max(0.0, due - self.clock()))
            if self.clock() - due > 0.5:     # fell far behind (laptop slept): don't burst
                due = self.clock()
            try:
                self.tick()
            except Exception as e:           # a ROS hiccup must not end the loop
                log.warning("hold loop: %s", e)

    # ── the watchdog ───────────────────────────────────────────────────────────────────────

    def refresh_link(self) -> bool:
        try:
            self.ros_connected = bool(self.ros.is_connected)
        except Exception:
            self.ros_connected = False
        return self.ros_connected

    def _watch_loop(self) -> None:
        while not self._stop.is_set():
            self.refresh_link()
            self._stop.wait(WATCH_S)

    def cmd_vel_subscribers(self) -> int:
        # scoutros has no accessor for this; the publisher is re-created by its own watchdog,
        # so read it fresh each time.
        pub = getattr(self.ros, "_cmd_vel_pub", None)
        try:
            return int(pub.get_num_connections()) if pub is not None else 0
        except Exception:
            return 0

    def frame_age(self) -> Optional[float]:
        ts = self.ros.last_frame_ts
        return None if ts is None else round(time.time() - ts, 3)

    def sensors_message(self) -> dict:
        try:
            raw = self.ros.get_sensors()
        except Exception:
            raw = {}
        return {"t": "sensors", "sensors": raw, "ros_connected": self.ros_connected,
                "cmd_vel_subscribers": self.cmd_vel_subscribers(), "frame_age": self.frame_age(),
                "holding": self.holding}

    # ── precise turn ───────────────────────────────────────────────────────────────────────

    def turn(self, angle_rad: float, roll_sign: float = 1.0, twist_sign: float = 1.0) -> dict:
        """Turn by `angle_rad`, positive = left. Firmware first, then the gyro turn."""
        if not _finite(angle_rad, roll_sign, twist_sign) or roll_sign == 0 or twist_sign == 0:
            return {"ok": False, "mode": "", "achieved_deg": 0.0, "error": "not_finite"}
        if abs(angle_rad) > MAX_TURN_RAD:
            return {"ok": False, "mode": "", "achieved_deg": 0.0, "error": "magnitude_exceeded"}
        if angle_rad == 0:
            return {"ok": True, "mode": "none", "achieved_deg": 0.0}

        timeout_s = max(10, int(abs(angle_rad) / 0.5 + 5))
        roll = self.ros.algo_roll(angle_rad * math.copysign(1.0, roll_sign), 1.0, timeout_s, 0.05)
        if roll.get("ok"):
            return {"ok": True, "mode": "firmware", "achieved_deg": round(math.degrees(angle_rad), 1)}

        direction = math.copysign(1.0, angle_rad) * math.copysign(1.0, twist_sign)
        out = self._gyro_turn(direction, abs(angle_rad))
        out["achieved_deg"] = round(math.copysign(out["achieved_deg"], angle_rad), 1)
        out["firmware"] = roll
        return out

    def _gyro_turn(self, direction: float, target: float) -> dict:
        """The 7 May closed-loop turn: VIO if its quaternion is valid, else the IMU gyro
        integrated, else timed. `direction` is the sign of the twist to publish."""
        speed = TURN_SPEED * direction
        sensors = self.ros.get_sensors() or {}
        vio_o = ((sensors.get("vio_odom") or {}).get("orientation")) or {}
        # An all-zero quaternion means VIO is not initialised.
        vio_valid = sum(v ** 2 for v in vio_o.values()) > 0.5
        imu = sensors.get("imu")
        imu_valid = bool(imu and imu.get("angular_velocity"))
        mode = "vio" if vio_valid else "imu" if imu_valid else "timed"

        deadline = self.clock() + target / TURN_SPEED * 4.0 + 2.0
        hold_for = target / TURN_SPEED if mode == "timed" else 30.0
        ok, why = self._hold(0.0, 0.0, speed, hold_for)
        if not ok:
            return {"ok": False, "mode": mode, "achieved_deg": 0.0, "error": why}
        with self._lock:
            gen = self._gen

        def cancelled() -> bool:
            with self._lock:
                return self._gen != gen

        accumulated = 0.0
        stopped = False
        try:
            if mode == "vio":
                # The old code only counted yaw changes of one sign, assuming the firmware's
                # twist sign and the VIO yaw agreed. Nobody has checked that on the robot, so
                # this counts the net yaw change either way: a steady turn reads the same.
                prev = _yaw_from_quat(vio_o)
                net = 0.0
                while self.clock() < deadline and not (stopped := cancelled()):
                    self.sleep(0.04)
                    o = ((self.ros.get_sensors() or {}).get("vio_odom") or {}).get("orientation")
                    if not o:
                        continue
                    cur = _yaw_from_quat(o)
                    net += _angle_delta(prev, cur)
                    prev = cur
                    accumulated = abs(net)
                    if accumulated >= target * TURN_DONE:
                        break
            elif mode == "imu":
                prev_t = self.clock()
                while self.clock() < deadline and not (stopped := cancelled()):
                    self.sleep(0.04)
                    now = self.clock()
                    dt, prev_t = now - prev_t, now
                    imu = (self.ros.get_sensors() or {}).get("imu")
                    if not imu:
                        continue
                    omega = abs(imu["angular_velocity"]["z"])
                    if omega > TURN_NOISE:
                        accumulated += omega * dt
                    if accumulated >= target * TURN_DONE:
                        break
            else:
                end = self.clock() + target / TURN_SPEED + 0.2
                while self.clock() < end and not (stopped := cancelled()):
                    self.sleep(0.04)
                accumulated = 0.0 if stopped else target
        finally:
            # One zero, unless a Stop already sent it.
            if not cancelled():
                self.cancel()

        reached = mode == "timed" and not stopped or accumulated >= target * TURN_DONE
        out = {"ok": bool(reached and not stopped), "mode": mode,
               "achieved_deg": round(math.degrees(accumulated), 1)}
        if stopped:
            out["error"] = "cancelled"
        elif not reached:
            out["error"] = "deadline"
        return out


# ── HTTP request bodies, in the old raw shapes ───────────────────────────────────────────

class Vel(BaseModel):
    x: float = 0.0
    y: float = 0.0
    rotate: float = 0.0
    duration_ms: Optional[float] = None


class AlgoAction(BaseModel):
    x_speed: float = 0.0
    y_speed: float = 0.0
    rotated_speed: float = 0.0
    duration_ms: int = 1000


class AlgoMove(BaseModel):
    x_dist: float = 0.0
    y_dist: float = 0.0
    speed: float = 0.3


class Turn(BaseModel):
    angle_rad: float
    roll_sign: float = 1.0
    twist_sign: float = 1.0


class PatrolStart(BaseModel):
    name: str
    from_start: bool = True


class PathSave(BaseModel):
    name: str


def create_app(ros: Optional[ScoutROS] = None, bridge: Optional[Bridge] = None,
               init_ros: bool = True) -> FastAPI:
    """The bridge's FastAPI app. Tests pass their own ScoutROS and Bridge."""
    ros = ros or ScoutROS("scout_api")
    bridge = bridge or Bridge(ros)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        if init_ros:
            # On a thread so the server answers while the robot is off.
            threading.Thread(target=ros.init, name="ros-init", daemon=True).start()
        bridge.start()
        yield
        bridge.close()

    app = FastAPI(title="Noir bridge", version="2.0.0", lifespan=lifespan)
    app.state.ros = ros
    app.state.bridge = bridge

    # ── the app's socket ──────────────────────────────────────────────────────────────────

    async def push(ws: WebSocket) -> None:
        last_ts = None
        next_sensors = 0.0
        loop = asyncio.get_running_loop()
        while True:
            ts = ros.last_frame_ts
            if ts is not None and ts != last_ts:
                jpg = ros.get_latest_frame()
                last_ts = ts
                if jpg:
                    await ws.send_bytes(struct.pack(">d", ts) + jpg)
            if loop.time() >= next_sensors:
                next_sensors = loop.time() + SENSORS_S
                await ws.send_text(json.dumps(bridge.sensors_message()))
            await asyncio.sleep(FRAME_POLL_S)

    def handle(text: str) -> Optional[dict]:
        try:
            msg = json.loads(text)
        except ValueError:
            return {"t": "error", "why": "not_json"}
        if not isinstance(msg, dict):
            return {"t": "error", "why": "not_json"}
        kind = msg.get("t")
        if kind == "stop":
            bridge.cancel()
            return None
        if kind == "move":
            hold_ms = msg.get("hold_ms", HOLD_S * 1000)
            hold_s = hold_ms / 1000.0 if _finite(hold_ms) else float("nan")
            ok, why = bridge.hold(msg.get("x", 0.0), msg.get("y", 0.0), msg.get("rotate", 0.0), hold_s)
            return None if ok else {"t": "error", "why": why}
        return {"t": "error", "why": "unknown_message"}

    @app.websocket("/link")
    async def link(ws: WebSocket):
        await ws.accept()
        sender = asyncio.create_task(push(ws))
        try:
            while True:
                msg = await ws.receive()
                if msg.get("type") == "websocket.disconnect":
                    break
                if msg.get("text") is not None:
                    reply = handle(msg["text"])
                    if reply:
                        await ws.send_text(json.dumps(reply))
        except Exception:
            pass
        finally:
            sender.cancel()
            bridge.cancel(always=False)   # the app has gone: the wheels must stop

    # ── status and raw driving (kept for curl and debugging) ──────────────────────────────

    @app.get("/status")
    def status():
        has, size, age = ros.camera_status()
        return {
            "ok": True,
            "ros_connected": bridge.ros_connected,
            "camera_active": has,
            "latest_frame_size_bytes": size,
            "latest_frame_age_sec": age,
            "cmd_topic": CMD_VEL_TOPIC,
            "camera_topic": CAMERA_TOPIC,
            "cmd_vel_subscribers": bridge.cmd_vel_subscribers(),
            "holding": bridge.holding,
        }

    @app.post("/robot/stop")
    def robot_stop():
        if not bridge.cancel():
            raise HTTPException(503, "Failed to stop robot")
        return {"ok": True}

    @app.post("/robot/move")
    def robot_move(v: Vel):
        why = check_twist(v.x, v.y, v.rotate)
        if why:
            raise HTTPException(403, f"Arbiter blocked: {why}")
        if not bridge.ros_connected:
            raise HTTPException(503, "Not connected to ROS master")
        hold_s = HOLD_S if v.duration_ms is None else v.duration_ms / 1000.0
        ok, why = bridge.hold(v.x, v.y, v.rotate, hold_s)
        if not ok:
            raise HTTPException(403 if why in ("not_finite", "magnitude_exceeded") else 503,
                                f"Arbiter blocked: {why}" if why != "not_connected"
                                else "Failed to publish movement")
        return {"ok": True, "x": v.x, "y": v.y, "rotate": v.rotate, "duration_ms": v.duration_ms}

    @app.post("/halt")
    def halt():
        # Cancel the hold, one zero twist, and the zero action the old look-around used to end
        # a firmware move. Whether that also cancels a running algo_move is unknown.
        stopped = bridge.cancel()
        action = ros.algo_action(0.0, 0.0, 0.0, 200)
        return {"ok": True, "stopped": stopped, "action": action}

    # ── precise moves: blocking, as before ────────────────────────────────────────────────

    @app.post("/move/action")
    def move_action(body: AlgoAction):
        why = check_twist(body.x_speed, body.y_speed, body.rotated_speed)
        if why:
            raise HTTPException(403, f"Arbiter blocked: {why}")
        # Milliseconds, as every caller that worked passed (the wrapper calls it seconds).
        result = ros.algo_action(body.x_speed, body.y_speed, body.rotated_speed, body.duration_ms)
        if not result.get("ok"):
            raise HTTPException(503, result.get("error", "algo_action failed"))
        return result

    @app.post("/move/distance")
    def move_distance(body: AlgoMove):
        why = check_twist(body.x_dist, body.y_dist, 0.0) or check_twist(body.speed, 0.0, 0.0)
        if why:
            raise HTTPException(403, f"Arbiter blocked: {why}")
        result = ros.algo_move(body.x_dist, body.y_dist, abs(body.speed))
        if not result.get("ok"):
            raise HTTPException(503, result.get("error", "algo_move failed"))
        return result

    @app.post("/move/turn")
    def move_turn(body: Turn):
        out = bridge.turn(body.angle_rad, body.roll_sign, body.twist_sign)
        if out.get("error") in ("not_finite", "magnitude_exceeded"):
            raise HTTPException(403, f"Arbiter blocked: {out['error']}")
        return out

    # ── patrol routes, stored and driven by the robot ─────────────────────────────────────

    @app.get("/nav/paths")
    def nav_paths():
        return ros.nav_list_paths()

    @app.post("/nav/patrol/start")
    def nav_patrol_start(body: PatrolStart):
        result = ros.nav_start_patrol(body.name, body.from_start)
        if not result.get("ok"):
            raise HTTPException(503, result.get("error", "patrol start failed"))
        return result

    @app.post("/nav/patrol/stop")
    def nav_patrol_stop():
        result = ros.nav_stop_patrol()
        if not result.get("ok"):
            raise HTTPException(503, result.get("error", "patrol stop failed"))
        return result

    @app.post("/nav/cancel")
    def nav_cancel():
        result = ros.nav_cancel()
        if not result.get("ok"):
            raise HTTPException(503, result.get("error", "nav cancel failed"))
        return result

    @app.get("/nav/status")
    def nav_status():
        return ros.nav_get_status()

    @app.post("/nav/path/save")
    def nav_path_save(body: PathSave):
        result = ros.nav_save_path(body.name)
        if not result.get("ok"):
            raise HTTPException(503, result.get("error", "path save failed"))
        return result

    return app


app = create_app()


if __name__ == "__main__":
    import uvicorn

    uvicorn.run(app, host=HOST, port=PORT, log_level="info")

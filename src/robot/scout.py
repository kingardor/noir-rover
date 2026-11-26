"""The real robot, as the rest of the app sees it: `ScoutRobot` talks to the bridge.

The bridge (`ros-noetic/bridge.py`) is the only program that speaks ROS. This class starts it as
a child process, keeps it running, holds one socket to it for commands, frames and sensors,
and uses plain HTTP for precise moves and patrol routes.

It is also the ONLY place in the app that knows the Scout's raw twist axes:
`linear.y` is forward, `linear.x` is to the right, `angular.z` turns. Which way a positive turn
goes was never settled on the robot (proposals/PLAN.md section 4); positive = left is the
default and `turn_sign` flips it from a setting.

Nothing here raises for an ordinary failure: robot off, bridge down, a slow answer all come
back as a result that says so.
"""

from __future__ import annotations

import json
import logging
import math
import os
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable, Sequence
from urllib.parse import urlparse

import httpx
from websockets.sync.client import connect as ws_connect

from scripts.bridge_port import release_bridge_port
from src.contracts import (
    HOLD_MAX_S,
    HOLD_S,
    MAX_LINEAR,
    MAX_TURN,
    PRECISE_SPEED,
    PRECISE_TURN,
    Frame,
    Link,
    Route,
    Sensors,
)

log = logging.getLogger("noir.scout")

ROOT = Path(__file__).resolve().parents[2]
BRIDGE_PORT = 8011
ROBOT_NAME = "linaro-alip"
MAMBA = "/opt/homebrew/opt/micromamba/bin/micromamba"
ROS_ENV = "ros_env"

FRAME_FRESH_S = 2.0        # a frame older than this means the camera has stopped
SENSORS_STALE_S = 3.0      # no sensors message for this long: the socket is dead


def _finite(*values: float) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in values)


def _yaw_deg(o: dict) -> float:
    x, y, z, w = (float(o.get(k, 0.0)) for k in ("x", "y", "z", "w"))
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def sensors_from_raw(raw: dict | None, ts: float = 0.0) -> Sensors:
    """The bridge's raw `get_sensors()` dict as `contracts.Sensors`.

    The Scout's own frame conventions for odometry and the gyro were never checked on the
    robot, so position, yaw and gyro z are passed through as ROS reports them (ROS's standard
    is counter-clockwise = positive = left, which matches Sensors). Robot day: check them.
    """
    s = Sensors(ts=ts)
    raw = raw or {}

    rng = raw.get("tof_range_m")
    s.range_m = float(rng) if _finite(rng) else None          # None stays None: no reading

    bat = raw.get("battery") or {}
    if _finite(bat.get("percentage")):
        s.battery_pct = float(bat["percentage"])
    s.charging = bool(bat.get("charging", False))
    s.full = bool(bat.get("full", False))

    odom = raw.get("vio_odom") or {}
    pos = odom.get("position") or {}
    ori = odom.get("orientation") or {}
    vel = (odom.get("velocity") or {}).get("linear") or {}
    s.x = float(pos.get("x", 0.0) or 0.0)
    s.y = float(pos.get("y", 0.0) or 0.0)
    # An all-zero quaternion means odometry is not initialised (history 0ce5589).
    s.odom_ok = bool(ori) and sum(float(v or 0.0) ** 2 for v in ori.values()) > 0.5
    s.heading_deg = round(_yaw_deg(ori), 2) if s.odom_ok else 0.0
    s.speed = round(math.hypot(float(vel.get("x", 0.0) or 0.0), float(vel.get("y", 0.0) or 0.0)), 4)

    imu = raw.get("imu") or {}
    gyro = imu.get("angular_velocity") or {}
    if _finite(gyro.get("z")):
        s.yaw_rate = round(math.degrees(gyro["z"]), 2)
    acc = imu.get("linear_acceleration") or {}
    if all(_finite(acc.get(k)) for k in ("x", "y", "z")) and any(acc[k] for k in ("x", "y", "z")):
        # Tilt from the gravity vector: 0 when he stands flat.
        s.tilt_deg = round(math.degrees(math.atan2(math.hypot(acc["x"], acc["y"]), acc["z"])), 1)
    return s


class ScoutRobot:
    """`contracts.Robot` for the Moorebot Scout, through the bridge."""

    kind = "scout"

    def __init__(
        self,
        master_uri: str = "http://10.42.0.1:11311",
        ros_ip: str = "10.42.0.181",
        *,
        turn_sign: float = 1.0,
        roll_sign: float = 1.0,
        turn_checked: bool = False,
        port: int = BRIDGE_PORT,
        manage_bridge: bool = True,
        launch: Sequence[str] | Callable[[dict], subprocess.Popen] | None = None,
        start_timeout: float = 20.0,
        restart_delay: tuple[float, float] = (1.0, 30.0),
        link_delay: tuple[float, float] = (0.2, 5.0),
        http_timeout: float = 3.0,
    ):
        self.master_uri = master_uri
        self.ros_ip = ros_ip
        self.turn_sign = -1.0 if turn_sign < 0 else 1.0
        self.roll_sign = -1.0 if roll_sign < 0 else 1.0
        self.turn_checked = turn_checked
        self.port = port
        self.base = f"http://127.0.0.1:{port}"
        self.manage_bridge = manage_bridge
        self.launch = launch or ["bash", str(ROOT / "scripts" / "start_bridge.sh")]
        self.start_timeout = start_timeout
        self.restart_delay = restart_delay
        self.link_delay = link_delay
        self.http_timeout = http_timeout

        u = urlparse(master_uri)
        self.robot_host = u.hostname or "10.42.0.1"
        self.robot_port = u.port or 11311

        self._lock = threading.Lock()           # frames and sensors
        self._proc_lock = threading.Lock()      # the child process
        self._send_lock = threading.Lock()
        self._patrol_name: str | None = None
        self._env_ok_at = -1e9
        self._closing = threading.Event()
        self._child: subprocess.Popen | None = None
        self._port_error = ""
        self.restarts = 0                       # times the child was started again after dying
        self._ws = None
        self._raw: dict = {}
        self._status: dict = {}                 # the last sensors message, minus the sensors
        self._sensors = Sensors()
        self._sensors_at = 0.0
        self._frame: Frame | None = None
        self._frame_id = 0
        self._frame_at = 0.0                    # time.monotonic() when the last frame arrived
        self._callbacks: list[Callable[[Frame], None]] = []
        self._latency_ms: float | None = None
        self._threads: list[threading.Thread] = []
        self._http = httpx.Client(base_url=self.base, timeout=http_timeout)

    # ── lifecycle ─────────────────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Start the bridge (unless told not to), wait for it, and open the link."""
        self._closing.clear()
        if self._http.is_closed:
            self._http = httpx.Client(base_url=self.base, timeout=self.http_timeout)
        if self.manage_bridge:
            self._spawn()
            self._wait_status(self.start_timeout)
            self._thread(self._supervise, "scout-supervisor")
        self._thread(self._link_loop, "scout-link")

    def close(self) -> None:
        self._closing.set()
        self._close_ws()
        self._stop_child()
        for t in self._threads:
            t.join(timeout=3.0)
        self._threads.clear()
        self._http.close()

    def reconnect(self) -> dict:
        """Restart the bridge on purpose: a new ROS node address is what makes the motor node
        re-subscribe to /cmd_vel (history 29770b6)."""
        if not self.manage_bridge:
            self._close_ws()
            return {"ok": True, "restarted": False}
        with self._proc_lock:
            self._stop_child()
            self._spawn()
        self._close_ws()
        if self._port_error:
            return {"ok": False, "restarted": False, "why": self._port_error}
        up = self._wait_status(self.start_timeout)
        return {"ok": up, "restarted": True}

    def _thread(self, target, name: str) -> None:
        t = threading.Thread(target=target, name=name, daemon=True)
        t.start()
        self._threads.append(t)

    # ── the child process ─────────────────────────────────────────────────────────────────

    def _env(self) -> dict:
        env = dict(os.environ)
        env["ROS_MASTER_URI"] = self.master_uri
        env["ROS_IP"] = self.ros_ip
        env["BRIDGE_PORT"] = str(self.port)
        return env

    def _spawn(self) -> None:
        try:
            self._kill_stale()
        except (OSError, RuntimeError, ValueError) as exc:
            self._port_error = str(exc)
            self._child = None
            log.warning("could not start the bridge: %s", exc)
            return
        self._port_error = ""
        if callable(self.launch):
            self._child = self.launch(self._env())
            return
        try:
            # Its own process group, so stopping it also stops micromamba's children.
            self._child = subprocess.Popen(list(self.launch), cwd=ROOT, env=self._env(),
                                           start_new_session=True,
                                           stdout=subprocess.DEVNULL, stderr=None)
        except OSError as e:
            log.warning("could not start the bridge: %s", e)
            self._child = None

    def _stop_child(self) -> None:
        child, self._child = self._child, None
        if child is None or child.poll() is not None:
            return
        try:
            os.killpg(child.pid, signal.SIGTERM)
        except (OSError, AttributeError):
            child.terminate()
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except OSError:
                child.kill()
            child.wait(timeout=5)

    def _kill_stale(self) -> None:
        release_bridge_port(self.port, ROOT / "ros-noetic")

    def _child_alive(self) -> bool:
        child = self._child
        return child is not None and child.poll() is None

    def _supervise(self) -> None:
        """Restart the bridge if it dies, waiting longer each time it keeps dying."""
        base, cap = self.restart_delay
        delay = base
        started = time.monotonic()
        while not self._closing.is_set():
            if self._child_alive():
                if time.monotonic() - started > 60:
                    delay = base                # it has been up a while: forgive the past
                self._closing.wait(0.05)
                continue
            log.warning("bridge exited; starting it again in %.1f s", delay)
            if self._closing.wait(delay):
                break
            with self._proc_lock:
                if self._closing.is_set() or self._child_alive():
                    continue                    # reconnect() got there first
                self._spawn()
                self.restarts += 1
            started = time.monotonic()
            delay = min(delay * 2, cap)

    def _wait_status(self, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end and not self._closing.is_set():
            if self._port_error:
                return False
            if self._get("/status", timeout=1.0).get("ok"):
                return True
            if self.manage_bridge and self._child is not None and not self._child_alive():
                return False
            self._closing.wait(0.2)
        return False

    # ── the link socket ───────────────────────────────────────────────────────────────────

    def _link_loop(self) -> None:
        base, cap = self.link_delay
        delay = base
        url = f"ws://127.0.0.1:{self.port}/link"
        while not self._closing.is_set():
            if self.manage_bridge and not self._child_alive():
                self._closing.wait(delay)
                continue
            try:
                with ws_connect(url, open_timeout=2, close_timeout=1, max_size=16 * 2 ** 20) as ws:
                    self._ws = ws
                    delay = base
                    self._sensors_at = time.monotonic()
                    self._read(ws)
            except Exception:
                self._closing.wait(delay)
                delay = min(delay * 2, cap)
            finally:
                self._ws = None

    def _read(self, ws) -> None:
        ping_at, pong = 0.0, None
        while not self._closing.is_set():
            now = time.monotonic()
            if pong is None and now - ping_at > 2.0:
                ping_at, pong = now, ws.ping()
            elif pong is not None and pong.is_set():
                self._latency_ms = round((time.monotonic() - ping_at) * 1000, 1)
                pong = None
            if now - self._sensors_at > SENSORS_STALE_S:
                return                          # the bridge stopped talking: reconnect
            try:
                msg = ws.recv(timeout=0.25)
            except TimeoutError:
                continue
            if isinstance(msg, bytes):
                self._on_frame_bytes(msg)
            else:
                self._on_text(msg)

    def _on_frame_bytes(self, data: bytes) -> None:
        if len(data) <= 8:
            return
        (ts,) = struct.unpack(">d", data[:8])
        with self._lock:
            self._frame_id += 1
            frame = Frame(jpeg=data[8:], ts=ts, id=self._frame_id)
            self._frame = frame
            self._frame_at = time.monotonic()
            callbacks = list(self._callbacks)
        for cb in callbacks:
            try:
                cb(frame)
            except Exception as e:
                log.warning("frame callback: %s", e)

    def _on_text(self, text: str) -> None:
        try:
            msg = json.loads(text)
        except ValueError:
            return
        if not isinstance(msg, dict):
            return
        if msg.get("t") == "sensors":
            raw = msg.get("sensors") or {}
            with self._lock:
                self._raw = raw
                self._status = {k: v for k, v in msg.items() if k != "sensors"}
                self._sensors = sensors_from_raw(raw, ts=time.time())
                self._sensors_at = time.monotonic()
        elif msg.get("t") == "error":
            log.info("bridge refused a command: %s", msg.get("why"))

    def _send(self, msg: dict) -> bool:
        ws = self._ws
        if ws is None:
            return False
        try:
            with self._send_lock:
                ws.send(json.dumps(msg))
            return True
        except Exception:
            return False

    def _close_ws(self) -> None:
        ws = self._ws
        if ws is not None:
            try:
                ws.close()
            except Exception:
                pass

    # ── HTTP helpers ──────────────────────────────────────────────────────────────────────

    def _get(self, path: str, timeout: float | None = None) -> dict:
        if self.manage_bridge and not self._child_alive():
            return {"ok": False, "error": self._port_error or "The bridge is not running"}
        try:
            r = self._http.get(path, timeout=timeout or self.http_timeout)
            return self._json(r)
        except Exception as e:                  # refused, timed out, or closed by close()
            return {"ok": False, "error": f"The bridge is not running ({type(e).__name__})"}

    def _post(self, path: str, body: dict | None = None, timeout: float | None = None) -> dict:
        if self.manage_bridge and not self._child_alive():
            return {"ok": False, "error": self._port_error or "The bridge is not running"}
        try:
            r = self._http.post(path, json=body or {}, timeout=timeout or self.http_timeout)
            return self._json(r)
        except Exception as e:
            return {"ok": False, "error": f"The bridge is not running ({type(e).__name__})"}

    @staticmethod
    def _json(r: httpx.Response) -> dict:
        try:
            data = r.json()
        except ValueError:
            data = {}
        if r.status_code != 200:
            detail = data.get("detail") if isinstance(data, dict) else None
            return {"ok": False, "error": str(detail or f"bridge answered {r.status_code}"),
                    "status": r.status_code}
        return data if isinstance(data, dict) else {"ok": True, "data": data}

    # ── driving ───────────────────────────────────────────────────────────────────────────

    def twist(self, forward: float, right: float, turn_left: float, hold_s: float = HOLD_S) -> bool:
        if not _finite(forward, right, turn_left, hold_s):
            return False
        if abs(forward) > MAX_LINEAR or abs(right) > MAX_LINEAR or abs(turn_left) > MAX_TURN:
            return False
        hold_s = min(max(hold_s, 0.0), HOLD_MAX_S)
        # The one mapping onto raw axes: x = right, y = forward, angular.z = turn.
        return self._send({"t": "move", "x": float(right), "y": float(forward),
                           "rotate": float(turn_left) * self.turn_sign,
                           "hold_ms": round(hold_s * 1000)})

    def halt(self) -> None:
        # The socket first: it is the quickest way to the wheels.
        self._send({"t": "stop"})
        self._post("/halt", timeout=5.0)

    def move_precise(self, forward_m: float, right_m: float, speed: float = PRECISE_SPEED) -> dict:
        if not _finite(forward_m, right_m, speed):
            return {"ok": False, "error": "not a number", "mode": "firmware"}
        dist = math.hypot(forward_m, right_m)
        timeout = 2.0 + dist / max(abs(speed), 0.05) + 10.0
        out = self._post("/move/distance", {"x_dist": right_m, "y_dist": forward_m,
                                            "speed": abs(speed)}, timeout=timeout)
        out.setdefault("ok", False)
        out["mode"] = "firmware"
        return out

    def turn_precise(self, left_deg: float) -> dict:
        if not _finite(left_deg):
            return {"ok": False, "mode": "", "achieved_deg": 0.0, "error": "not a number"}
        rad = math.radians(left_deg)
        # The bridge may wait for the firmware's turn, then run the gyro turn after it.
        roll_s = max(10, int(abs(rad) / 0.5 + 5)) + 2
        gyro_s = abs(rad) / PRECISE_TURN * 4.0 + 2.0
        out = self._post("/move/turn", {"angle_rad": rad, "roll_sign": self.roll_sign,
                                        "twist_sign": self.turn_sign},
                         timeout=roll_s + gyro_s + 5.0)
        out.setdefault("ok", False)
        out.setdefault("mode", "")
        out.setdefault("achieved_deg", 0.0)
        return out

    # ── what he senses ────────────────────────────────────────────────────────────────────

    def sensors(self) -> Sensors:
        with self._lock:
            return Sensors(**self._sensors.to_dict())

    def raw_sensors(self) -> dict:
        """The bridge's raw sensor dict and status fields, for the Lab."""
        with self._lock:
            return {"sensors": dict(self._raw), **self._status}

    def frame(self) -> Frame | None:
        with self._lock:
            return self._frame

    def on_frame(self, callback: Callable[[Frame], None]) -> None:
        with self._lock:
            self._callbacks.append(callback)

    def link(self) -> Link:
        up = self._ws is not None
        with self._lock:
            status = dict(self._status)
            frame_age = (time.monotonic() - self._frame_at) if self._frame is not None else None
        ros = bool(status.get("ros_connected")) if up else False
        camera = frame_age is not None and frame_age < FRAME_FRESH_S
        if not up:
            detail = self._port_error or "The bridge is not running"
        elif not ros:
            detail = f"No answer from the robot at {self.robot_host}"
        elif not status.get("cmd_vel_subscribers"):
            detail = "The motor node is not listening yet"
        elif not camera:
            detail = "No pictures from the camera yet"
        else:
            detail = ""
        return Link(kind="scout", connected=up and ros, camera=camera,
                    frame_age=None if frame_age is None else round(frame_age, 3),
                    latency_ms=self._latency_ms if up else None, detail=detail)

    # ── Setup: the robot link, step by step ───────────────────────────────────────────────

    def checks(self, turn_checked: bool | None = None) -> list[dict]:
        """The Setup screen's "Robot link" list, in order. A step stays "waiting" until the
        ones above it are ready."""
        if turn_checked is None:
            turn_checked = self.turn_checked
        link = self.link()
        steps: list[tuple[str, str, Callable[[], tuple[bool, str]]]] = [
            ("ros_env", "ROS environment", self._probe_ros_env),
            ("robot_name", "Robot name", self._probe_name),
            ("robot_reachable", "Robot reachable", self._probe_reachable),
            ("bridge", "Bridge", lambda: self._probe_bridge(link)),
            ("robot_io", "Camera, wheels and sensors", lambda: self._probe_io(link)),
            ("turning", "Turning direction", lambda: (
                bool(turn_checked),
                "Checked" if turn_checked else "Turn him a little and tell me which way he went")),
        ]
        out, blocked = [], False
        for key, title, probe in steps:
            if blocked:
                out.append({"key": key, "title": title, "state": "waiting",
                            "detail": "Waiting for the step above"})
                continue
            try:
                ok, detail = probe()
            except Exception as e:                          # a probe must never break Setup
                ok, detail = False, f"Could not check: {e}"
            out.append({"key": key, "title": title, "state": "ready" if ok else "attention",
                        "detail": detail})
            blocked = not ok
        return out

    def _probe_ros_env(self) -> tuple[bool, str]:
        if time.monotonic() - self._env_ok_at < 60:     # micromamba is slow to ask; it rarely changes
            return True, f"{ROS_ENV} and the catkin workspace are ready"
        mamba = MAMBA if Path(MAMBA).exists() else shutil.which("micromamba")
        if not mamba:
            return False, "micromamba is not installed"
        try:
            out = subprocess.run([mamba, "env", "list", "--json"], capture_output=True,
                                 text=True, timeout=10).stdout
            envs = json.loads(out or "{}").get("envs", [])
        except (OSError, subprocess.SubprocessError, ValueError):
            envs = []
        if not any(Path(e).name == ROS_ENV for e in envs):
            return False, f"The {ROS_ENV} environment is missing"
        if not (ROOT / "catkin_ws" / "devel" / "setup.bash").exists():
            return False, "The robot's message types are not built. Run make build-bridge"
        self._env_ok_at = time.monotonic()
        return True, f"{ROS_ENV} and the catkin workspace are ready"

    def _probe_name(self) -> tuple[bool, str]:
        if self.robot_host in ("localhost", "::1") or self.robot_host.startswith("127."):
            return True, "The ROS master is on this computer"     # a local master, for testing
        try:
            addr = socket.gethostbyname(ROBOT_NAME)
        except OSError:
            return False, f"Add \"{self.robot_host} {ROBOT_NAME}\" to /etc/hosts"
        return True, f"{ROBOT_NAME} is {addr}"

    def _probe_reachable(self) -> tuple[bool, str]:
        try:
            with socket.create_connection((self.robot_host, self.robot_port), timeout=1.0):
                pass
        except OSError:
            return False, f"No answer from the robot at {self.robot_host}"
        return True, f"The robot answers at {self.robot_host}"

    def _probe_bridge(self, link: Link) -> tuple[bool, str]:
        if self._ws is None:
            return False, self._port_error or "The bridge is not running"
        return True, "The bridge is running"

    def _probe_io(self, link: Link) -> tuple[bool, str]:
        if not link.connected:
            return False, link.detail or f"No answer from the robot at {self.robot_host}"
        with self._lock:
            have_sensors = bool(self._raw) and any(v is not None for v in self._raw.values())
        if link.detail:
            return False, link.detail
        if not have_sensors:
            return False, "No sensor readings yet"
        return True, "Pictures, wheels and sensors are all answering"

    # ── patrol routes, stored on the robot ────────────────────────────────────────────────

    def routes(self) -> list[Route]:
        out = self._get("/nav/paths", timeout=5.0)
        names = out.get("paths") or []
        created = out.get("created") or []
        return [Route(name=str(n), saved=str(created[i]) if i < len(created) else "")
                for i, n in enumerate(names)]

    def patrol_start(self, name: str) -> dict:
        out = self._post("/nav/patrol/start", {"name": name, "from_start": True}, timeout=5.0)
        out.setdefault("ok", False)
        if out["ok"]:
            self._patrol_name = name
        return out

    def patrol_stop(self) -> dict:
        out = self._post("/nav/patrol/stop", timeout=5.0)
        out.setdefault("ok", False)
        return out

    def patrol_status(self) -> dict:
        out = self._get("/nav/status", timeout=5.0)
        status = out.get("status", -1)
        # The firmware's status codes are not documented. 0 is taken as idle and -1 as "no
        # answer"; anything else as running. Check on robot day.
        running = isinstance(status, int) and status > 0
        return {"running": running, "name": self._patrol_name if running else None, "status": status}

    def route_save(self, name: str) -> dict:
        out = self._post("/nav/path/save", {"name": name}, timeout=5.0)
        out.setdefault("ok", False)
        return out

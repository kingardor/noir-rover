"""FakeScout: one in-memory Scout and ROS master that the fake `rospy` talks to.

Script it from a test: switch the master off, make the motor node drop its `/cmd_vel`
subscription, let the camera's type appear late, publish frames in the three payload shapes,
ToF readings (inf and NaN included), IMU, odometry (the all-zero quaternion included) and the
battery array, and make the firmware's precise turn return -1.

It integrates every twist the motor node receives into a pose, so a test can see where the
robot "went", and records every publish with a timestamp. Conventions of the fake (the real
robot's are not all known, see proposals/PLAN.md section 4): `linear.y` is forward,
`linear.x` is to the right, and a positive `angular.z` turns him left (`turn_left_sign`).
"""

from __future__ import annotations

import base64
import math
import threading
import time
from dataclasses import dataclass

from tests.fakes.ros._msg import Response
from tests.fakes.ros.geometry_msgs.msg import Twist
from tests.fakes.ros.nav_msgs.msg import Odometry
from tests.fakes.ros.roller_eye import msg as roller_msg
from tests.fakes.ros.roller_eye import srv as roller_srv
from tests.fakes.ros.sensor_msgs.msg import Imu, Range

CMD_VEL = "/cmd_vel"
CAMERA = "/CoreNode/jpg"
TOF = "/SensorNode/tof"
IMU = "/SensorNode/imu"
ODOM = "/MotorNode/vio_odom_relative"
BATTERY = "/SensorNode/simple_battery_status"


class MasterDown(Exception):
    """Raised where real rospy would fail to reach the ROS master."""


@dataclass
class Publish:
    t: float                   # time.monotonic() when it was published
    topic: str
    x: float = 0.0
    y: float = 0.0
    rotate: float = 0.0
    thread: str = ""

    @property
    def zero(self) -> bool:
        return self.x == 0.0 and self.y == 0.0 and self.rotate == 0.0


class FakeScout:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.master_up = True
        self.shutdown = False

        self.init_calls: list[tuple[str, dict]] = []
        self.publishers: dict[str, list] = {}
        self.subscribers: dict[str, list] = {}
        self.publishes: list[Publish] = []
        self.calls: list[tuple[float, str, dict]] = []
        self.topic_queries: list[str] = []        # thread names that asked the master for topics

        # The motor node: listens on /cmd_vel and links to publishers as they register.
        self.motor_listening = True
        self.motor_links: set[int] = set()
        self.publishers_created = 0

        # Message types the master knows; the camera's appears late on the real robot.
        self.camera_type_known = False
        self.battery_type_known = True

        # Firmware scripting.
        self.roll_ret = 0
        self.move_ret = 0
        self.action_ret = 0
        self.services_down: set[str] = set()
        self.routes: list[tuple[str, str]] = [("Hallway loop", "2026-11-20 21:04:00")]
        self.nav_status = 0

        # The body.
        self.turn_left_sign = 1.0      # +1: a positive angular.z turns him left
        self.roll_left_sign = 1.0      # +1: a positive algo_roll angle turns him left
        self.x = 0.0                   # metres, world frame, heading 0 along +x
        self.y = 0.0
        self.yaw = 0.0                 # radians, positive = turned left
        self.cmd = (0.0, 0.0, 0.0)     # raw (x right, y forward, angular z) being executed
        self._t = time.monotonic()
        self.auto_sensors = True       # publish IMU and odometry whenever the body moves
        self.odom_initialised = False  # False: odometry carries the all-zero quaternion

    # ── master ────────────────────────────────────────────────────────────────────────────

    def wait_for_master(self) -> None:
        """init_node blocks while the robot is off, as a node that cannot register would."""
        while not self.master_up and not self.shutdown:
            time.sleep(0.01)

    def require_master(self) -> None:
        if not self.master_up:
            raise MasterDown("Unable to communicate with master!")

    def published_topics(self) -> list[list[str]]:
        self.topic_queries.append(threading.current_thread().name)
        self.require_master()
        with self.lock:
            topics = [t for t, pubs in self.publishers.items() if pubs]
        return [[t, "x"] for t in topics + [CAMERA, TOF, IMU, ODOM, BATTERY]]

    def topic_class(self, topic: str):
        if not self.master_up:
            return None, None, None
        if topic == CAMERA:
            return (roller_msg.frame, topic, None) if self.camera_type_known else (None, None, None)
        if topic == BATTERY:
            return (roller_msg.status, topic, None) if self.battery_type_known else (None, None, None)
        return None, None, None

    # ── publishers and subscribers ────────────────────────────────────────────────────────

    def add_publisher(self, pub) -> None:
        with self.lock:
            self.publishers.setdefault(pub.topic, []).append(pub)
            if pub.topic == CMD_VEL:
                self.publishers_created += 1
                if self.motor_listening and self.master_up:
                    # The master sends publisherUpdate; the motor node connects to the new one.
                    self.motor_links.add(id(pub))

    def remove_publisher(self, pub) -> None:
        with self.lock:
            pubs = self.publishers.get(pub.topic, [])
            if pub in pubs:
                pubs.remove(pub)
            self.motor_links.discard(id(pub))

    def connections(self, pub) -> int:
        with self.lock:
            return 1 if pub.topic == CMD_VEL and id(pub) in self.motor_links else 0

    def drop_motor_subscription(self) -> None:
        """What the motor node did after a bridge restart: it stops listening to the old
        publisher and only re-links when a new one registers."""
        with self.lock:
            self.motor_links.clear()

    def add_subscriber(self, sub) -> None:
        with self.lock:
            self.subscribers.setdefault(sub.topic, []).append(sub)

    def remove_subscriber(self, sub) -> None:
        with self.lock:
            subs = self.subscribers.get(sub.topic, [])
            if sub in subs:
                subs.remove(sub)

    def subscribed(self, topic: str) -> bool:
        with self.lock:
            return bool(self.subscribers.get(topic))

    def deliver(self, topic: str, msg) -> None:
        with self.lock:
            subs = list(self.subscribers.get(topic, []))
        for sub in subs:
            sub.callback(msg)

    def on_publish(self, pub, msg) -> None:
        if pub.topic != CMD_VEL:
            return
        x, y, r = float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)
        with self.lock:
            self.publishes.append(Publish(time.monotonic(), pub.topic, x, y, r,
                                          threading.current_thread().name))
            linked = id(pub) in self.motor_links and self.master_up
        if linked:
            self.drive(x, y, r)

    # ── the body ──────────────────────────────────────────────────────────────────────────

    def advance(self) -> None:
        with self.lock:
            now = time.monotonic()
            dt, self._t = now - self._t, now
            right, forward, turn = self.cmd
            self._move_body(forward * dt, right * dt)
            self.yaw += turn * self.turn_left_sign * dt

    def _move_body(self, forward: float, right: float) -> None:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += forward * c + right * s
        self.y += forward * s - right * c

    def drive(self, x: float, y: float, rotate: float) -> None:
        with self.lock:
            self.advance()
            self.cmd = (x, y, rotate)
        if self.auto_sensors:
            self.publish_imu(gyro_z=rotate * self.turn_left_sign)
            self.publish_odom()

    def pose(self) -> dict:
        with self.lock:
            self.advance()
            return {"x": self.x, "y": self.y, "heading_deg": math.degrees(self.yaw)}

    def cmd_vel_publishes(self, since: float = 0.0) -> list[Publish]:
        with self.lock:
            return [p for p in self.publishes if p.topic == CMD_VEL and p.t >= since]

    # ── sensor topics ─────────────────────────────────────────────────────────────────────

    def camera_appears(self) -> None:
        self.camera_type_known = True

    def publish_frame(self, jpeg: bytes, shape: str = "bytes") -> None:
        if shape == "bytes":
            data = jpeg
        elif shape == "list":
            data = list(jpeg)
        elif shape == "base64":
            data = base64.b64encode(jpeg).decode()
        else:
            raise ValueError(shape)
        self.deliver(CAMERA, roller_msg.frame(data=data))

    def publish_tof(self, metres: float) -> None:
        self.deliver(TOF, Range(range=metres))

    def publish_imu(self, gyro_z: float = 0.0, accel=(0.0, 0.0, 9.81)) -> None:
        m = Imu()
        m.angular_velocity.z = gyro_z
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = accel
        self.deliver(IMU, m)

    def publish_odom(self) -> None:
        with self.lock:
            m = Odometry()
            p = m.pose.pose
            p.position.x, p.position.y = self.x, self.y
            if self.odom_initialised:
                p.orientation.z = math.sin(self.yaw / 2)
                p.orientation.w = math.cos(self.yaw / 2)
            m.twist.twist.linear.x, m.twist.twist.linear.y = self.cmd[0], self.cmd[1]
            m.twist.twist.angular.z = self.cmd[2]
        self.deliver(ODOM, m)

    def publish_battery(self, status: list[int]) -> None:
        self.deliver(BATTERY, roller_msg.status(status=list(status)))

    # ── services ──────────────────────────────────────────────────────────────────────────

    def service_available(self, name: str) -> None:
        self.require_master()
        if name in self.services_down:
            raise MasterDown(f"timeout exceeded while waiting for service {name}")

    def call(self, name: str, srv_class, kwargs: dict) -> Response:
        self.service_available(name)
        for k in kwargs:
            if k not in srv_class._request:
                raise TypeError(f"{srv_class._type} has no request field {k}")
        with self.lock:
            self.calls.append((time.monotonic(), name, dict(kwargs)))
        out = dict(srv_class._response)
        out.update(self._serve(name.rsplit("/", 1)[-1], kwargs) or {})
        return Response(out)

    def calls_to(self, short: str) -> list[dict]:
        with self.lock:
            return [kw for _, name, kw in self.calls if name.endswith("/" + short)]

    def _serve(self, short: str, kw: dict) -> dict | None:
        if short == "algo_move":
            if self.move_ret == 0:
                with self.lock:
                    self.advance()
                    self._move_body(kw["yDistance"], kw["xDistance"])
            return {"ret": self.move_ret}
        if short == "algo_roll":
            if self.roll_ret == 0:
                with self.lock:
                    self.advance()
                    self.yaw += kw["angle"] * self.roll_left_sign
            return {"ret": self.roll_ret}
        if short == "algo_action":
            return {"ret": self.action_ret}
        if short == "nav_list_path":
            names = [n for n, _ in self.routes]
            return {"name_list": names, "create_time_list": [t for _, t in self.routes],
                    "path_list": [f"/userdata/nav/{n}" for n in names], "size_list": [0] * len(names)}
        if short == "nav_patrol":
            if kw["name"] not in [n for n, _ in self.routes]:
                return {"ret": -1}
            self.nav_status = 1
            return {"ret": 0}
        if short in ("nav_patrol_stop", "nav_cancel"):
            self.nav_status = 0
            return None
        if short == "nav_get_status":
            return {"status": self.nav_status}
        if short == "nav_path_save":
            self.routes.append((kw["name"], "2026-11-26 12:00:00"))
            return None
        return None


# Kept importable for tests that want to build a twist by hand.
__all__ = ["FakeScout", "MasterDown", "Publish", "Twist", "roller_srv"]

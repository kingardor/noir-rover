#!/usr/bin/env python3
"""A fake Moorebot Scout as real ROS nodes, for testing the bridge against a local roscore.

Runs in ros_env with catkin_ws sourced:

    source catkin_ws/devel/setup.bash
    ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1 python scripts/fake_scout_node.py

It publishes what the Scout publishes, with the Scout's own types where they are custom:
`/CoreNode/jpg` (roller_eye/frame), `/SensorNode/tof`, `/SensorNode/imu`,
`/MotorNode/vio_odom_relative` and `/SensorNode/simple_battery_status` (roller_eye/status). It
subscribes to `/cmd_vel` and integrates it into a pose, and serves `/UtilNode/algo_*` and
`/NavPathNode/nav_*` with the roller_eye service types.

Conventions of this fake, not of the real robot (which are unverified): `linear.y` forward,
`linear.x` right, positive `angular.z` turns left, positive `algo_roll` angle turns left.

With `--state FILE` it writes what it is doing as JSON 20 times a second, so a test can see
where the robot "went".
"""

import argparse
import json
import math
import os
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Range

from roller_eye.msg import frame, status
from roller_eye.srv import (
    algo_action, algo_actionResponse,
    algo_move, algo_moveResponse,
    algo_roll, algo_rollResponse,
    nav_cancel, nav_cancelResponse,
    nav_get_status, nav_get_statusResponse,
    nav_list_path, nav_list_pathResponse,
    nav_path_save, nav_path_saveResponse,
    nav_patrol, nav_patrolResponse,
    nav_patrol_stop, nav_patrol_stopResponse,
)

# A tiny stand-in picture: JPEG start and end markers around some bytes. Nothing decodes it.
JPEG = b"\xff\xd8\xff\xe0" + b"fake scout frame " * 8 + b"\xff\xd9"


class FakeScout:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.x = self.y = self.yaw = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_count = 0
        self.zero_count = 0
        self.last_cmd_at = 0.0
        self.calls = []
        self.routes = [("Hallway loop", "2026-11-20 21:04:00")]
        self.nav_status = 0
        self._t = time.monotonic()
        self.seq = 0

        self.pub_jpg = rospy.Publisher("/CoreNode/jpg", frame, queue_size=1)
        self.pub_tof = rospy.Publisher("/SensorNode/tof", Range, queue_size=1)
        self.pub_imu = rospy.Publisher("/SensorNode/imu", Imu, queue_size=1)
        self.pub_odom = rospy.Publisher("/MotorNode/vio_odom_relative", Odometry, queue_size=1)
        self.pub_bat = rospy.Publisher("/SensorNode/simple_battery_status", status, queue_size=1)
        rospy.Subscriber("/cmd_vel", Twist, self.on_cmd_vel, queue_size=10)

        for name, cls, fn in (
            ("/UtilNode/algo_move", algo_move, self.srv_move),
            ("/UtilNode/algo_action", algo_action, self.srv_action),
            ("/UtilNode/algo_roll", algo_roll, self.srv_roll),
            ("/NavPathNode/nav_list_path", nav_list_path, self.srv_list),
            ("/NavPathNode/nav_patrol", nav_patrol, self.srv_patrol),
            ("/NavPathNode/nav_patrol_stop", nav_patrol_stop, self.srv_patrol_stop),
            ("/NavPathNode/nav_cancel", nav_cancel, self.srv_cancel),
            ("/NavPathNode/nav_get_status", nav_get_status, self.srv_status),
            ("/NavPathNode/nav_path_save", nav_path_save, self.srv_save),
        ):
            rospy.Service(name, cls, fn)

    # ── the body ──────────────────────────────────────────────────────────────────────────

    def advance(self):
        now = time.monotonic()
        dt, self._t = now - self._t, now
        right, forward, turn = self.cmd
        self.move_body(forward * dt, right * dt)
        self.yaw += turn * dt

    def move_body(self, forward, right):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += forward * c + right * s
        self.y += forward * s - right * c

    def on_cmd_vel(self, msg):
        with self.lock:
            self.advance()
            self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.cmd_count += 1
            if self.cmd == (0.0, 0.0, 0.0):
                self.zero_count += 1
            self.last_cmd_at = time.time()

    # ── services ──────────────────────────────────────────────────────────────────────────

    def record(self, name, **kw):
        with self.lock:
            self.calls.append({"name": name, **kw})

    def srv_move(self, req):
        self.record("algo_move", x=req.xDistance, y=req.yDistance, speed=req.speed)
        with self.lock:
            self.advance()
            self.move_body(req.yDistance, req.xDistance)
        return algo_moveResponse(ret=0)

    def srv_action(self, req):
        self.record("algo_action", x=req.xSpeed, y=req.ySpeed, rotate=req.rotatedSpeed, time=req.time)
        return algo_actionResponse(ret=0)

    def srv_roll(self, req):
        self.record("algo_roll", angle=req.angle, speed=req.rotatedSpeed, timeout=req.timeout)
        if self.args.roll_ret == 0:
            with self.lock:
                self.advance()
                self.yaw += req.angle
        return algo_rollResponse(ret=self.args.roll_ret)

    def srv_list(self, req):
        names = [n for n, _ in self.routes]
        return nav_list_pathResponse(path_list=names, size_list=[0] * len(names),
                                     create_time_list=[t for _, t in self.routes], name_list=names)

    def srv_patrol(self, req):
        self.record("nav_patrol", name=req.name, from_start=req.isFromOutStart)
        if req.name not in [n for n, _ in self.routes]:
            return nav_patrolResponse(ret=-1)
        self.nav_status = 1
        return nav_patrolResponse(ret=0)

    def srv_patrol_stop(self, req):
        self.nav_status = 0
        return nav_patrol_stopResponse()

    def srv_cancel(self, req):
        self.nav_status = 0
        return nav_cancelResponse()

    def srv_status(self, req):
        return nav_get_statusResponse(status=self.nav_status)

    def srv_save(self, req):
        self.routes.append((req.name, time.strftime("%Y-%m-%d %H:%M:%S")))
        return nav_path_saveResponse()

    # ── publishing ────────────────────────────────────────────────────────────────────────

    def publish(self, tick):
        with self.lock:
            self.advance()
            x, y, yaw, cmd = self.x, self.y, self.yaw, self.cmd
        imu = Imu()
        imu.angular_velocity.z = cmd[2]
        imu.linear_acceleration.z = 9.81
        self.pub_imu.publish(imu)
        if tick % 2 == 0:
            od = Odometry()
            od.pose.pose.position.x, od.pose.pose.position.y = x, y
            if self.args.odom:
                od.pose.pose.orientation.z = math.sin(yaw / 2)
                od.pose.pose.orientation.w = math.cos(yaw / 2)
            od.twist.twist.linear.x, od.twist.twist.linear.y = cmd[0], cmd[1]
            od.twist.twist.angular.z = cmd[2]
            self.pub_odom.publish(od)
            self.pub_tof.publish(Range(range=0.8))
        if tick % 5 == 0:
            self.seq += 1
            self.pub_jpg.publish(frame(seq=self.seq, type=frame.VIDEO_STREAM_JPG, data=JPEG))
        if tick % 50 == 0:
            self.pub_bat.publish(status(status=[1, 80]))
        if self.args.state and tick % 2 == 0:
            self.write_state()

    def write_state(self):
        with self.lock:
            state = {"x": self.x, "y": self.y, "heading_deg": math.degrees(self.yaw),
                     "cmd": list(self.cmd), "cmd_count": self.cmd_count,
                     "zero_count": self.zero_count, "last_cmd_at": self.last_cmd_at,
                     "calls": list(self.calls), "pid": os.getpid()}
        tmp = self.args.state + ".tmp"
        with open(tmp, "w") as f:
            json.dump(state, f)
        os.replace(tmp, self.args.state)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--state", default="", help="write the fake's state here as JSON")
    ap.add_argument("--roll-ret", type=int, default=0, help="what algo_roll returns (-1: refuse)")
    ap.add_argument("--odom", action="store_true", help="publish a valid odometry quaternion")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("fake_scout", anonymous=False, disable_signals=False)
    scout = FakeScout(args)
    rospy.loginfo("[FAKE SCOUT] up")
    rate = rospy.Rate(50)
    tick = 0
    while not rospy.is_shutdown():
        scout.publish(tick)
        tick += 1
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            break


if __name__ == "__main__":
    main()

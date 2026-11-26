"""Against a real ROS master on this Mac: roscore, the fake Scout as real rospy nodes
(scripts/fake_scout_node.py) and the real bridge launched by scripts/start_bridge.sh, driven by
the real `ScoutRobot`. Needs ros_env and a built catkin_ws:

    uv run pytest -m ros tests/bridge -q

Every process it starts is stopped again, even when a test fails.
"""

from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

import pytest

from src.robot.scout import MAMBA, ROOT, ScoutRobot
from tests.bridge.conftest import free_port, wait_for

pytestmark = pytest.mark.ros

MASTER = "http://localhost:11311"
ENV = {"ROS_MASTER_URI": MASTER, "ROS_IP": "127.0.0.1", "ROS_HOSTNAME": "localhost"}


def _port_open(host: str, port: int) -> bool:
    try:
        with socket.create_connection((host, port), timeout=0.3):
            return True
    except OSError:
        return False


def _spawn(cmd: str, log: Path) -> subprocess.Popen:
    env = {**os.environ, **ENV}
    return subprocess.Popen([MAMBA, "run", "-n", "ros_env", "bash", "-c", cmd], cwd=ROOT, env=env,
                            stdout=log.open("w"), stderr=subprocess.STDOUT, start_new_session=True)


def _stop(p: subprocess.Popen | None) -> None:
    if p is None or p.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 5), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
        try:
            os.killpg(p.pid, sig)
        except OSError:
            return
        try:
            p.wait(timeout=wait)
            return
        except subprocess.TimeoutExpired:
            continue


@pytest.fixture(scope="module")
def ros_world(tmp_path_factory):
    if not Path(MAMBA).exists() or not (ROOT / "catkin_ws" / "devel" / "setup.bash").exists():
        pytest.skip("needs micromamba, ros_env and a built catkin_ws (make build-bridge)")
    if _port_open("127.0.0.1", 11311):
        pytest.skip("something is already listening on 11311; stop that ROS master first")

    tmp = tmp_path_factory.mktemp("ros")
    state = tmp / "scout.json"
    procs: list[subprocess.Popen] = []
    robot = None
    try:
        procs.append(_spawn("exec roscore -p 11311", tmp / "roscore.log"))
        assert wait_for(lambda: _port_open("127.0.0.1", 11311), timeout=30, step=0.2), \
            (tmp / "roscore.log").read_text()
        procs.append(_spawn(
            f"source catkin_ws/devel/setup.bash && exec python scripts/fake_scout_node.py "
            f"--state {state} --roll-ret -1", tmp / "fake_scout.log"))
        assert wait_for(state.exists, timeout=30, step=0.2), (tmp / "fake_scout.log").read_text()

        robot = ScoutRobot(MASTER, "127.0.0.1", port=free_port(), start_timeout=60,
                           restart_delay=(1.0, 5.0), http_timeout=5.0)
        robot.start()
        assert wait_for(lambda: robot.link().connected and robot.link().detail in ("", "No pictures from the camera yet"),
                        timeout=30, step=0.2), robot.link()

        def read_state() -> dict:
            try:
                return json.loads(state.read_text())
            except (OSError, ValueError):
                return {}

        yield robot, read_state, tmp
    finally:
        if robot is not None:
            robot.close()
        for p in reversed(procs):
            _stop(p)


def test_frames_arrive_through_a_real_master(ros_world):
    robot, _, _ = ros_world
    assert wait_for(lambda: robot.frame() is not None, timeout=10, step=0.1), robot.link()
    assert robot.frame().jpeg.startswith(b"\xff\xd8")
    assert wait_for(lambda: robot.sensors().range_m == 0.8 and robot.sensors().battery_pct == 80,
                    timeout=5, step=0.1), robot.raw_sensors()
    assert robot.link().detail == ""


def test_a_held_twist_moves_the_fake_and_stops_when_the_hold_expires(ros_world):
    robot, state, _ = ros_world
    assert wait_for(lambda: robot.link().detail == "", timeout=10, step=0.1), robot.link()
    before = state()
    assert robot.twist(forward=0.2, right=0.0, turn_left=0.0, hold_s=0.5)
    assert wait_for(lambda: state().get("cmd") == [0.0, 0.2, 0.0], timeout=2, step=0.02)
    assert wait_for(lambda: state().get("cmd") == [0.0, 0.0, 0.0], timeout=2, step=0.05)
    after = state()
    assert after["cmd_count"] - before["cmd_count"] >= 10       # re-published while held
    assert after["zero_count"] - before["zero_count"] == 1      # then exactly one zero
    assert 0.05 < after["x"] - before["x"] < 0.2
    time.sleep(0.3)
    assert state()["cmd_count"] == after["cmd_count"]           # and silence


def test_a_precise_move_and_a_turn_complete(ros_world):
    robot, state, _ = ros_world
    before = state()
    out = robot.move_precise(forward_m=0.3, right_m=0.0)
    assert out["ok"], out
    assert wait_for(lambda: state()["x"] - before["x"] > 0.29, timeout=2, step=0.05)

    before = state()
    out = robot.turn_precise(30)                 # the fake refuses algo_roll: gyro fallback
    assert out["ok"] and out["mode"] == "imu", out
    assert wait_for(lambda: state()["cmd"] == [0.0, 0.0, 0.0], timeout=2, step=0.05)
    turned = state()["heading_deg"] - before["heading_deg"]
    assert turned > 0.9 * 30, turned            # left


def test_restarting_the_bridge_reconnects_cmd_vel(ros_world):
    robot, state, _ = ros_world
    out = robot.reconnect()
    assert out["ok"] and out["restarted"], out
    assert wait_for(lambda: robot.link().connected and robot.link().detail == "",
                    timeout=30, step=0.2), robot.link()
    before = state()["cmd_count"]
    assert robot.twist(forward=0.1, right=0.0, turn_left=0.0, hold_s=0.3)
    assert wait_for(lambda: state()["cmd_count"] > before + 3, timeout=3, step=0.05)

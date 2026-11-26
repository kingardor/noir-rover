"""End to end, still offline: the real bridge app served by uvicorn on a free port, fake ROS
underneath, driven by the real `ScoutRobot` client the app uses."""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import pytest

from scripts.bridge_port import release_bridge_port
from src.robot.scout import ROOT, ScoutRobot
from tests.bridge.conftest import JPEG, free_port, wait_for


@pytest.fixture
def robot(served):
    r = ScoutRobot(manage_bridge=False, port=served.port, link_delay=(0.05, 0.5))
    r.start()
    assert wait_for(lambda: r.link().connected, timeout=3.0), r.link()
    # The bridge's first word to the wheels is one zero; let it go out before a test begins.
    assert wait_for(lambda: bool(served.world.cmd_vel_publishes()), timeout=2.0)
    yield r
    r.close()


def last_nonzero(world):
    pubs = [p for p in world.cmd_vel_publishes() if not p.zero]
    return pubs[-1] if pubs else None


def test_twist_reaches_the_motor_node_on_the_right_raw_axis(robot, served):
    world = served.world
    assert robot.twist(forward=0.2, right=0.0, turn_left=0.0)
    assert wait_for(lambda: last_nonzero(world) is not None)
    p = last_nonzero(world)
    assert (p.x, p.y, p.rotate) == (0.0, 0.2, 0.0)            # linear.y is forward
    assert robot.twist(forward=0.0, right=0.15, turn_left=0.0)
    assert wait_for(lambda: last_nonzero(world).x == 0.15)
    assert robot.twist(forward=0.0, right=0.0, turn_left=2.0)
    assert wait_for(lambda: last_nonzero(world).rotate == 2.0)  # positive = left by default
    # Beyond the limits or not a number: refused before it leaves the app.
    assert not robot.twist(forward=1.6, right=0.0, turn_left=0.0)
    assert not robot.twist(forward=float("nan"), right=0.0, turn_left=0.0)
    # The hold expires by itself with one zero.
    assert wait_for(lambda: world.cmd_vel_publishes()[-1].zero, timeout=1.0)


def test_turn_sign_setting_flips_the_raw_turn(served):
    r = ScoutRobot(manage_bridge=False, port=served.port, turn_sign=-1, link_delay=(0.05, 0.5))
    r.start()
    try:
        assert wait_for(lambda: r.link().connected, timeout=3.0)
        assert r.twist(0.0, 0.0, 2.0)
        assert wait_for(lambda: last_nonzero(served.world) is not None)
        assert last_nonzero(served.world).rotate == -2.0
    finally:
        r.close()


def test_frames_and_sensors_arrive(robot, served):
    world = served.world
    world.camera_appears()
    served.ros._subscribe_camera()
    got = []
    robot.on_frame(got.append)
    world.publish_frame(JPEG, shape="list")
    assert wait_for(lambda: robot.frame() is not None and robot.frame().jpeg == JPEG)
    assert got and got[-1].jpeg == JPEG and got[-1].id == robot.frame().id
    assert robot.link().camera is True

    world.publish_tof(0.48)
    world.publish_battery([1, 64])
    world.publish_imu(0.5)
    assert wait_for(lambda: robot.sensors().range_m == 0.48 and robot.sensors().battery_pct == 64
                    and robot.sensors().yaw_rate != 0)        # the three readings can land in two pushes
    s = robot.sensors()
    assert s.charging is False and s.yaw_rate == pytest.approx(28.65, abs=0.05)
    assert s.odom_ok is False                                   # all-zero quaternion
    world.publish_tof(float("inf"))
    assert wait_for(lambda: robot.sensors().range_m is None)


def test_a_turn_left_ends_up_left(robot, served):
    world = served.world
    out = robot.turn_precise(40)
    assert out["ok"] and out["mode"] == "firmware"
    assert world.pose()["heading_deg"] == pytest.approx(40)

    world.roll_ret = -1                        # the firmware refuses: the gyro turn takes over
    world.publish_imu(0.0)
    before = world.pose()["heading_deg"]
    out = robot.turn_precise(25)
    assert out["ok"] and out["mode"] == "imu" and out["achieved_deg"] >= 0.95 * 25
    assert world.pose()["heading_deg"] - before > 0.95 * 25
    assert world.cmd_vel_publishes()[-1].zero


def test_precise_move_and_patrol_through_the_client(robot, served):
    world = served.world
    out = robot.move_precise(forward_m=0.3, right_m=0.0)
    assert out["ok"] and out["mode"] == "firmware"
    assert world.pose()["x"] == pytest.approx(0.3)
    assert [r.name for r in robot.routes()] == ["Hallway loop"]
    assert robot.patrol_start("Hallway loop")["ok"]
    assert robot.patrol_status() == {"running": True, "name": "Hallway loop", "status": 1}
    assert robot.patrol_stop()["ok"]
    assert robot.patrol_status()["running"] is False
    assert robot.route_save("Kitchen")["ok"]
    world.move_ret = -1
    assert robot.move_precise(0.3, 0.0)["ok"] is False


def test_halt_stops_a_held_command(robot, served):
    world = served.world
    assert robot.twist(0.25, 0.0, 0.0, hold_s=1.0)
    assert wait_for(lambda: served.bridge_obj.holding)
    robot.halt()
    assert not served.bridge_obj.holding
    assert world.cmd_vel_publishes()[-1].zero
    assert world.calls_to("algo_action")[-1]["time"] == 200


def test_link_loss_is_noticed_on_both_sides(robot, served):
    world = served.world
    assert robot.twist(0.25, 0.0, 0.0, hold_s=1.0)
    assert wait_for(lambda: served.bridge_obj.holding)
    robot._close_ws()                          # the app's socket drops
    assert wait_for(lambda: not served.bridge_obj.holding, timeout=0.5)
    assert world.cmd_vel_publishes()[-1].zero
    # The client reconnects by itself.
    assert wait_for(lambda: robot.link().connected, timeout=3.0)

    served.server.should_exit = True           # now the bridge itself goes away
    assert wait_for(lambda: not robot.link().connected, timeout=4.0)
    assert robot.link().detail == "The bridge is not running"
    assert robot.twist(0.1, 0.0, 0.0) is False


def test_link_detail_says_what_is_wrong(robot, served):
    world, b = served.world, served.bridge_obj
    assert wait_for(lambda: robot.link().detail == "No pictures from the camera yet")
    world.drop_motor_subscription()
    assert wait_for(lambda: robot.link().detail == "The motor node is not listening yet")
    world.master_up = False
    b.refresh_link()
    assert wait_for(lambda: robot.link().detail == "No answer from the robot at 10.42.0.1")
    assert robot.link().connected is False


def test_checks_wait_for_the_step_above(robot, served, monkeypatch):
    monkeypatch.setattr(robot, "_probe_ros_env", lambda: (True, "ok"))
    monkeypatch.setattr(robot, "_probe_name", lambda: (True, "ok"))
    monkeypatch.setattr(robot, "_probe_reachable", lambda: (True, "ok"))
    served.world.camera_appears()
    served.ros._subscribe_camera()
    served.world.publish_frame(JPEG)
    served.world.publish_tof(0.5)
    assert wait_for(lambda: robot.link().camera and robot.sensors().range_m == 0.5)

    checks = robot.checks(turn_checked=False)
    assert [c["key"] for c in checks] == ["ros_env", "robot_name", "robot_reachable", "bridge",
                                          "robot_io", "turning"]
    assert [c["state"] for c in checks] == ["ready"] * 5 + ["attention"]
    assert robot.checks(turn_checked=True)[-1]["state"] == "ready"

    monkeypatch.setattr(robot, "_probe_name", lambda: (False, "Add it to /etc/hosts"))
    states = [c["state"] for c in robot.checks(turn_checked=True)]
    assert states == ["ready", "attention", "waiting", "waiting", "waiting", "waiting"]
    assert all(set(c) == {"key", "title", "state", "detail"} for c in robot.checks())


# ── Child supervision, with dummy children ───────────────────────────────────────────────

def test_an_unrelated_listener_survives_start_and_reconnect():
    port = free_port()
    stale = subprocess.Popen([sys.executable, "-c",
                              "import socket, time; s = socket.socket(); "
                              f"s.bind(('127.0.0.1', {port})); s.listen(); time.sleep(30)"])
    try:
        assert wait_for(lambda: subprocess.run(["lsof", "-ti", f"tcp:{port}"], capture_output=True,
                                               text=True).stdout.strip() != "", timeout=3.0)
        robot = ScoutRobot(port=port, launch=lambda env: pytest.fail("port is occupied"))
        try:
            robot.start()
            assert f"port {port} is occupied" in robot.link().detail
            assert not robot.reconnect()["restarted"]
            assert robot._get("/status")["error"] == robot.link().detail
            assert robot._post("/halt")["error"] == robot.link().detail
            assert stale.poll() is None
        finally:
            robot.close()
    finally:
        if stale.poll() is None:
            stale.kill()
        stale.wait()


def test_only_an_orphaned_bridge_from_this_checkout_is_reclaimed(tmp_path):
    port = free_port()
    bridge_dir = tmp_path / "ros-noetic"
    bridge_dir.mkdir()
    (bridge_dir / "bridge.py").write_text(
        "async def app(scope, receive, send):\n    raise NotImplementedError\n")
    command = [sys.executable, "-m", "uvicorn", "bridge:app", "--host", "127.0.0.1",
               "--port", str(port), "--log-level", "warning"]
    # Start an orphan under the same command and working directory as a surviving bridge.
    # Its fake ASGI app never imports ROS or opens a connection to a robot.
    start = ("import subprocess, sys; p = subprocess.Popen(sys.argv[1:], start_new_session=True, "
             "stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL); print(p.pid)")
    pid = int(subprocess.check_output([sys.executable, "-c", start, *command], cwd=bridge_dir))
    try:
        assert wait_for(lambda: subprocess.run(["lsof", "-nP", "-a", "-tiTCP:" + str(port), "-sTCP:LISTEN"],
                        capture_output=True, text=True).stdout.strip() == str(pid), timeout=5)
        with pytest.raises(RuntimeError, match="occupied"):
            release_bridge_port(port, tmp_path / "other-checkout")
        release_bridge_port(port, bridge_dir)
        pid = None
    finally:
        if pid:
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass


def test_launcher_preserves_settings_as_literal_values(tmp_path):
    project = tmp_path / "checkout with an apostrophe's space"
    scripts = project / "scripts"
    scripts.mkdir(parents=True)
    (project / "ros-noetic").mkdir()
    setup = project / "catkin_ws/devel/setup.bash"
    setup.parent.mkdir(parents=True)
    setup.touch()
    for file in ("bridge_port.py", "start_bridge.sh"):
        shutil.copy(ROOT / "scripts" / file, scripts / file)
    mamba = tmp_path / "mamba"
    mamba.write_text('#!/bin/sh\nshift 3\nexec "$@"\n')
    mamba.chmod(0o755)
    python = tmp_path / "python"
    python.write_text("#!" + sys.executable + "\nimport os, sys, json\n"
                      "print(json.dumps([os.getcwd(), os.environ['ROS_MASTER_URI'], "
                      "os.environ['ROS_IP'], sys.argv[1:]]))\n")
    python.chmod(0o755)
    port = str(free_port())
    master, ip = "http://local test's name", "literal address's text"
    env = {**os.environ, "MAMBA": str(mamba), "ROS_MASTER_URI": master, "ROS_IP": ip, "BRIDGE_PORT": port,
           "PATH": str(tmp_path) + os.pathsep + os.environ["PATH"]}
    out = subprocess.check_output(["bash", str(scripts / "start_bridge.sh")], env=env, text=True)
    cwd, master_seen, ip_seen, argv = json.loads(out)
    assert (Path(cwd), master_seen, ip_seen) == (project / "ros-noetic", master, ip)
    assert argv == ["-m", "uvicorn", "bridge:app", "--host", "127.0.0.1", "--port", port, "--log-level", "warning"]


def test_a_child_that_dies_is_restarted_with_a_growing_delay(monkeypatch):
    monkeypatch.setattr(ScoutRobot, "_kill_stale", lambda self: None)
    started = []

    def launch(env):
        started.append(time.monotonic())
        assert env["ROS_MASTER_URI"] == "http://localhost:11311" and env["ROS_IP"] == "127.0.0.1"
        return subprocess.Popen(["/usr/bin/false"])

    r = ScoutRobot("http://localhost:11311", "127.0.0.1", port=free_port(), launch=launch,
                   start_timeout=0.2, restart_delay=(0.02, 0.16), link_delay=(0.05, 0.1))
    r.start()
    try:
        assert wait_for(lambda: len(started) >= 5, timeout=3.0)
    finally:
        r.close()
    gaps = [b - a for a, b in zip(started, started[1:])]
    # gaps[0] includes start()'s wait for /status; after that each wait doubles (0.04, 0.08, 0.16).
    assert gaps[3] > gaps[1] + 0.05 and r.restarts >= 4
    assert max(gaps) < 0.6                      # capped
    n = len(started)
    time.sleep(0.25)
    assert len(started) == n                    # close() ends supervision
    assert r.link().detail == "The bridge is not running"


def test_reconnect_restarts_the_child_on_purpose(monkeypatch):
    monkeypatch.setattr(ScoutRobot, "_kill_stale", lambda self: None)
    children = []

    def launch(env):
        p = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
        children.append(p)
        return p

    r = ScoutRobot(port=free_port(), launch=launch, start_timeout=0.1,
                   restart_delay=(0.05, 0.4), link_delay=(0.05, 0.1))
    r.start()
    try:
        assert len(children) == 1
        out = r.reconnect()
        assert out["restarted"] is True
        assert len(children) == 2
        assert children[0].poll() is not None and children[1].poll() is None
        time.sleep(0.25)
        assert len(children) == 2 and r.restarts == 0   # a deliberate restart is not a crash
    finally:
        r.close()
    assert all(c.poll() is not None for c in children)

"""One test per lesson the bridge is responsible for (proposals/PLAN.md sections 3 and 4).

These run the real, untouched `scoutros.py` and the real `bridge.py` on the fake ROS. A failing
test's name says which lesson broke.
"""

from __future__ import annotations

import json
import math
import struct
import threading
import time

import pytest

from src.robot.scout import sensors_from_raw
from tests.bridge.conftest import JPEG, FakeClock, FastTime, wait_for
from tests.fakes.ros import ROS_DIR
from tests.fakes.ros.scout import CAMERA, CMD_VEL


def nonzero(pubs):
    return [p for p in pubs if not p.zero]


# ── Talking to the robot ─────────────────────────────────────────────────────────────────

def test_node_uses_no_fixed_xmlrpc_port_and_disables_signals(ros, world):
    assert len(world.init_calls) == 1
    name, kwargs = world.init_calls[0]
    assert name == "scout_api"
    assert kwargs.get("disable_signals") is True
    assert "xmlrpc_port" not in kwargs and "tcpros_port" not in kwargs
    # Nor may the launcher or the bridge pin it some other way.
    launcher = (ROS_DIR.parent / "scripts" / "start_bridge.sh").read_text()
    assert "XMLRPC" not in launcher and "11323" not in launcher
    assert "xmlrpc" not in (ROS_DIR / "bridge.py").read_text().lower()


def test_bridge_answers_while_the_robot_is_off(stack, world):
    from fastapi.testclient import TestClient

    world.master_up = False                   # init_node blocks until the master appears
    app = stack.bridge.create_app(init_ros=True)
    with TestClient(app) as c:
        t0 = time.monotonic()
        r = c.get("/status")
        assert r.status_code == 200 and time.monotonic() - t0 < 1.0
        assert r.json()["ros_connected"] is False
        assert app.state.ros._inited is False
        world.master_up = True
        assert wait_for(lambda: app.state.ros._inited, timeout=2.0)


def test_cmd_vel_publisher_is_recreated_after_5s_without_a_subscriber(stack, world):
    fast = FastTime(factor=100.0)
    stack.scoutros.time = fast                # scoutros's 2 s / 5 s waits, 100x faster
    ros = stack.scoutros.ScoutROS("scout_api")
    ros.init()
    first = ros._cmd_vel_pub
    assert first.get_num_connections() == 1

    world.drop_motor_subscription()           # what the motor node did after a bridge restart
    dropped_at = fast.time()
    assert wait_for(lambda: world.publishers_created == 2, timeout=2.0)
    assert fast.time() - dropped_at >= 5.0    # not before 5 s
    assert ros._cmd_vel_pub is not first
    assert ros._cmd_vel_pub.get_num_connections() == 1
    assert ros.publish_twist(0.0, 0.2, 0.0)
    assert world.pose()["x"] >= 0.0 and world.cmd == (0.0, 0.2, 0.0)


def test_camera_is_subscribed_once_its_type_appears(stack, world):
    stack.scoutros.time = FastTime(factor=100.0)
    ros = stack.scoutros.ScoutROS("scout_api")
    ros.init()
    assert not world.subscribed(CAMERA)       # type unknown at first
    world.camera_appears()
    assert wait_for(lambda: world.subscribed(CAMERA), timeout=2.0)
    world.publish_frame(JPEG)
    assert ros.get_latest_frame() == JPEG


@pytest.mark.parametrize("shape", ["bytes", "list", "base64"])
def test_frame_payload_as_bytes_list_or_base64_text(client, world, shape):
    world.camera_appears()
    client.bridge.ros._subscribe_camera()
    with client.websocket_connect("/link") as ws:
        world.publish_frame(JPEG, shape=shape)
        for _ in range(50):
            msg = ws.receive()
            if msg.get("bytes"):
                data = msg["bytes"]
                break
        else:
            pytest.fail("no frame on the socket")
    (ts,) = struct.unpack(">d", data[:8])
    assert data[8:] == JPEG
    assert abs(ts - time.time()) < 5


def test_battery_range_and_zero_quaternion_rules(ros, world):
    world.publish_battery([0, 76])
    s = ros.get_sensors()
    assert s["battery"]["charging"] is True and s["battery"]["percentage"] == 76
    world.publish_battery([2, 100])
    b = sensors_from_raw(ros.get_sensors())
    assert b.full is True and b.charging is False and b.battery_pct == 100

    for reading, expect in ((float("inf"), None), (float("nan"), None), (0.4234, 0.423)):
        world.publish_tof(reading)
        assert ros.get_sensors()["tof_range_m"] == expect
        assert sensors_from_raw(ros.get_sensors()).range_m == expect

    world.odom_initialised = False
    world.publish_odom()
    assert sensors_from_raw(ros.get_sensors()).odom_ok is False
    world.odom_initialised = True
    world.yaw = math.radians(30)
    world.publish_odom()
    s = sensors_from_raw(ros.get_sensors())
    assert s.odom_ok is True and s.heading_deg == pytest.approx(30, abs=0.5)


# ── Moving: the hold ─────────────────────────────────────────────────────────────────────

def test_hold_republishes_at_about_30hz_then_exactly_one_zero_then_silence(bridge, world):
    time.sleep(0.1)                           # the one zero for a new connection has gone out
    t0 = time.monotonic()
    assert bridge.hold(0.0, 0.2, 0.0, 0.3) == (True, "")
    time.sleep(0.45)
    pubs = world.cmd_vel_publishes(t0)
    held = nonzero(pubs)
    assert 7 <= len(held) <= 12               # 1 at once + ~9 re-publishes in 0.3 s at 30 Hz
    assert all(p.y == 0.2 for p in held)
    assert len(pubs) - len(held) == 1 and pubs[-1].zero
    n = len(world.cmd_vel_publishes())
    time.sleep(0.15)
    assert len(world.cmd_vel_publishes()) == n  # silence while idle


def test_a_new_connection_gets_exactly_one_zero_then_an_idle_bridge_is_silent(bridge, world):
    """If an earlier bridge died mid-command the robot may still be rolling on it: the first
    thing a bridge says to the wheels is one zero. After that, nothing while idle."""
    time.sleep(0.15)
    pubs = world.cmd_vel_publishes()
    assert len(pubs) == 1 and pubs[0].zero
    time.sleep(0.15)
    assert len(world.cmd_vel_publishes()) == 1


def test_the_wheels_reconnecting_gets_one_zero_again(bridge, world):
    time.sleep(0.1)
    world.cmd = (0.0, 0.25, 0.0)              # still rolling on a dead bridge's last command
    bridge._wheels_linked = False             # as after the motor node re-subscribes
    time.sleep(0.1)
    pubs = world.cmd_vel_publishes()
    assert len(pubs) == 2 and pubs[-1].zero and world.cmd == (0.0, 0.0, 0.0)


def test_hold_expiry_sends_exactly_one_zero(stack, ros, world):
    clock = FakeClock()
    b = stack.bridge.Bridge(ros, clock=clock)
    b.hold(0.1, 0.0, 0.0, 0.4)
    for _ in range(12):                       # ticks at 0.035 .. 0.42 s
        clock.advance(0.035)
        b.tick()
    for _ in range(30):                       # and a second of nothing
        clock.advance(0.035)
        b.tick()
    pubs = world.cmd_vel_publishes()
    zeros = [p for p in pubs if p.zero]
    assert len(zeros) == 1 and pubs[-1].zero
    assert len(nonzero(pubs)) == 12           # the first publish + the 11 ticks inside 0.4 s


def test_hold_is_capped_at_one_second(stack, ros, world, client):
    clock = FakeClock()
    b = stack.bridge.Bridge(ros, clock=clock)
    b.hold(0.0, 0.2, 0.0, 5.0)
    assert b._expires - clock() == pytest.approx(1.0)
    clock.advance(1.01)
    assert not b.holding
    # And over the socket.
    with client.websocket_connect("/link") as ws:
        ws.send_text(json.dumps({"t": "move", "x": 0, "y": 0.2, "rotate": 0, "hold_ms": 9000}))
        assert wait_for(lambda: client.bridge.holding)
        expires = client.bridge._expires - time.monotonic()
        assert 0.8 < expires <= 1.0
        ws.send_text(json.dumps({"t": "stop"}))


def test_stop_cancels_the_hold_at_once(client, world):
    with client.websocket_connect("/link") as ws:
        ws.send_text(json.dumps({"t": "move", "x": 0, "y": 0.3, "rotate": 0, "hold_ms": 1000}))
        assert wait_for(lambda: client.bridge.holding)
        t_stop = time.monotonic()
        ws.send_text(json.dumps({"t": "stop"}))
        assert wait_for(lambda: any(p.zero for p in world.cmd_vel_publishes(t_stop)), timeout=0.2)
        time.sleep(0.1)
        assert nonzero(world.cmd_vel_publishes(t_stop)) == []
    # The HTTP stop does the same.
    client.post("/robot/move", json={"x": 0, "y": 0.3, "rotate": 0, "duration_ms": 1000})
    t_stop = time.monotonic()
    assert client.post("/robot/stop").json() == {"ok": True}
    time.sleep(0.1)
    after = world.cmd_vel_publishes(t_stop)
    assert nonzero(after) == [] and len(after) == 1


def test_nan_and_over_limit_commands_are_rejected(client, world):
    # The first bridge tick publishes the required reconnect stop.
    assert wait_for(lambda: bool(world.cmd_vel_publishes()))
    initial = world.cmd_vel_publishes()
    assert len(initial) == 1 and initial[0].zero
    for body in ('{"x": NaN, "y": 0, "rotate": 0}', '{"x": 0, "y": Infinity, "rotate": 0}',
                 '{"x": 1.6, "y": 0, "rotate": 0}', '{"x": 0, "y": -1.51, "rotate": 0}',
                 '{"x": 0, "y": 0, "rotate": 12.5}', '{"x": 0, "y": 0.1, "rotate": 0, "duration_ms": NaN}'):
        r = client.post("/robot/move", content=body, headers={"content-type": "application/json"})
        assert r.status_code == 403, body
    for path, body in (("/move/distance", '{"x_dist": NaN, "y_dist": 0}'),
                       ("/move/action", '{"x_speed": 0, "y_speed": 2.0}'),
                       ("/move/turn", '{"angle_rad": NaN}'),
                       ("/move/turn", '{"angle_rad": 7.0}')):
        r = client.post(path, content=body, headers={"content-type": "application/json"})
        assert r.status_code == 403, (path, body)
    with client.websocket_connect("/link") as ws:
        ws.send_text('{"t": "move", "x": NaN, "y": 0, "rotate": 0}')
        ws.send_text(json.dumps({"t": "move", "x": 0, "y": 0, "rotate": 13}))
        errors = []
        for _ in range(200):
            m = ws.receive()
            if m.get("text") and json.loads(m["text"])["t"] == "error":
                errors.append(json.loads(m["text"])["why"])
                if len(errors) == 2:
                    break
        assert errors == ["not_finite", "magnitude_exceeded"]
    assert world.cmd_vel_publishes() == initial
    assert world.calls == []


def test_link_loss_cancels_the_hold(client, world):
    with client.websocket_connect("/link") as ws:
        ws.send_text(json.dumps({"t": "move", "x": 0, "y": 0.3, "rotate": 0, "hold_ms": 1000}))
        assert wait_for(lambda: client.bridge.holding)
    t_gone = time.monotonic()
    assert wait_for(lambda: not client.bridge.holding, timeout=0.3)
    time.sleep(0.1)
    after = world.cmd_vel_publishes(t_gone)
    assert nonzero(after) == []
    assert len([p for p in after if p.zero]) == 1


def test_is_connected_is_not_called_per_command(client, world):
    before = len(world.topic_queries)
    with client.websocket_connect("/link") as ws:
        for _ in range(30):
            ws.send_text(json.dumps({"t": "move", "x": 0, "y": 0.1, "rotate": 0}))
    for _ in range(10):
        assert client.post("/robot/move", json={"x": 0, "y": 0.1, "rotate": 0}).status_code == 200
    client.post("/robot/stop")
    asked_by = world.topic_queries[before:]
    # Only scoutros's own watchdog (_resub) and the bridge's may ask the master.
    assert all("_resub" in name or "watchdog" in name for name in asked_by), asked_by
    assert len(asked_by) <= 2


# ── Moving: the precise turn ─────────────────────────────────────────────────────────────

def test_turn_firmware_ok_reports_firmware(bridge, world):
    out = bridge.turn(math.radians(90))
    assert out["ok"] is True and out["mode"] == "firmware" and out["achieved_deg"] == 90.0
    (call,) = world.calls_to("algo_roll")
    assert call["angle"] == pytest.approx(math.radians(90))
    assert call["rotatedSpeed"] == 1.0 and call["error"] == 0.05
    assert call["timeout"] == max(10, int(math.radians(90) / 0.5 + 5))
    assert world.pose()["heading_deg"] == pytest.approx(90)
    assert world.cmd_vel_publishes() == []     # no twist when the firmware did it

    world.calls.clear()
    bridge.turn(math.radians(-45), roll_sign=-1)
    assert world.calls_to("algo_roll")[0]["angle"] == pytest.approx(math.radians(45))


def test_turn_firmware_fails_gyro_fallback_reaches_95_percent_and_stops(bridge, world):
    world.roll_ret = -1                        # "consistently returns ret:-1 on this hardware"
    world.odom_initialised = False             # all-zero quaternion: VIO must not be used
    world.publish_imu(0.0)
    world.publish_odom()
    out = bridge.turn(math.radians(30))
    assert out["mode"] == "imu" and out["ok"] is True
    assert out["firmware"]["ok"] is False
    assert 0.95 * 30 <= out["achieved_deg"] <= 36
    pubs = world.cmd_vel_publishes()
    assert pubs[-1].zero and len([p for p in pubs if p.zero]) == 1
    assert all(p.rotate == pytest.approx(1.5) for p in nonzero(pubs))   # positive = left
    assert world.pose()["heading_deg"] > 0.95 * 30
    time.sleep(0.1)
    assert len(world.cmd_vel_publishes()) == len(pubs)                   # and stays stopped


def test_turn_uses_vio_only_with_a_valid_quaternion(bridge, world):
    world.roll_ret = -1
    world.odom_initialised = True
    world.publish_odom()
    out = bridge.turn(math.radians(-30), twist_sign=1)
    assert out["mode"] == "vio" and out["ok"] is True
    assert out["achieved_deg"] <= -0.95 * 30
    assert all(p.rotate == pytest.approx(-1.5) for p in nonzero(world.cmd_vel_publishes()))
    assert world.pose()["heading_deg"] < -0.95 * 30


def test_turn_twist_sign_flips_the_fallback_direction(bridge, world):
    world.roll_ret = -1
    world.turn_left_sign = -1.0                # a robot where positive angular.z turns right
    world.publish_imu(0.0)
    out = bridge.turn(math.radians(20), twist_sign=-1)
    assert out["mode"] == "imu" and out["ok"]
    assert all(p.rotate == pytest.approx(-1.5) for p in nonzero(world.cmd_vel_publishes()))
    assert world.pose()["heading_deg"] > 0.95 * 20                     # still ended up left


def test_turn_without_gyro_or_odometry_is_timed(bridge, world):
    world.roll_ret = -1
    world.auto_sensors = False
    out = bridge.turn(math.radians(15))
    assert out["mode"] == "timed" and out["ok"] is True and out["achieved_deg"] == 15.0
    assert world.cmd_vel_publishes()[-1].zero


def test_stop_ends_a_running_gyro_turn(bridge, world):
    world.roll_ret = -1
    world.publish_imu(0.0)
    result = {}
    t = threading.Thread(target=lambda: result.update(bridge.turn(math.radians(170))))
    t.start()
    assert wait_for(lambda: bridge.holding)
    time.sleep(0.1)
    bridge.cancel()
    t.join(timeout=1.0)
    assert not t.is_alive()
    assert result["ok"] is False and result["error"] == "cancelled"
    assert len([p for p in world.cmd_vel_publishes() if p.zero]) == 1


# ── Halt, precise moves and patrol ───────────────────────────────────────────────────────

def test_halt_cancels_the_hold_and_sends_the_zero_action(client, world):
    client.post("/robot/move", json={"x": 0, "y": 0.3, "rotate": 0, "duration_ms": 1000})
    out = client.post("/halt").json()
    assert out["ok"] and out["stopped"] and out["action"]["ok"]
    assert not client.bridge.holding
    assert world.calls_to("algo_action") == [{"xSpeed": 0.0, "ySpeed": 0.0, "rotatedSpeed": 0.0,
                                              "time": 200}]


def test_precise_moves_pass_through_in_raw_units(client, world):
    r = client.post("/move/distance", json={"x_dist": 0.0, "y_dist": 0.3, "speed": -0.25})
    assert r.status_code == 200 and r.json()["ok"]
    assert world.calls_to("algo_move") == [{"xDistance": 0.0, "yDistance": 0.3, "speed": 0.25}]
    assert world.pose()["x"] == pytest.approx(0.3)          # forward, heading 0
    r = client.post("/move/action", json={"rotated_speed": 0.5, "duration_ms": 1500})
    assert r.status_code == 200
    assert world.calls_to("algo_action")[-1]["time"] == 1500  # milliseconds, as callers passed
    world.move_ret = -1
    assert client.post("/move/distance", json={"y_dist": 0.3}).status_code == 503


def test_patrol_routes_go_to_the_nav_services(client, world):
    assert client.get("/nav/paths").json() == {"paths": ["Hallway loop"],
                                               "created": ["2026-11-20 21:04:00"]}
    assert client.post("/nav/patrol/start", json={"name": "Hallway loop"}).json()["ok"]
    assert world.calls_to("nav_patrol")[-1] == {"isFromOutStart": 1, "name": "Hallway loop"}
    assert client.get("/nav/status").json() == {"status": 1}
    assert client.post("/nav/patrol/start", json={"name": "Nowhere"}).status_code == 503
    assert client.post("/nav/patrol/stop").json() == {"ok": True}
    assert client.post("/nav/cancel").json() == {"ok": True}
    assert client.post("/nav/path/save", json={"name": "Kitchen"}).json() == {"ok": True}
    assert "Kitchen" in client.get("/nav/paths").json()["paths"]
    world.master_up = False
    assert client.get("/nav/paths").json()["paths"] == []
    assert client.post("/nav/cancel").status_code == 503


def test_sensors_message_carries_raw_sensors_and_link_state(client, world):
    world.publish_tof(0.5)
    with client.websocket_connect("/link") as ws:
        for _ in range(50):
            m = ws.receive()
            if m.get("text"):
                msg = json.loads(m["text"])
                break
    assert msg["t"] == "sensors" and msg["sensors"]["tof_range_m"] == 0.5
    assert msg["ros_connected"] is True and msg["cmd_vel_subscribers"] == 1
    assert "frame_age" in msg
    assert CMD_VEL == client.get("/status").json()["cmd_topic"]

"""The simulated Scout: motion, walls, senses, battery, link, routes, camera, ground truth."""

from __future__ import annotations

import io
import math
import time

import pytest
from PIL import Image

from src.contracts import Frame
from src.robot import sim as sim_mod
from src.robot.sim import SimRobot

from .conftest import FAST, wait_until


def approx(v, tol=0.01):
    return pytest.approx(v, abs=tol)


# ── Pose, odometry, signs ─────────────────────────────────────────────────────────────────

def test_starts_on_the_dock_with_odometry_at_zero(sim):
    s = sim.sensors()
    assert (s.x, s.y, s.heading_deg) == (0.0, 0.0, 0.0)
    assert s.odom_ok and s.charging and not s.full
    assert sim.dock_bearing() == (0.0, 0.0)
    assert sim.kind == "sim"


def test_precise_move_is_exact_and_forward_is_x(sim):
    r = sim.move_precise(1.0, 0.0)
    assert r["ok"] and r["done_m"] == 1.0
    s = sim.sensors()
    assert s.x == approx(1.0) and s.y == approx(0.0)


def test_right_is_negative_y_and_left_turn_is_positive(sim):
    assert sim.move_precise(0.5, 0.0)["ok"]
    assert sim.move_precise(0.0, 0.3)["ok"]          # slide to his right
    assert sim.sensors().y == approx(-0.3)
    r = sim.turn_precise(90)
    assert r["ok"] and r["achieved_deg"] == approx(90.0)
    assert sim.sensors().heading_deg == approx(90.0)
    x, y = sim.sensors().x, sim.sensors().y
    assert sim.move_precise(0.4, 0.0)["ok"]          # facing left now: forward is +y
    assert sim.sensors().x == approx(x) and sim.sensors().y == approx(y + 0.4)


def test_precise_move_takes_simulated_time_at_its_speed(sim):
    t0 = sim.world()["sim_time"]
    sim.move_precise(0.5, 0.0, speed=0.25)
    took = sim.world()["sim_time"] - t0
    # never faster than its speed; a little over because the clock runs on while we read it
    assert 2.0 - sim_mod.DT <= took < 2.6


def test_time_scale_does_not_change_the_physics():
    ends = []
    for scale in (50.0, 400.0):
        robot = SimRobot(camera="off", time_scale=scale)
        robot.start()
        try:
            robot.move_precise(0.7, 0.2, speed=0.4)
            robot.turn_precise(-30)
            robot.move_precise(5.0, 0.0)             # into the wall
            s = robot.sensors()
            ends.append((s.x, s.y, s.heading_deg))
        finally:
            robot.close()
    assert ends[0] == ends[1]


# ── Twist and the hold ────────────────────────────────────────────────────────────────────

def test_twist_stops_by_itself_when_its_hold_runs_out(sim):
    assert sim.twist(0.25, 0.0, 0.0, hold_s=0.4)
    time.sleep(1.0 / FAST * 3)                       # three simulated seconds
    assert sim.sensors().x == approx(0.1, 0.03)      # 0.25 m/s for 0.4 s
    assert sim.sensors().speed == 0.0


def test_turn_units_follow_the_constant(sim):
    assert sim_mod.TURN_UNIT_DEG_S == 20.0
    sim.twist(0.0, 0.0, 4.0, hold_s=1.0)             # cruise turn for one second
    assert wait_until(lambda: sim.sensors().yaw_rate == 0.0 and sim.sensors().heading_deg > 0)
    assert sim.sensors().heading_deg == pytest.approx(80.0, abs=2.0)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf, "fast", None])
def test_twist_refuses_non_finite_numbers(sim, bad):
    assert sim.twist(bad, 0.0, 0.0) is False
    assert sim.twist(0.1, 0.0, 0.0, hold_s=bad) is False


def test_twist_is_limited_by_the_body(sim):
    assert sim.twist(50.0, 0.0, 0.0, hold_s=0.5)
    assert wait_until(lambda: sim.sensors().x > 0 and sim.sensors().speed == 0.0)
    assert sim.sensors().x == approx(1.5 * 0.5, 0.04)   # 1.5 m/s at most, for the hold


def test_halt_ends_a_precise_move_at_once(sim):
    import threading

    out = {}
    t = threading.Thread(target=lambda: out.setdefault("r", sim.move_precise(2.0, 0.0)))
    t.start()
    assert wait_until(lambda: sim.sensors().x > 0.1)
    sim.halt()
    t.join(2.0)
    r = out["r"]
    assert not r["ok"] and r["reason"] == "halted" and 0.1 < r["done_m"] < 2.0


# ── Walls and the range sensor ────────────────────────────────────────────────────────────

def test_range_reads_the_wall_ahead_and_none_beyond_three_metres(sim):
    assert sim.sensors().range_m == approx(2.77)     # dock at y 0.15, wall at 3.0, radius 0.08
    sim.turn_precise(-90)                            # face along the study, 4 m to the right...
    sim.set_room("hallway")                          # facing the window, 2.4 m to the end wall
    assert sim.sensors().range_m == approx(2.32)
    sim.reset()
    sim.turn_precise(-90)
    sim.move_precise(-1.5, 0.0)                      # back to x 0.5, facing +x: doorway ahead
    sim.turn_precise(0)
    sim.reset()


def test_range_is_none_when_nothing_is_within_three_metres(sim):
    sim.set_room("hallway")
    sim.move_precise(-0.3, 0.0)                      # x 4.3, facing the end wall 2.62 m away
    assert sim.sensors().range_m is not None
    sim.turn_precise(180)                            # through the doorway, study wall 4.3 m away
    assert sim.sensors().range_m is None


def test_wall_ends_a_precise_move_early(sim):
    r = sim.move_precise(5.0, 0.0)
    assert not r["ok"] and r["reason"] == "blocked"
    assert r["done_m"] == pytest.approx(2.77, abs=0.03)
    w = sim.world()["pose"]
    assert 3.0 - w["y"] >= sim_mod.RADIUS              # stayed out of the wall


def test_wall_stops_a_twist_and_he_stays_out(sim):
    for _ in range(80):
        sim.twist(1.4, 0.0, 0.0, hold_s=0.4)
        time.sleep(0.4 / FAST)
    wait_until(lambda: sim.sensors().speed == 0.0)
    y = sim.world()["pose"]["y"]
    assert 3.0 - y >= sim_mod.RADIUS and 3.0 - y < sim_mod.RADIUS + 0.05


def test_placed_obstacle_shows_on_the_range_sensor_and_blocks(sim):
    sim.place_obstacle(0.5)
    assert sim.sensors().range_m == approx(0.5)
    r = sim.move_precise(1.0, 0.0)
    assert not r["ok"] and r["done_m"] == pytest.approx(0.5, abs=0.03)
    sim.clear_obstacles()
    assert sim.sensors().range_m > 2.0


def test_people_are_in_the_way(sim):
    sim.add_person("Alice", 2.0, 1.5)
    assert sim.sensors().range_m == approx(1.35 - 0.2 - 0.08)   # centre to centre, less both radii
    r = sim.move_precise(3.0, 0.0)
    assert not r["ok"] and r["reason"] == "blocked"
    assert r["done_m"] == pytest.approx(1.07, abs=0.03)
    sim.remove_person("Alice")
    assert sim.sensors().range_m == approx(1.7)      # the wall again


# ── Battery ───────────────────────────────────────────────────────────────────────────────

def test_battery_charges_on_the_dock_and_is_full_at_100(sim):
    sim.drain(99.9)
    assert wait_until(lambda: sim.sensors().full)
    s = sim.sensors()
    assert s.battery_pct == 100.0 and not s.charging


def test_battery_drains_off_the_dock_faster_when_moving(sim):
    sim.move_precise(0.5, 0.0)
    a = sim.sensors().battery_pct
    time.sleep(10 / FAST)                            # ten idle seconds
    b = sim.sensors().battery_pct
    sim.move_precise(2.0, 0.0, speed=1.0)            # two moving seconds
    c = sim.sensors().battery_pct
    assert a > b > c
    assert (b - c) / 2 > (a - b) / 10
    assert not sim.sensors().charging


# ── Link ──────────────────────────────────────────────────────────────────────────────────

def test_drop_link_refuses_commands_then_comes_back(camera_sim):
    assert wait_until(lambda: camera_sim.frame() is not None)
    camera_sim.drop_link(4.0)                        # 20 ms of real time at FAST
    link = camera_sim.link()
    assert not link.connected and link.detail
    assert camera_sim.twist(0.2, 0, 0) is False
    assert camera_sim.move_precise(0.2, 0)["ok"] is False
    assert wait_until(lambda: camera_sim.link().connected)
    assert camera_sim.twist(0.2, 0, 0) is True


def test_frames_stop_while_the_link_is_down(camera_sim):
    assert wait_until(lambda: camera_sim.frame() is not None)
    camera_sim.drop_link(40.0)                       # 0.2 s of real time
    first = camera_sim.frame().id
    time.sleep(0.12)
    assert camera_sim.frame().id <= first + 1        # at most one already on its way
    assert wait_until(lambda: camera_sim.frame().id > first + 1, timeout=3.0)


# ── Rooms, reset, the map ─────────────────────────────────────────────────────────────────

def test_set_room_moves_him_and_reset_puts_him_back(sim):
    assert sim.set_room("The hallway")["ok"]
    assert sim.world()["room"] == "The hallway"
    assert sim.set_room("study")["room"] == "The study"
    assert not sim.set_room("kitchen")["ok"]
    sim.place_obstacle(0.4)
    sim.add_person("Bob", 1.0, 1.0)
    sim.drain(10)
    sim.reset()
    w = sim.world()
    assert w["room"] == "The study" and w["people"] == [] and len(w["obstacles"]) == 2
    assert sim.sensors().battery_pct == sim_mod.BATTERY_START
    assert sim.sensors().x == 0.0


def test_world_has_what_the_map_draws(sim):
    sim.move_precise(0.6, 0.0)
    w = sim.world()
    for key in ("rooms", "walls", "obstacles", "dock", "things", "people", "pose", "trail"):
        assert key in w
    assert {t["label"] for t in w["things"]} >= {"mug", "plant", "shoes", "window", "blinds"}
    assert {o["label"] for o in w["obstacles"]} == {"desk", "desk chair"}
    assert len(w["trail"]) >= 10


def test_dock_bearing_points_home(sim):
    sim.move_precise(1.0, 0.0)
    dist, left = sim.dock_bearing()
    assert dist == approx(1.0) and abs(left) == approx(180.0, 0.5)
    sim.turn_precise(left)
    sim.move_precise(dist, 0.0)
    assert sim.sensors().charging


# ── Routes and patrol ─────────────────────────────────────────────────────────────────────

def test_evening_round_is_saved_and_about_fourteen_metres(sim):
    names = [r.name for r in sim.routes()]
    assert "Evening round" in names and all(r.saved for r in sim.routes())
    pts = sim.route_points("Evening round")
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    assert 13.0 <= length <= 15.0


def test_patrol_drives_the_round_and_comes_home(sim):
    assert sim.patrol_start("Evening round")["ok"]
    assert sim.patrol_status()["running"]
    assert wait_until(lambda: not sim.patrol_status()["running"], timeout=5.0)
    status = sim.patrol_status()
    assert status["why"] == "finished"
    assert sim.dock_bearing()[0] < 0.02
    trail = sim.world()["trail"]
    rooms_seen = {name for name, (x1, y1, x2, y2) in sim_mod.ROOMS.items()
                  if any(x1 < x < x2 and y1 < y < y2 for x, y in trail)}
    assert rooms_seen == {"The study", "The hallway"}


def test_patrol_stop_and_halt_end_it(sim):
    sim.patrol_start("Evening round")
    assert wait_until(lambda: sim.patrol_status().get("leg", 0) >= 2)
    sim.patrol_stop()
    assert not sim.patrol_status()["running"]
    sim.patrol_start("Evening round")
    assert wait_until(lambda: sim.patrol_status().get("leg", 0) >= 2)
    sim.halt()
    assert wait_until(lambda: not sim.patrol_status()["running"])
    assert sim.patrol_status()["why"] == "stopped"


def test_unknown_route_is_refused(sim):
    r = sim.patrol_start("Morning round")
    assert not r["ok"] and r["why"]


def test_route_save_records_the_path_since_the_last_save(sim):
    assert not sim.route_save("Nothing")["ok"]
    sim.move_precise(1.0, 0.0)
    sim.turn_precise(-90)
    sim.move_precise(0.8, 0.0)
    r = sim.route_save("Desk loop")
    assert r["ok"] and r["waypoints"] == 3 and r["length_m"] == pytest.approx(1.8, abs=0.06)
    assert "Desk loop" in [x.name for x in sim.routes()]
    assert not sim.route_save("Again")["ok"]          # nothing driven since
    sim.reset()
    assert sim.patrol_start("Desk loop")["ok"]
    assert wait_until(lambda: not sim.patrol_status()["running"], timeout=5.0)
    assert sim.patrol_status()["why"] == "finished"


# ── Camera ────────────────────────────────────────────────────────────────────────────────

def test_render_is_a_small_jpeg_with_increasing_ids(camera_sim):
    seen: list[Frame] = []
    camera_sim.on_frame(seen.append)
    assert wait_until(lambda: len(seen) >= 3)
    img = Image.open(io.BytesIO(seen[-1].jpeg))
    assert img.format == "JPEG" and img.size == (sim_mod.CAM_W, sim_mod.CAM_H)
    ids = [f.id for f in seen]
    assert ids == sorted(ids) and len(set(ids)) == len(ids)
    assert camera_sim.link().camera and camera_sim.link().detail == ""


def test_render_does_not_hold_up_the_physics(camera_sim):
    t = time.monotonic()
    assert camera_sim.move_precise(1.0, 0.0)["ok"]   # 4 simulated seconds
    assert time.monotonic() - t < 0.5


def test_push_frame_overrides_the_camera_until_cleared(camera_sim):
    buf = io.BytesIO()
    Image.new("RGB", (64, 48), (255, 0, 0)).save(buf, "JPEG")
    picture = buf.getvalue()
    camera_sim.push_frame(picture)
    assert camera_sim.frame().jpeg == picture
    time.sleep(0.15)
    assert camera_sim.frame().jpeg == picture
    camera_sim.push_frame(None)
    assert wait_until(lambda: camera_sim.frame().jpeg != picture)


def test_still_picture_source(tmp_path):
    path = tmp_path / "room.png"
    Image.new("RGB", (320, 200), (10, 120, 200)).save(path)
    robot = SimRobot(camera=f"still:{path}", time_scale=FAST)
    robot.start()
    try:
        assert wait_until(lambda: robot.frame() is not None)
        assert Image.open(io.BytesIO(robot.frame().jpeg)).size == (320, 200)
        assert robot.link().detail == ""
    finally:
        robot.close()


def test_recorded_video_loops(tmp_path):
    import cv2
    import numpy as np

    path = tmp_path / "clip.avi"
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10, (160, 120))
    for i in range(3):
        writer.write(np.full((120, 160, 3), 60 * i, dtype=np.uint8))
    writer.release()
    robot = SimRobot(camera=f"video:{path}", time_scale=FAST)
    robot.start()
    try:
        assert robot.link().detail == ""
        assert wait_until(lambda: robot.frame() is not None and robot.frame().id > 4, timeout=3.0)
        assert Image.open(io.BytesIO(robot.frame().jpeg)).size == (160, 120)
    finally:
        robot.close()


def test_a_missing_source_falls_back_to_the_render_and_says_so(tmp_path):
    robot = SimRobot(camera=f"video:{tmp_path / 'nope.mp4'}", time_scale=FAST)
    robot.start()
    try:
        assert "simulated view" in robot.link().detail
        assert wait_until(lambda: robot.frame() is not None)
        assert Image.open(io.BytesIO(robot.frame().jpeg)).size == (sim_mod.CAM_W, sim_mod.CAM_H)
    finally:
        robot.close()


# ── Ground truth ──────────────────────────────────────────────────────────────────────────

def test_visible_things_from_the_middle_of_the_study(sim):
    sim.set_room("study")                            # facing the chair and the mug
    seen = dict(sim.visible_things())
    assert {"mug", "desk chair"} <= set(seen)
    assert "window" not in seen and "shoes" not in seen
    mug = seen["mug"]
    assert 0 <= mug.x1 < mug.x2 <= 1 and 0 <= mug.y1 < mug.y2 <= 1


def test_walls_hide_things_in_the_other_room(sim):
    sim.set_room("hallway")                          # facing the window
    assert "window" in dict(sim.visible_things())
    assert "blinds" not in dict(sim.visible_things())  # behind him, in the study
    sim.turn_precise(180)                            # back towards the study, through the door
    assert "window" not in dict(sim.visible_things())
    assert "plant" not in dict(sim.visible_things())   # in the study's corner, behind the wall


def test_visible_people_are_who_is_in_view(sim):
    sim.set_room("hallway")
    sim.add_person("Alice", 6.0, 1.5)
    sim.add_person("Bob", 3.5, 2.7)                  # in the study, beside the doorway
    people = dict(sim.visible_people())
    assert set(people) == {"Alice"} and people["Alice"].kind == "person"
    a = people["Alice"]
    assert a.x1 < 0.5 < a.x2
    sim.turn_precise(180)
    assert dict(sim.visible_people()) == {}


def test_only_a_face_big_enough_to_recognise_counts(sim):
    """From the dock: someone two metres away is recognised; someone across the room is in
    the picture but too small to name, and someone right behind the desk chair is hidden."""
    sim.add_person("Alice", 2.0, 1.9)                # straight ahead, 1.75 m
    sim.add_person("Bob", 2.2, 2.9)                  # the far wall, 2.75 m
    sim.add_person("Carol", 0.86, 2.2)               # directly behind the desk chair
    assert set(dict(sim.visible_people())) == {"Alice"}
    sim.add_person("Bob", 2.4, 1.6)                  # walks up
    assert set(dict(sim.visible_people())) == {"Alice", "Bob"}


def test_a_drawn_frame_remembers_who_was_in_it(camera_sim):
    """Faces are read from the frame, not from "now": by the time a frame is looked at he may
    have turned away, and the People screen showed pictures with nobody in them."""
    sim = camera_sim
    sim.add_person("Alice", 2.0, 1.9)
    jpeg = sim._next_jpeg()
    assert [n for n, _ in sim.people_in(jpeg)] == ["Alice"]
    sim.turn_precise(180)                            # he turns his back on her
    assert sim.visible_people() == []
    assert [n for n, _ in sim.people_in(jpeg)] == ["Alice"]     # the old frame still has her
    assert sim.people_in(sim._next_jpeg()) == []                 # the new one does not
    assert sim.people_in(b"a frame from somewhere else") is None

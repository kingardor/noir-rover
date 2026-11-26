"""The assembled app: it starts at once with Ollama stopped, drives the simulator, closes with
the wheels first, greets people who come back, and wires the small things nobody else owns."""

from __future__ import annotations

import threading
import time

from src.app import GREET_AGAIN_S, sim_places
from src.contracts import Sensors
from tests.server.conftest import jpeg, wait_for


def test_starts_at_once_with_the_model_unreachable(make_noir):
    noir = make_noir()
    seen = []
    noir.bus.subscribe(seen.append)
    t0 = time.monotonic()
    noir.start()
    assert time.monotonic() - t0 < 1.0, "start must not wait on Ollama"
    assert noir.state()["model"]["ready"] is False
    # He still drives the simulator.
    x0 = noir.robot.sensors().x
    for _ in range(5):
        assert noir.motion.drive("you", 1.0, 0.0, 0.0)
        time.sleep(0.02)
    assert wait_for(lambda: noir.robot.sensors().x > x0 + 0.05)
    # And says plainly what is missing, on Setup and as a notice.
    assert wait_for(lambda: not noir.warming)
    model = noir.setup()["computer"][0]
    assert model["state"] == "attention" and "Ollama" in model["detail"]
    assert wait_for(lambda: any(e["type"] == "notice" and "Ollama" in e.get("text", "") for e in seen))
    assert wait_for(lambda: any(e["type"] == "telemetry" for e in seen))


def test_telemetry_carries_sensors_and_link(noir):
    seen = []
    noir.bus.subscribe(seen.append)
    noir.start()
    assert wait_for(lambda: sum(e["type"] == "telemetry" for e in seen) >= 3, timeout=2.0)
    ev = next(e for e in seen if e["type"] == "telemetry")
    assert {"range_m", "battery_pct", "x", "y"} <= set(ev["sensors"]) and ev["link"]["kind"] == "sim"


def test_close_halts_the_wheels_first(noir):
    noir.start()
    order = []
    halt, core_close, robot_close = noir.robot.halt, noir.core.close, noir.robot.close
    noir.robot.halt = lambda: (order.append("halt"), halt())[1]
    noir.core.close = lambda: (order.append("core"), core_close())[1]
    stopped = []

    def close_robot():
        order.append("robot")
        # The physics still runs here: the wheels were stopped before the body was closed.
        stopped.append(wait_for(lambda: noir.robot.sensors().speed == 0.0, timeout=1.0))
        robot_close()

    noir.robot.close = close_robot
    # Someone is still holding the stick while the app closes.
    holding = threading.Event()
    holding.set()

    def hold_stick():
        while holding.is_set():
            noir.motion.drive_raw("you", forward_mps=0.25, right_mps=0.0, turn_units=0.0, hold_s=1.0)
            time.sleep(0.005)

    threading.Thread(target=hold_stick, daemon=True).start()
    assert wait_for(lambda: noir.robot.sensors().speed > 0)
    noir.close()
    holding.clear()
    assert order[0] == "halt" and order.index("halt") < order.index("core") < order.index("robot")
    assert stopped == [True]
    noir.close()                                          # twice is harmless


def test_a_known_person_coming_back_is_greeted_once(noir, monkeypatch):
    said = []
    monkeypatch.setattr(noir.core, "say", lambda text, wait=True: said.append(text))
    clock = {"now": 1_800_000_000.0}
    noir.clock = lambda: clock["now"]
    arrival = dict(level="info", text="Alice is here.", kind="arrival", name="Alice", person_id=3)
    noir.bus.publish("notice", **arrival)
    assert noir.greet_tick() == "Alice" and said == ["Welcome back, Alice."]
    clock["now"] += 60
    noir.bus.publish("notice", **arrival)
    assert noir.greet_tick() is None                         # not twice in ten minutes
    clock["now"] += GREET_AGAIN_S
    noir.bus.publish("notice", **arrival)
    assert noir.greet_tick() == "Alice"
    assert len(said) == 2


def test_no_greeting_mid_turn_or_when_turned_off(noir, monkeypatch):
    said = []
    monkeypatch.setattr(noir.core, "say", lambda text, wait=True: said.append(text))
    noir.brain.turn_started()                                # he is answering someone
    noir.bus.publish("notice", level="info", text="Bob is here.", kind="arrival", name="Bob", person_id=4)
    assert noir.greet_tick() is None and said == []
    noir.brain.turn_done()
    assert noir.greet_tick() == "Bob"                        # it waited for a quiet moment

    noir.settings.greet = False
    noir.bus.publish("notice", level="info", text="Eve is here.", kind="arrival", name="Eve", person_id=5)
    assert noir.greet_tick() is None and said == ["Welcome back, Bob."]
    noir.bus.publish("notice", level="info", text="Just a notice.")        # not an arrival
    noir.settings.greet = True
    assert noir.greet_tick() is None


def test_simulator_rooms_become_named_places(noir):
    places = {p["name"]: p for p in sim_places()}
    assert set(places) == {"study", "hallway"}
    # Docked he faces into the study: a metre ahead of the dock is in the study.
    assert noir.store.place_at(1.0, 0.0) == "study"
    # The hallway is through the doorway to his right (negative y) at the dock's height.
    assert noir.store.place_at(1.25, -3.5) == "hallway"


def test_settings_apply_live(noir):
    noir.apply_settings({"stop_distance": 0.5, "gear": "fine", "face_threshold": 0.5})
    st = noir.motion.state()
    assert st.gear == "fine" and noir.motion.limits.stop_distance == 0.5
    assert noir.faces.threshold == 0.5


def test_typed_turns_count_as_conversations(noir):
    noir.bus.publish("turn.start", id="1", text="hello", source="typed")
    noir.bus.publish("turn.start", id="2", text="", source="mission")           # his own line
    today = time.strftime("%Y-%m-%d")
    assert noir.store.day_stats(today)["conversations"] == 1


def test_battery_check_sends_him_home_when_low(noir, monkeypatch):
    started = []
    monkeypatch.setattr(noir.missions, "start", lambda name, **p: started.append(name) or {"ok": True})
    monkeypatch.setattr(noir.missions, "_say", lambda text, wait=True: None)
    monkeypatch.setattr(noir, "sensors", lambda: Sensors(battery_pct=10.0, odom_ok=True, ts=time.time()))
    noir.telemetry_tick(slow=True)
    assert started == ["go_home"]


def test_someone_just_introduced_is_not_welcomed_back(noir, monkeypatch):
    """An introduction is a first meeting: the arrival that follows it gets no greeting."""
    said = []
    monkeypatch.setattr(noir.core, "say", lambda text, wait=True: said.append(text))
    monkeypatch.setattr(noir.faces, "introduce", lambda name, jpeg: {
        "ok": True, "person": {"id": 7, "name": name}, "captured": 1, "wanted": 5, "why": ""})
    noir.robot.push_frame(jpeg())
    assert noir.introduce("Alice")["ok"]
    noir.bus.publish("notice", level="info", text="Alice is here.", kind="arrival", name="Alice", person_id=7)
    assert noir.greet_tick() is None and said == []

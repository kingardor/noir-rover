"""Settings: defaults, validation, saving, and a broken or odd file."""

from __future__ import annotations

import json

import pytest

from src.settings import Settings


def test_defaults():
    s = Settings()
    assert (s.wake_word, s.top_speed, s.stop_distance, s.agency, s.gear, s.greet, s.face_threshold) == \
        ("noir", 1.4, 0.30, "ask", "cruise", True, 0.36)
    assert (s.turn_sign, s.roll_sign, s.turn_checked, s.camera, s.robot) == (1, 1, False, "render", "sim")
    assert s.ros_master_uri == "http://10.42.0.1:11311" and s.ros_ip == "10.42.0.181"
    assert "Noir" in s.persona_text()


def test_update_validates_and_saves(tmp_path):
    s = Settings.load(tmp_path / "settings.json")
    changed = s.update({"volume": 3, "top_speed": 9, "agency": "always", "gear": "boost", "turn_sign": -1,
                        "voice": "pirate", "wake_word": "  Rover ", "greet": "yes", "nonsense": 1})
    assert set(changed) == {"volume", "top_speed", "gear", "turn_sign", "wake_word"}
    assert (s.volume, s.top_speed, s.agency, s.gear, s.turn_sign, s.wake_word, s.greet) == \
        (1.0, 1.5, "ask", "boost", -1, "rover", True)
    assert json.loads((tmp_path / "settings.json").read_text())["gear"] == "boost"
    assert Settings.load(tmp_path / "settings.json").gear == "boost"


@pytest.mark.parametrize("content", ["{not json", "[1, 2]", '"text"'])
def test_broken_file_falls_back_to_defaults(tmp_path, content):
    (tmp_path / "settings.json").write_text(content)
    assert Settings.load(tmp_path / "settings.json").to_dict() == Settings().to_dict()


def test_unknown_keys_and_bad_values_are_ignored(tmp_path):
    (tmp_path / "settings.json").write_text(json.dumps({"volume": 0.3, "colour": "red", "agency": "yes",
                                                        "stop_distance": "far"}))
    s = Settings.load(tmp_path / "settings.json")
    assert s.volume == 0.3 and s.agency == "ask" and s.stop_distance == 0.30


def test_missing_persona_file_falls_back(tmp_path):
    s = Settings(persona=str(tmp_path / "gone.txt"))
    assert "Noir" in s.persona_text()

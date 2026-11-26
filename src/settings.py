"""Everything the Lab and Setup can change, saved to `settings.json` (git-ignored) so it
survives restarts. Unknown keys in the file are ignored and a broken file falls back to the
defaults: a hand edit must never stop him from starting."""

from __future__ import annotations

import json
import logging
import math
from dataclasses import asdict, dataclass, fields
from pathlib import Path

from src.contracts import GEARS, MAX_LINEAR

log = logging.getLogger("settings")

ROOT = Path(__file__).resolve().parents[1]
PATH = ROOT / "settings.json"
DEFAULT_PERSONA = "prompts/persona.txt"

#: lfm3-omni's English voices, for the picker.
VOICES = ("male-american-english", "male-british-english", "female-american-english", "female-british-english")
AGENCY = ("never", "ask", "limits")
ROBOTS = ("sim", "scout")


@dataclass
class Settings:
    voice: str = "male-american-english"
    volume: float = 0.75                  # 0..1
    wake_word: str = "noir"
    persona: str = DEFAULT_PERSONA        # a path, relative to the repo or absolute
    top_speed: float = 1.4                # m/s, never above contracts.MAX_LINEAR
    stop_distance: float = 0.30           # m
    agency: str = "ask"                   # never | ask | limits
    gear: str = "cruise"
    greet: bool = True
    face_threshold: float = 0.36
    turn_sign: int = 1
    roll_sign: int = 1
    turn_checked: bool = False
    camera: str = "render"
    robot: str = "sim"
    ros_master_uri: str = "http://10.42.0.1:11311"
    ros_ip: str = "10.42.0.181"
    # Hearing
    vad_threshold: float = 0.5            # Silero speech probability
    end_pause_s: float = 0.6              # silence that ends an utterance
    follow_up_s: float = 8.0              # after he speaks, answer without the wake word

    # ── Persona ─────────────────────────────────────────────────────────────

    def persona_path(self) -> Path:
        p = Path(self.persona)
        return p if p.is_absolute() else ROOT / p

    def persona_text(self) -> str:
        """The persona file; the default one if the chosen file is missing."""
        for p in (self.persona_path(), ROOT / DEFAULT_PERSONA):
            try:
                return p.read_text()
            except OSError:
                continue
        return "You are Noir, a small rover. Speak in the first person, briefly and plainly."

    # ── Changes ─────────────────────────────────────────────────────────────

    def to_dict(self) -> dict:
        return asdict(self)

    def update(self, patch: dict) -> list[str]:
        """Apply a validated patch; returns the names that changed. Bad values are skipped."""
        changed = []
        for f in fields(self):
            if f.name not in patch:
                continue
            try:
                value = _valid(f.name, patch[f.name], getattr(self, f.name))
            except (TypeError, ValueError):
                continue
            if value is not _SKIP and getattr(self, f.name) != value:
                setattr(self, f.name, value)
                changed.append(f.name)
        if changed:
            self.save()
        return changed

    def save(self) -> None:
        path = getattr(self, "path", PATH)
        try:
            path.write_text(json.dumps(asdict(self), indent=2))
        except OSError as e:
            log.warning("could not save settings: %s", e)

    @classmethod
    def load(cls, path: Path | None = None) -> "Settings":
        path = path or PATH
        settings = cls()
        try:
            data = json.loads(path.read_text())
            if not isinstance(data, dict):
                raise TypeError("not an object")
            for f in fields(cls):
                if f.name not in data:
                    continue
                try:
                    value = _valid(f.name, data[f.name], getattr(settings, f.name))
                except (TypeError, ValueError):
                    continue                      # one bad value keeps its default, not the whole file
                if value is not _SKIP:
                    setattr(settings, f.name, value)
        except FileNotFoundError:
            pass
        except (OSError, json.JSONDecodeError, TypeError) as e:
            log.warning("settings.json unreadable, using defaults: %s", e)
            settings = cls()
        settings.path = path
        return settings


_SKIP = object()


def _num(value, lo: float, hi: float) -> float:
    v = float(value)
    if not math.isfinite(v):
        raise ValueError("not a number")
    return min(hi, max(lo, v))


def _valid(name: str, value, current):
    """The cleaned value, or _SKIP when it can't be used."""
    if isinstance(value, bool) and name not in ("greet", "turn_checked"):
        return _SKIP
    if name == "voice":
        return value if value in VOICES else _SKIP
    if name == "volume":
        return round(_num(value, 0.0, 1.0), 2)
    if name == "wake_word":
        word = " ".join(str(value).split()).lower()
        return word[:24] if word else _SKIP
    if name == "persona":
        return str(value).strip() or DEFAULT_PERSONA
    if name == "top_speed":
        return round(_num(value, 0.05, MAX_LINEAR), 2)
    if name == "stop_distance":
        return round(_num(value, 0.1, 1.0), 2)
    if name == "agency":
        return value if value in AGENCY else _SKIP
    if name == "gear":
        return value if value in GEARS else _SKIP
    if name in ("greet", "turn_checked"):
        return value if isinstance(value, bool) else _SKIP
    if name == "face_threshold":
        return round(_num(value, 0.0, 1.0), 3)
    if name in ("turn_sign", "roll_sign"):
        return int(value) if value in (1, -1) else _SKIP
    if name == "robot":
        return value if value in ROBOTS else _SKIP
    if name in ("camera", "ros_master_uri", "ros_ip"):
        return str(value).strip()[:200] if isinstance(value, str) and value.strip() else _SKIP
    if name == "vad_threshold":
        return _num(value, 0.1, 0.9)
    if name == "end_pause_s":
        return _num(value, 0.2, 2.0)
    if name == "follow_up_s":
        return _num(value, 0.0, 30.0)
    return value if isinstance(value, type(current)) else _SKIP

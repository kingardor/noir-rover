"""The whole app around the simulator, for the server's tests: a fast simulator with no camera,
the real arbiter, memory in a temp folder, and the brain tests' scripted model in place of
Ollama. The brain's address points at a closed port, so nothing here can reach a real model.
"""

from __future__ import annotations

import io
import json
import time
import warnings

import ollama
import pytest
from PIL import Image

from src.app import build
from src.brain import Brain
from src.server import Access, create_app
from src.settings import Settings
from tests.brain.fakes import ScriptedChat

warnings.filterwarnings("ignore", message=".*httpx.*", category=DeprecationWarning)

DEAD = "http://127.0.0.1:9"       # nothing listens here: Ollama is "stopped"
SCALE = 50.0                      # simulated seconds per real second
LOCAL = "http://127.0.0.1:8012"
HERE = ("127.0.0.1", 50000)
LAN_HOST = "192.168.1.5"
PHONE = ("192.168.1.50", 50001)


def jpeg(color=(80, 80, 80), size=(64, 36)) -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", size, color).save(buf, "JPEG")
    return buf.getvalue()


def wait_for(cond, timeout=3.0) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def recv_until(ws, pred, limit=500) -> list[dict]:
    """Read events until one matches `pred`; returns everything read, the match last."""
    seen = []
    for _ in range(limit):
        ev = json.loads(ws.receive_text())
        seen.append(ev)
        if pred(ev):
            return seen
    raise AssertionError(f"no matching event in {limit}: {[e['type'] for e in seen][-20:]}")


def sync(ws, t="sync") -> None:
    """Ping and wait for the pong: everything sent before it has been handled."""
    ws.send_text(json.dumps({"type": "ping", "t": t}))
    recv_until(ws, lambda e: e["type"] == "pong" and e.get("t") == t)


@pytest.fixture
def scripted():
    return ScriptedChat()


@pytest.fixture
def make_noir(tmp_path, scripted):
    made = []

    def make(**overrides):
        s = Settings(**{"camera": "off", **overrides})
        s.path = tmp_path / "settings.json"
        brain = Brain(host=DEAD, client=ollama.Client(host=DEAD, timeout=1))
        brain.chat = scripted
        noir = build(s, "sim", brain=brain, data_dir=tmp_path, time_scale=SCALE)
        made.append(noir)
        return noir

    yield make
    for noir in made:
        noir.close()


@pytest.fixture
def noir(make_noir):
    return make_noir()


@pytest.fixture
def client(noir):
    """This computer, talking to the app bound to 127.0.0.1."""
    from fastapi.testclient import TestClient

    api = create_app(noir)
    with TestClient(api, base_url=LOCAL, client=HERE) as c:
        yield c


@pytest.fixture
def lan(noir, tmp_path):
    """The app started with --lan: (api, access, clock). Started and closed by the fixture, so
    several clients (this computer, a phone) can talk to it one after another."""
    clock = {"now": 1_800_000_000.0}
    access = Access(lan=True, path=tmp_path / "paired.json", port=8012, clock=lambda: clock["now"],
                    hosts={"localhost", "127.0.0.1", "::1", LAN_HOST})
    api = create_app(noir, lan=True, access=access, start=False)
    noir.start()
    return api, access, clock

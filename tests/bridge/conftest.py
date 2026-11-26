"""Fixtures that run the REAL scoutros.py and bridge.py on the fake ROS in tests/fakes/ros.

Every test gets its own FakeScout and fresh copies of `rospy`, `scoutros` and `bridge`, so the
daemon threads scoutros starts can never reach into the next test.
"""

from __future__ import annotations

import socket
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from tests.fakes.ros import ROS_DIR, FakeScout, install, load_file

JPEG = b"\xff\xd8\xff\xe0fake-jpeg-bytes\xff\xd9"


class FastTime:
    """Stands in for scoutros's `time` module: its 2 s and 5 s waits pass `factor` times faster."""

    def __init__(self, factor: float = 50.0):
        self.factor = factor
        self.t0 = time.time()

    def time(self) -> float:
        return self.t0 + (time.time() - self.t0) * self.factor

    def sleep(self, s: float) -> None:
        time.sleep(s / self.factor)


class FakeClock:
    """A clock a test moves by hand, for the bridge's hold."""

    def __init__(self, t: float = 1000.0):
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, s: float) -> None:
        self.t += s


def wait_for(cond, timeout: float = 1.0, step: float = 0.005) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return bool(cond())


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def load_stack(world: FakeScout, setitem) -> SimpleNamespace:
    install(world, setitem)
    scoutros = load_file("scoutros", ROS_DIR / "scoutros.py")
    setitem(sys.modules, "scoutros", scoutros)
    bridge = load_file("bridge", ROS_DIR / "bridge.py")
    setitem(sys.modules, "bridge", bridge)
    return SimpleNamespace(world=world, scoutros=scoutros, bridge=bridge)


@pytest.fixture
def world():
    w = FakeScout()
    yield w
    w.shutdown = True          # lets this test's scoutros watchdog thread end


@pytest.fixture
def stack(world, monkeypatch):
    return load_stack(world, monkeypatch.setitem)


@pytest.fixture
def ros(stack):
    """A ScoutROS that has run init() against the fake."""
    r = stack.scoutros.ScoutROS("scout_api")
    r.init()
    return r


@pytest.fixture
def bridge(stack, ros):
    """A Bridge with its hold loop and watchdog running on real time."""
    b = stack.bridge.Bridge(ros)
    b.refresh_link()
    b.start()
    yield b
    b.close()


@pytest.fixture
def client(stack, ros):
    """The bridge's HTTP and socket API, through Starlette's TestClient."""
    from fastapi.testclient import TestClient

    b = stack.bridge.Bridge(ros)
    app = stack.bridge.create_app(ros=ros, bridge=b, init_ros=False)
    with TestClient(app) as c:
        b.refresh_link()
        c.bridge = b
        yield c


@pytest.fixture
def served(world, monkeypatch):
    """The real bridge app served by uvicorn on a free port, fake ROS underneath."""
    import uvicorn

    stack = load_stack(world, monkeypatch.setitem)
    port = free_port()
    ros = stack.scoutros.ScoutROS("scout_api")
    b = stack.bridge.Bridge(ros)
    app = stack.bridge.create_app(ros=ros, bridge=b, init_ros=True)
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning",
                                          lifespan="on"))
    t = threading.Thread(target=server.run, name="uvicorn", daemon=True)
    t.start()
    assert wait_for(lambda: server.started and ros._inited, timeout=5.0)
    b.refresh_link()
    stack.port, stack.ros, stack.bridge_obj, stack.server, stack.app = port, ros, b, server, app
    yield stack
    server.should_exit = True
    t.join(timeout=5.0)

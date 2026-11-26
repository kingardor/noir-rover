"""The web UI loads every screen without a console error, keeps text at 11px or more and
nothing outside the window, against the development server's canned data.

Needs Chrome; skipped cleanly when it isn't installed. Runs offline (the dev server is local)."""

from __future__ import annotations

import re
import socket
import threading
import time
from pathlib import Path

import pytest

from tests.ui.chrome import Chrome, chrome_path

WEB = Path(__file__).resolve().parents[2] / "web"
ROUTES = ["drive", "casefile", "casebook", "missions", "people", "lab", "setup"]

needs_chrome = pytest.mark.skipif(chrome_path() is None, reason="Chrome is not installed")


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture(scope="module")
def base_url():
    import uvicorn

    from tests.ui.dev_server import app

    port = free_port()
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error"))
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    for _ in range(100):
        if server.started:
            break
        time.sleep(0.05)
    yield f"http://127.0.0.1:{port}"
    server.should_exit = True
    thread.join(5)


@pytest.fixture(scope="module")
def chrome():
    c = Chrome(1440, 900)
    yield c
    c.close()


def wait_for(c: Chrome, expr: str, timeout: float = 5.0) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if c.eval(expr):
            return True
        c.pump(0.05)
    return False


def open_route(c: Chrome, base: str, route: str) -> None:
    if not c.eval("typeof window.noir === 'object'"):
        c.goto(f"{base}/#/{route}", 0.2)
        assert wait_for(c, "typeof window.noir === 'object'"), "the app did not boot"
    else:
        c.eval(f"location.hash = '#/{route}'")
    shown = f"(() => {{ const s = document.getElementById('scr-{route}'); return !!s && !s.hidden && s.children.length > 0; }})()"
    assert wait_for(c, shown), f"{route} did not show"
    # Let its requests answer and the live picture arrive.
    wait_for(c, "!!(window.noir.store.get('frame') || {}).ok", 3)
    c.pump(0.3)


def test_no_sample_data_or_html_injection_in_web():
    for path in WEB.rglob("*"):
        if path.suffix not in {".js", ".html", ".css"}:
            continue
        text = path.read_text()
        assert not re.search(r"\b(Alice|Bob)\b", text), f"sample person in {path.name}"
        assert "innerHTML" not in text and "insertAdjacentHTML" not in text, f"HTML injection in {path.name}"
        assert "dev_server" not in text, f"{path.name} refers to the dev server"
        # Offline first: nothing loaded from the network (the SVG namespace is a name, not a fetch).
        assert not re.search(r"https?://(?!www\.w3\.org/2000/svg)", text), f"network URL in {path.name}"


@needs_chrome
@pytest.mark.parametrize("route", ROUTES)
def test_route_loads_cleanly(chrome, base_url, route):
    chrome.size(1440, 900)
    chrome.errors.clear()
    open_route(chrome, base_url, route)
    assert chrome.errors == []
    check = chrome.check()
    assert check["small"] == [], f"text below 11px: {check['small']}"
    assert check["over"] == [], f"outside the window: {check['over']}"


@needs_chrome
@pytest.mark.parametrize("size", [(844, 390), (390, 844)])
def test_drive_on_a_phone(chrome, base_url, size):
    chrome.size(*size, mobile=True)
    chrome.errors.clear()
    open_route(chrome, base_url, "drive")
    layout = "land" if size[0] > size[1] else "port"
    assert wait_for(chrome, f"document.body.dataset.layout === '{layout}'")
    chrome.pump(0.2)
    assert chrome.errors == []
    check = chrome.check()
    assert check["small"] == [] and check["over"] == [], check
    # Stop stays on screen in both.
    visible_stop = """[...document.querySelectorAll('[data-action="stop"]')].some((b) => {
        const r = b.getBoundingClientRect();
        return r.width > 0 && r.left >= 0 && r.top >= 0 && r.right <= innerWidth && r.bottom <= innerHeight
          && getComputedStyle(b).visibility !== 'hidden';
    })"""
    assert chrome.eval(visible_stop)
    chrome.size(1440, 900)

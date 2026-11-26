"""Headless Chrome over the DevTools protocol, for checking the web UI: console errors,
screenshots, and the in-page layout check. Development and test aid only.

    uv run python -m tests.ui.chrome --url http://127.0.0.1:8013/#/drive --size 1440x900 --shot /tmp/ui.png
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import tempfile
import time
import urllib.request
from base64 import b64decode
from pathlib import Path

from websockets.sync.client import connect

CHROME = os.environ.get("CHROME", "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome")

# Runs in the page: every visible text node at least 11px, nothing poking out of the window
# (scrolling containers may hold more than they show; their own box must still fit).
CHECK_JS = r"""
(() => {
  const W = innerWidth, H = innerHeight, small = [], over = [];
  const visible = (el) => {
    for (let e = el; e && e !== document.documentElement; e = e.parentElement) {
      const s = getComputedStyle(e);
      if (s.display === 'none' || s.visibility === 'hidden' || +s.opacity === 0) return false;
    }
    return true;
  };
  const clipped = (el) => {
    // inside an ancestor that clips (overflow hidden/auto): judge by that ancestor instead
    for (let e = el.parentElement; e && e !== document.body; e = e.parentElement) {
      const s = getComputedStyle(e);
      if (s.overflowX !== 'visible' || s.overflowY !== 'visible') return true;
    }
    return false;
  };
  const walker = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT);
  for (let n = walker.nextNode(); n; n = walker.nextNode()) {
    if (!n.textContent.trim()) continue;
    const el = n.parentElement;
    if (!el || el.closest('.sr, script, style, svg') || !visible(el)) continue;
    const r = el.getBoundingClientRect();
    if (r.width === 0 || r.height === 0) continue;
    const fs = parseFloat(getComputedStyle(el).fontSize);
    if (fs < 11) small.push(`${fs}px: ${n.textContent.trim().slice(0, 40)}`);
  }
  for (const el of document.body.querySelectorAll('*')) {
    if (el.closest('.sr, svg') || !visible(el) || clipped(el)) continue;
    const r = el.getBoundingClientRect();
    if (r.width === 0 || r.height === 0) continue;
    if (el.matches('canvas.camera, .overlay, .overlay *')) continue;   // the picture covers the window on purpose
    if (r.right > W + 1 || r.bottom > H + 1 || r.left < -1 || r.top < -1) {
      over.push(`${el.tagName.toLowerCase()}.${[...el.classList].join('.')} ${Math.round(r.left)},${Math.round(r.top)} ${Math.round(r.width)}x${Math.round(r.height)}`);
    }
  }
  const doc = document.documentElement;
  if (doc.scrollWidth > W + 1 || doc.scrollHeight > H + 1) over.push(`page scrolls: ${doc.scrollWidth}x${doc.scrollHeight}`);
  return {small: small.slice(0, 20), over: over.slice(0, 20)};
})()
"""


def chrome_path() -> str | None:
    return CHROME if Path(CHROME).exists() else shutil.which("google-chrome") or shutil.which("chromium")


class Chrome:
    """One headless Chrome with one page. Collects console errors and exceptions as it goes."""

    def __init__(self, width: int = 1440, height: int = 900, extra_args: tuple[str, ...] = ()) -> None:
        path = chrome_path()
        if not path:
            raise RuntimeError("Chrome is not installed")
        self.profile = tempfile.mkdtemp(prefix="noir-ui-")
        self.proc = subprocess.Popen(
            [path, "--headless=new", "--remote-debugging-port=0", f"--user-data-dir={self.profile}",
             "--no-first-run", "--no-default-browser-check", "--hide-scrollbars", "--mute-audio",
             "--autoplay-policy=no-user-gesture-required", f"--window-size={width},{height}", *extra_args, "about:blank"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        port_file = Path(self.profile) / "DevToolsActivePort"
        for _ in range(100):
            if port_file.exists() and port_file.read_text().strip():
                break
            time.sleep(0.1)
        port = int(port_file.read_text().split()[0])
        for _ in range(50):
            try:
                targets = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list"))
                page = next(t for t in targets if t["type"] == "page")
                break
            except Exception:  # noqa: BLE001 — Chrome is still starting
                time.sleep(0.1)
        self._conn = connect(page["webSocketDebuggerUrl"], max_size=None, open_timeout=10)
        self.ws = self._conn.__enter__()
        self.next_id = 0
        self.errors: list[str] = []
        self.call("Runtime.enable")
        self.call("Log.enable")
        self.call("Page.enable")
        self.size(width, height)

    def _on_event(self, msg: dict) -> None:
        m, p = msg.get("method"), msg.get("params", {})
        if m == "Runtime.exceptionThrown":
            d = p.get("exceptionDetails", {})
            self.errors.append(f"exception: {d.get('exception', {}).get('description') or d.get('text')}")
        elif m == "Runtime.consoleAPICalled" and p.get("type") == "error":
            self.errors.append("console.error: " + " ".join(str(a.get("value", a.get("description", "")))
                                                         for a in p.get("args", [])))
        elif m == "Log.entryAdded" and p.get("entry", {}).get("level") == "error":
            e = p["entry"]
            self.errors.append(f"log: {e.get('text')} {e.get('url', '')}")

    def call(self, method: str, **params):
        self.next_id += 1
        my_id = self.next_id
        self.ws.send(json.dumps({"id": my_id, "method": method, "params": params}))
        while True:
            msg = json.loads(self.ws.recv(timeout=30))
            if msg.get("id") == my_id:
                if "error" in msg:
                    raise RuntimeError(f"{method}: {msg['error']}")
                return msg.get("result", {})
            self._on_event(msg)

    def pump(self, seconds: float) -> None:
        """Let the page run for a while, collecting events."""
        end = time.time() + seconds
        while (left := end - time.time()) > 0:
            try:
                self._on_event(json.loads(self.ws.recv(timeout=left)))
            except TimeoutError:
                break

    def size(self, width: int, height: int, mobile: bool = False) -> None:
        self.call("Emulation.setDeviceMetricsOverride", width=width, height=height, deviceScaleFactor=1,
                  mobile=mobile)

    def goto(self, url: str, wait: float = 1.5) -> None:
        self.call("Page.navigate", url=url)
        self.pump(wait)

    def eval(self, expr: str):
        res = self.call("Runtime.evaluate", expression=expr, returnByValue=True, awaitPromise=True)
        if "exceptionDetails" in res:
            raise RuntimeError(res["exceptionDetails"].get("text"))
        return res.get("result", {}).get("value")

    def check(self) -> dict:
        return self.eval(CHECK_JS)

    def shot(self, path: str) -> None:
        data = self.call("Page.captureScreenshot", format="png")["data"]
        Path(path).write_bytes(b64decode(data))

    def close(self) -> None:
        try:
            self.ws.close()
        finally:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
            shutil.rmtree(self.profile, ignore_errors=True)


def main() -> None:
    p = argparse.ArgumentParser(description="Screenshot and check a page in headless Chrome.")
    p.add_argument("--url", required=True, action="append")
    p.add_argument("--size", default="1440x900")
    p.add_argument("--shot", action="append", default=[])
    p.add_argument("--wait", type=float, default=2.0)
    p.add_argument("--eval", default=None)
    a = p.parse_args()
    w, h = (int(v) for v in a.size.split("x"))
    c = Chrome(w, h)
    try:
        c.size(w, h, mobile=w < 900 or h < 500)
        for i, url in enumerate(a.url):
            c.errors.clear()
            c.goto(url, a.wait)
            if a.eval:
                print("eval:", json.dumps(c.eval(a.eval)))
            if i < len(a.shot):
                c.shot(a.shot[i])
            print(url, json.dumps({"check": c.check(), "errors": c.errors}))
    finally:
        c.close()


if __name__ == "__main__":
    main()

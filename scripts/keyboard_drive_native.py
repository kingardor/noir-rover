#!/usr/bin/env python3
"""
Native macOS keyboard teleoperation — sends commands to the app on :8012, in the raw
/robot/move shape (x = right, y = forward, rotate positive = left; see docs/API.md).

Usage:
  python3 scripts/keyboard_drive_native.py

  W/S = forward / backward
  A/D = strafe left / right
  Q/E = rotate CCW / CW
  SPACE or ESC = latch Stop (release from the Cockpit)
  Ctrl+C = quit
"""
import curses
import os
import time
import urllib.request
import json

BRIDGE_URL = os.getenv("BRIDGE_URL", "http://localhost:8012")
SPEED_LIN  = float(os.getenv("KD_SPEED_LIN", "0.4"))
SPEED_ROT  = float(os.getenv("KD_SPEED_ROT", "4.0"))
SEND_HZ    = int(os.getenv("KD_HZ", "10"))
HOLD_MS    = int(os.getenv("KD_HOLD_MS", "200"))   # duration_ms per command

_KEY_MAP = {
    ord('w'): ( 0.0,  SPEED_LIN,  0.0),
    ord('s'): ( 0.0, -SPEED_LIN,  0.0),
    ord('a'): (-SPEED_LIN, 0.0,   0.0),
    ord('d'): ( SPEED_LIN, 0.0,   0.0),
    ord('q'): ( 0.0,  0.0,  SPEED_ROT),   # counter-clockwise = left = positive
    ord('e'): ( 0.0,  0.0, -SPEED_ROT),
}


def _post(endpoint, payload):
    req = urllib.request.Request(
        f"{BRIDGE_URL}/{endpoint}",
        data=json.dumps(payload).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=0.3):
            pass
    except Exception:
        pass


def run(stdscr):
    curses.noecho()
    curses.cbreak()
    stdscr.keypad(True)
    stdscr.nodelay(True)

    stdscr.clear()
    stdscr.addstr(0, 0, "Noir rover keyboard control")
    stdscr.addstr(1, 0, f"  bridge: {BRIDGE_URL}")
    stdscr.addstr(2, 0, f"  speed {SPEED_LIN} m/s  rot {SPEED_ROT} rad/s  {SEND_HZ} Hz")
    stdscr.addstr(4, 0, "  W/S = fwd/back   A/D = strafe   Q/E = rotate")
    stdscr.addstr(5, 0, "  SPACE / ESC = latch Stop     Ctrl+C = quit")
    stdscr.addstr(7, 0, "status: idle")
    stdscr.refresh()

    x = y = r = 0.0
    dt = 1.0 / SEND_HZ
    last_key = "–"
    motion_until = 0.0

    try:
        while True:
            # Curses reports key presses and repeats, never key releases. Only an
            # actual input may renew the lease. Discard repeats buffered during I/O.
            ch = curses.ERR
            stop_pressed = False
            while (key := stdscr.getch()) != curses.ERR:
                if key == 3:
                    return
                if key in (ord(' '), 27):
                    stop_pressed = True
                ch = key
            if stop_pressed:
                _post("api/stop", {})
                motion_until = 0.0
                last_key = 'STOP'
                x = y = r = 0.0
            elif ch in _KEY_MAP:
                x, y, r = _KEY_MAP[ch]
                last_key = chr(ch)
                motion_until = time.monotonic() + HOLD_MS / 1000
                _post("robot/move", {"x": x, "y": y, "rotate": r, "duration_ms": HOLD_MS})
            elif ch != curses.ERR or time.monotonic() >= motion_until:
                if ch != curses.ERR and motion_until:
                    _post("robot/stop", {})
                motion_until = 0.0
                x = y = r = 0.0

            stdscr.addstr(7, 0, f"key: {last_key:<6}  x={x:+.2f}  y={y:+.2f}  r={r:+.1f}   ")
            stdscr.refresh()
            time.sleep(dt)
    finally:
        _post("robot/stop", {})


if __name__ == "__main__":
    curses.wrapper(run)

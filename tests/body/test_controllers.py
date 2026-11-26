"""Native controller transports, without a gamepad, terminal or network."""

import curses
import queue
from types import SimpleNamespace

from controllers import driver
from scripts import keyboard_drive_native as keyboard


def test_gamepad_stop_survives_shutdown_and_supersedes_moves(monkeypatch):
    monkeypatch.setattr(driver, "_send_q", queue.SimpleQueue())
    driver._send_move(0, 0.2, 0)
    driver._send_stop()
    driver._send_q.put(None)
    sent = []
    def post(url, **kwargs):
        sent.append(url)
        return SimpleNamespace(status_code=200)
    driver._sender_loop(SimpleNamespace(post=post))
    assert sent == [f"{driver.BRIDGE_URL}/robot/stop"]


def test_gamepad_sends_stop_before_new_motion_and_uses_remaining_hold(monkeypatch):
    monkeypatch.setattr(driver, "_send_q", queue.SimpleQueue())
    now = [10.0]
    monkeypatch.setattr(driver, "time", SimpleNamespace(monotonic=lambda: now[0]))
    driver._send_move(0, 0.2, 0)
    driver._send_stop()
    driver._send_move(0, 0.1, 0)
    driver._send_move(0, 0.3, 0)
    now[0] += 0.25
    sent = []
    def post(url, json, timeout):
        sent.append((url, json))
        if url.endswith("/move"):
            driver._send_q.put(None)
        return SimpleNamespace(status_code=200)
    driver._sender_loop(SimpleNamespace(post=post))
    assert [s[0].rsplit("/", 1)[1] for s in sent] == ["stop", "move"]
    assert sent[1][1]["y"] == 0.3
    assert sent[1][1]["duration_ms"] == 150


def test_gamepad_discards_move_after_entire_hold_elapsed(monkeypatch):
    from unittest.mock import Mock

    class ExpiredQueue(queue.SimpleQueue):
        def get(self):
            # Deliver the shutdown signal on the *next* blocking read, after the
            # worker has processed the single stale message in isolation.
            return None if self.empty() else super().get()

    monkeypatch.setattr(driver, "_send_q", ExpiredQueue())
    monkeypatch.setattr(driver, "time", SimpleNamespace(monotonic=lambda: 0.0))
    driver._send_move(0, 0.2, 0)
    monkeypatch.setattr(driver, "time", SimpleNamespace(monotonic=lambda: 1.0))
    http = Mock()
    driver._sender_loop(http)
    http.post.assert_not_called()


def test_native_keyboard_only_renews_on_input_and_space_latches(monkeypatch):
    from unittest.mock import Mock

    monkeypatch.setattr(curses, "noecho", lambda: None)
    monkeypatch.setattr(curses, "cbreak", lambda: None)
    monkeypatch.setattr(keyboard.time, "sleep", lambda dt: None)
    screen = Mock()
    screen.getch.side_effect = [
        ord("w"), curses.ERR, curses.ERR, curses.ERR,
        ord("q"), ord(" "), ord("w"), curses.ERR, 3,
    ]
    sent = []
    monkeypatch.setattr(keyboard, "_post", lambda endpoint, payload: sent.append((endpoint, payload)))
    keyboard.run(screen)
    assert [endpoint for endpoint, _ in sent] == ["robot/move", "api/stop", "robot/stop"]
    assert sent[0][1]["duration_ms"] == keyboard.HOLD_MS

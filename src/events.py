"""The event bus: everything worth showing goes through here, from any thread."""

from __future__ import annotations

import threading
import time
from typing import Any, Callable


class EventBus:
    """Fan-out to listeners. A slow or broken listener never holds up the caller's work:
    `publish` only calls callbacks, and callbacks are expected to hand off (the server's
    listener drops the event into each socket's queue)."""

    def __init__(self) -> None:
        self._listeners: list[Callable[[dict], None]] = []
        self._lock = threading.Lock()

    def publish(self, type: str, **data: Any) -> None:
        event = {"type": type, "ts": time.time(), **data}
        with self._lock:
            listeners = list(self._listeners)
        for listener in listeners:
            try:
                listener(event)
            except Exception:  # noqa: BLE001 — one bad listener must not break the rest
                pass

    def subscribe(self, callback: Callable[[dict], None]) -> Callable[[], None]:
        with self._lock:
            self._listeners.append(callback)

        def unsubscribe() -> None:
            with self._lock:
                if callback in self._listeners:
                    self._listeners.remove(callback)

        return unsubscribe

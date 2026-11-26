"""Fake `rostopic`: only `get_topic_class`, answered by the bound FakeScout."""

from __future__ import annotations

_world = None


def get_topic_class(topic, blocking=False):
    if _world is None:
        return None, None, None
    return _world.topic_class(topic)

"""A pure-Python stand-in for the parts of `rospy` that scoutros.py uses.

Each test loads a fresh copy of this module bound to its own FakeScout (see `load` in
`tests/fakes/ros/__init__.py`), so threads left over from one test can never touch the next.
"""

from __future__ import annotations

import logging

_world = None          # the FakeScout this copy talks to; set by the loader
_log = logging.getLogger("fake.rospy")


class ROSException(Exception):
    pass


class ServiceException(Exception):
    pass


class ROSInterruptException(ROSException):
    pass


def _w():
    if _world is None:
        raise ROSException("fake rospy is not bound to a FakeScout")
    return _world


def init_node(name, **kwargs) -> None:
    w = _w()
    w.init_calls.append((name, dict(kwargs)))
    w.wait_for_master()


def is_shutdown() -> bool:
    return _w().shutdown


def signal_shutdown(reason: str = "") -> None:
    _w().shutdown = True


def loginfo(msg, *args) -> None:
    _log.info(msg, *args)


def logwarn(msg, *args) -> None:
    _log.warning(msg, *args)


def logerr(msg, *args) -> None:
    _log.error(msg, *args)


def logdebug(msg, *args) -> None:
    _log.debug(msg, *args)


def get_published_topics(namespace: str = "/"):
    try:
        return _w().published_topics()
    except Exception as e:
        raise ROSException(str(e)) from e


def wait_for_service(service: str, timeout=None) -> None:
    try:
        _w().service_available(service)
    except Exception as e:
        raise ROSException(str(e)) from e


class Publisher:
    def __init__(self, name, data_class, queue_size=None, **kwargs):
        self.topic = name
        self.data_class = data_class
        self.queue_size = queue_size
        self._world = _w()
        self._closed = False
        self._world.add_publisher(self)

    def publish(self, msg) -> None:
        if self._closed:
            raise ROSException("publish() to a closed topic")
        self._world.on_publish(self, msg)

    def get_num_connections(self) -> int:
        return 0 if self._closed else self._world.connections(self)

    def unregister(self) -> None:
        self._closed = True
        self._world.remove_publisher(self)


class Subscriber:
    def __init__(self, name, data_class, callback=None, callback_args=None, queue_size=None, **kw):
        self.topic = name
        self.data_class = data_class
        self.callback = callback
        self._world = _w()
        self._world.add_subscriber(self)

    def unregister(self) -> None:
        self._world.remove_subscriber(self)


class ServiceProxy:
    def __init__(self, name, service_class, persistent=False, headers=None):
        self.resolved_name = name
        self.service_class = service_class
        self.persistent = persistent
        self._world = _w()

    def __call__(self, *args, **kwargs):
        try:
            return self._world.call(self.resolved_name, self.service_class, kwargs)
        except TypeError:
            raise
        except Exception as e:
            raise ServiceException(str(e)) from e

    call = __call__

    def close(self) -> None:
        pass

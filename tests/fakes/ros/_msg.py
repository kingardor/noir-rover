"""A tiny base for fake ROS messages: named fields with defaults, nothing else."""

from __future__ import annotations

import copy


class Msg:
    _type = "fake/Msg"
    _fields: dict = {}

    def __init__(self, **kwargs):
        for name, default in self._fields.items():
            value = kwargs.pop(name) if name in kwargs else copy.deepcopy(default)
            if isinstance(value, type) and issubclass(value, Msg):
                value = value()
            setattr(self, name, value)
        if kwargs:
            raise AttributeError(f"{self._type} has no field(s) {sorted(kwargs)}")

    def __repr__(self) -> str:
        inner = ", ".join(f"{k}={getattr(self, k)!r}" for k in self._fields)
        return f"{self._type}({inner})"


class Service:
    """A fake .srv: `_request` and `_response` name the fields and their defaults."""

    _type = "fake/Service"
    _request: dict = {}
    _response: dict = {}


class Response:
    def __init__(self, fields: dict):
        for k, v in fields.items():
            setattr(self, k, v)

    def __repr__(self) -> str:
        return f"Response({self.__dict__!r})"

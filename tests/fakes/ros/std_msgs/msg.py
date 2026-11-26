"""Fake std_msgs.msg (roller_eye depends on it; nothing here reads it)."""

from tests.fakes.ros._msg import Msg


class String(Msg):
    _type = "std_msgs/String"
    _fields = {"data": ""}


class Header(Msg):
    _type = "std_msgs/Header"
    _fields = {"seq": 0, "stamp": 0, "frame_id": ""}

"""Fake roller_eye.msg: the camera frame and the battery status array (see ros-noetic/roller_eye)."""

from tests.fakes.ros._msg import Msg


class frame(Msg):
    _type = "roller_eye/frame"
    _fields = {"seq": 0, "stamp": 0, "session": 0, "type": 1, "oseq": 0,
               "par1": 0, "par2": 0, "par3": 0, "par4": 0, "data": b""}


class status(Msg):
    _type = "roller_eye/status"
    _fields = {"status": []}

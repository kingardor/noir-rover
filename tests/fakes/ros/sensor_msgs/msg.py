"""Fake sensor_msgs.msg: Range (the ToF) and Imu."""

from tests.fakes.ros._msg import Msg
from tests.fakes.ros.geometry_msgs.msg import Quaternion, Vector3


class Range(Msg):
    _type = "sensor_msgs/Range"
    _fields = {"range": 0.0, "min_range": 0.0, "max_range": 0.0}


class Imu(Msg):
    _type = "sensor_msgs/Imu"
    _fields = {"orientation": Quaternion, "angular_velocity": Vector3, "linear_acceleration": Vector3}

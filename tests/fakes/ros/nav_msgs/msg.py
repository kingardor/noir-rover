"""Fake nav_msgs.msg: Odometry."""

from tests.fakes.ros._msg import Msg
from tests.fakes.ros.geometry_msgs.msg import PoseWithCovariance, TwistWithCovariance


class Odometry(Msg):
    _type = "nav_msgs/Odometry"
    _fields = {"pose": PoseWithCovariance, "twist": TwistWithCovariance}

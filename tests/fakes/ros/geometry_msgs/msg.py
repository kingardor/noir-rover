"""Fake geometry_msgs.msg: just the fields scoutros.py and the bridge touch."""

from tests.fakes.ros._msg import Msg


class Vector3(Msg):
    _type = "geometry_msgs/Vector3"
    _fields = {"x": 0.0, "y": 0.0, "z": 0.0}


class Point(Msg):
    _type = "geometry_msgs/Point"
    _fields = {"x": 0.0, "y": 0.0, "z": 0.0}


class Quaternion(Msg):
    _type = "geometry_msgs/Quaternion"
    _fields = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}


class Pose(Msg):
    _type = "geometry_msgs/Pose"
    _fields = {"position": Point, "orientation": Quaternion}


class PoseWithCovariance(Msg):
    _type = "geometry_msgs/PoseWithCovariance"
    _fields = {"pose": Pose}


class Twist(Msg):
    _type = "geometry_msgs/Twist"
    _fields = {"linear": Vector3, "angular": Vector3}


class TwistWithCovariance(Msg):
    _type = "geometry_msgs/TwistWithCovariance"
    _fields = {"twist": Twist}

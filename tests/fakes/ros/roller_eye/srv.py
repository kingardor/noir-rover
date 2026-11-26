"""Fake roller_eye.srv: the services scoutros.py calls, with the fields of the real .srv files."""

from tests.fakes.ros._msg import Service


class algo_action(Service):
    _type = "roller_eye/algo_action"
    _request = {"xSpeed": 0.0, "ySpeed": 0.0, "rotatedSpeed": 0.0, "time": 0}
    _response = {"ret": 0}


class algo_move(Service):
    _type = "roller_eye/algo_move"
    _request = {"xDistance": 0.0, "yDistance": 0.0, "speed": 0.0}
    _response = {"ret": 0}


class algo_roll(Service):
    _type = "roller_eye/algo_roll"
    _request = {"angle": 0.0, "rotatedSpeed": 0.0, "timeout": 0, "error": 0.0}
    _response = {"ret": 0}


class nav_list_path(Service):
    _type = "roller_eye/nav_list_path"
    _request = {}
    _response = {"path_list": [], "size_list": [], "create_time_list": [], "name_list": []}


class nav_patrol(Service):
    _type = "roller_eye/nav_patrol"
    _request = {"isFromOutStart": 0, "name": ""}
    _response = {"ret": 0}


class nav_patrol_stop(Service):
    _type = "roller_eye/nav_patrol_stop"


class nav_cancel(Service):
    _type = "roller_eye/nav_cancel"


class nav_get_status(Service):
    _type = "roller_eye/nav_get_status"
    _response = {"status": 0}


class nav_path_save(Service):
    _type = "roller_eye/nav_path_save"
    _request = {"name": ""}

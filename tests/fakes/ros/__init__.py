"""Fake ROS: `rospy`, `rostopic`, the message packages and `roller_eye`, backed by FakeScout.

    world = FakeScout()
    mods = modules(world)                 # put these into sys.modules (monkeypatch.setitem)
    scoutros = load_file("scoutros", ROS_DIR / "scoutros.py")

`rospy` and `rostopic` are loaded fresh for every world; the message modules are plain data
and shared.
"""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path

from tests.fakes.ros import _msg  # noqa: F401  (imported so the packages below resolve)
from tests.fakes.ros.geometry_msgs import msg as geometry_msg
from tests.fakes.ros.nav_msgs import msg as nav_msg
from tests.fakes.ros.roller_eye import msg as roller_msg
from tests.fakes.ros.roller_eye import srv as roller_srv
from tests.fakes.ros.scout import FakeScout, MasterDown, Publish
from tests.fakes.ros.sensor_msgs import msg as sensor_msg
from tests.fakes.ros.std_msgs import msg as std_msg

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
ROS_DIR = ROOT / "ros-noetic"

__all__ = ["FakeScout", "MasterDown", "Publish", "modules", "load_file", "ROS_DIR"]


def load_file(name: str, path: Path) -> types.ModuleType:
    """Import `path` as a brand-new module called `name` (not cached in sys.modules)."""
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _package(name: str, **children) -> types.ModuleType:
    pkg = types.ModuleType(name)
    pkg.__path__ = []
    for k, v in children.items():
        setattr(pkg, k, v)
    return pkg


def modules(world: FakeScout) -> dict[str, types.ModuleType]:
    """Every module scoutros.py imports, the ROS ones bound to `world`."""
    rospy = load_file("rospy", HERE / "rospy.py")
    rospy._world = world
    rostopic = load_file("rostopic", HERE / "rostopic.py")
    rostopic._world = world
    return {
        "rospy": rospy,
        "rostopic": rostopic,
        "geometry_msgs": _package("geometry_msgs", msg=geometry_msg),
        "geometry_msgs.msg": geometry_msg,
        "sensor_msgs": _package("sensor_msgs", msg=sensor_msg),
        "sensor_msgs.msg": sensor_msg,
        "nav_msgs": _package("nav_msgs", msg=nav_msg),
        "nav_msgs.msg": nav_msg,
        "std_msgs": _package("std_msgs", msg=std_msg),
        "std_msgs.msg": std_msg,
        "roller_eye": _package("roller_eye", msg=roller_msg, srv=roller_srv),
        "roller_eye.msg": roller_msg,
        "roller_eye.srv": roller_srv,
    }


def install(world: FakeScout, setitem=None) -> dict[str, types.ModuleType]:
    """Put the fake modules into sys.modules. Pass `monkeypatch.setitem` to have them undone."""
    mods = modules(world)
    for name, mod in mods.items():
        if setitem:
            setitem(sys.modules, name, mod)
        else:
            sys.modules[name] = mod
    return mods

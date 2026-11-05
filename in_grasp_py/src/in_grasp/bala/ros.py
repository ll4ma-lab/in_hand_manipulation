"""ROS 1 stand-ins for Bala's Python 2 servers and gait loop (MIGRATION.md M9 P1).

His code talks to its servers through rospy services and genpy messages. Here they become
in-process calls with the same contract:

- messages behave like genpy's: fields in definition order with genpy's defaults, and positional
  construction that requires exactly one argument per field (genpy's ``TypeError`` otherwise);
- services use **the definitions in force when his recorded runs were made** (``RelocateFingerKin``
  from ``grasp_gaits/srv`` at ddbda3c^, ``InGraspManipulationSd``, ``GetHandContact``, ...);
- a call copies the request to the server and the response back, as ROS serialization does: values
  are checked against the field types (genpy fails to serialize a wrong type), primitive arrays
  arrive as tuples, and neither side sees the other's objects. That matters: his relocation server
  edits the request's joint state in place.

``SHELL_FIXES`` are off by default; they let his Python servers run against his own client where,
as committed, they can't (documented in PROVENANCE.md):

- ``fill_missing_response_fields``: a response built with fewer positional values than fields gets
  defaults for the rest (his kinematic relocation server returns 3 of ``RelocateFingerKin``'s 4);
- ``f_index_as_int64``: ``InGraspManipulationSd.f_index`` (``int16[]``) arrives as ``Int64``
  messages (his in-grasp server reads ``f_index[i].data``).
"""

from __future__ import annotations

import copy
import os
import pickle
import time as _time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from ..paths import REPO_ROOT

SHELL_FIXES = {"fill_missing_response_fields": False, "f_index_as_int64": False}

_INT = {"int8", "int16", "int32", "int64", "uint8", "uint16", "uint32", "uint64", "byte", "char"}
_FLOAT = {"float32", "float64"}


class SerializationError(Exception):
    """genpy.SerializationError: a field value doesn't match its declared type."""


class ServiceException(Exception):
    pass


class Time:
    def __init__(self, secs=0, nsecs=0):
        self.secs, self.nsecs = int(secs), int(nsecs)

    @classmethod
    def now(cls):
        return cls.from_sec(_time.time())

    @classmethod
    def from_sec(cls, t):
        secs = int(t)
        return cls(secs, int(round((t - secs) * 1e9)))

    def to_sec(self):
        return self.secs + 1e-9 * self.nsecs

    def __setstate__(self, state):
        """genpy's Time/Duration pickle as [secs, nsecs]; ours as their ``__dict__``."""
        if isinstance(state, dict):
            self.__dict__.update(state)
        else:
            self.secs, self.nsecs = int(state[0]), int(state[1])


class Duration(Time):
    pass


class Arr:
    """A ``T[]`` field; ``item`` is a primitive type name or a message class."""

    def __init__(self, item):
        self.item = item


class Message:
    """genpy.Message. ``_fields`` is [(name, type)], type a primitive name, an ``Arr`` or a Message class."""

    _fields: list = []
    _is_response = False

    def __init__(self, *args, **kwds):
        names = [n for n, _ in self._fields]
        if args and kwds:
            raise TypeError("Message constructor may only use args OR keywords, not both")
        if args and len(args) != len(names):
            lenient = self._is_response and SHELL_FIXES["fill_missing_response_fields"] and len(args) < len(names)
            if not lenient:
                raise TypeError(f"Invalid number of arguments, args should be {names} args are{args}")
        for name, value in zip(names, args):
            setattr(self, name, value)
        for name, value in kwds.items():
            if name not in names:
                raise AttributeError(f"{type(self).__name__} has no field {name}")
            setattr(self, name, value)
        for name, ftype in self._fields:
            if not hasattr(self, name):
                setattr(self, name, _default(ftype))

    def __repr__(self):
        return f"{type(self).__name__}(" + ", ".join(f"{n}={getattr(self, n)!r}" for n, _ in self._fields) + ")"

    def __setstate__(self, state):
        """genpy pickles a message as the list of its field values; ours pickle their ``__dict__``."""
        if isinstance(state, dict):
            self.__dict__.update(state)
        else:
            for (name, _), value in zip(self._fields, state):
                setattr(self, name, value)


def _default(ftype):
    if isinstance(ftype, Arr):
        return []
    if isinstance(ftype, type):
        return ftype()
    if ftype in _INT:
        return 0
    if ftype in _FLOAT:
        return 0.0
    return {"bool": False, "string": "", "time": Time(), "duration": Duration()}[ftype]


def _transport(value, ftype, where: str):
    """``value`` as the other end of a ROS connection receives it (raises like genpy on bad types)."""
    if isinstance(ftype, Arr):
        try:
            items = list(value)
        except TypeError as e:
            raise SerializationError(f"{where}: expected a sequence") from e
        out = [_transport(v, ftype.item, f"{where}[{i}]") for i, v in enumerate(items)]
        primitive = isinstance(ftype.item, str) and ftype.item != "string"
        return tuple(out) if primitive else out  # genpy deserializes primitive arrays as tuples
    if isinstance(ftype, type):
        out = ftype.__new__(ftype)
        for name, sub in ftype._fields:
            if not hasattr(value, name):
                raise SerializationError(f"{where}: {type(value).__name__} has no field {name} ({ftype.__name__})")
            setattr(out, name, _transport(getattr(value, name), sub, f"{where}.{name}"))
        return out
    if ftype in _INT:
        if not isinstance(value, (int, np.integer)):
            raise SerializationError(f"{where}: {value!r} is not an integer ({ftype})")
        return int(value)
    if ftype in _FLOAT:
        # genpy packs with struct.pack('<d'), which takes anything with __float__ (e.g. a 1-element
        # NumPy array, as pyOpt returns the cost)
        if isinstance(value, (str, bytes)):
            raise SerializationError(f"{where}: {value!r} is not a number ({ftype})")
        if isinstance(value, np.ndarray) and value.size == 1:  # NumPy 1.x's float() took these
            value = value.reshape(()).item()
        try:
            return float(value)
        except (TypeError, ValueError) as e:
            raise SerializationError(f"{where}: {value!r} is not a number ({ftype})") from e
    if ftype == "bool":
        return bool(value)
    if ftype == "string":
        if not isinstance(value, (str, bytes)):
            raise SerializationError(f"{where}: {value!r} is not a string")
        return value
    return copy.copy(value)  # time, duration


def message(name: str, fields: list, response: bool = False) -> type:
    return type(name, (Message,), {"_fields": fields, "_is_response": response})


# ---------------- messages (ROS Kinetic definitions) ----------------
Header = message("Header", [("seq", "uint32"), ("stamp", "time"), ("frame_id", "string")])
Int64 = message("Int64", [("data", "int64")])
Point = message("Point", [("x", "float64"), ("y", "float64"), ("z", "float64")])
Vector3 = message("Vector3", [("x", "float64"), ("y", "float64"), ("z", "float64")])
Quaternion = message("Quaternion", [("x", "float64"), ("y", "float64"), ("z", "float64"), ("w", "float64")])
Pose = message("Pose", [("position", Point), ("orientation", Quaternion)])
PoseStamped = message("PoseStamped", [("header", Header), ("pose", Pose)])
PointStamped = message("PointStamped", [("header", Header), ("point", Point)])
Transform = message("Transform", [("translation", Vector3), ("rotation", Quaternion)])
TransformStamped = message("TransformStamped", [("header", Header), ("child_frame_id", "string"),
                                                ("transform", Transform)])  # fmt: skip
Twist = message("Twist", [("linear", Vector3), ("angular", Vector3)])
TwistStamped = message("TwistStamped", [("header", Header), ("twist", Twist)])
JointState = message("JointState", [("header", Header), ("name", Arr("string")), ("position", Arr("float64")),
                                    ("velocity", Arr("float64")), ("effort", Arr("float64"))])  # fmt: skip
JointTrajectoryPoint = message("JointTrajectoryPoint", [
    ("positions", Arr("float64")), ("velocities", Arr("float64")), ("accelerations", Arr("float64")),
    ("effort", Arr("float64")), ("time_from_start", "duration")])  # fmt: skip
JointTrajectory = message("JointTrajectory", [("header", Header), ("joint_names", Arr("string")),
                                              ("points", Arr(JointTrajectoryPoint))])  # fmt: skip


# ---------------- services (definitions current when his runs were recorded) ----------------
class Service:
    _request: type
    _response: type


def service(name: str, request: list, response: list):
    req = message(name + "Request", request)
    res = message(name + "Response", response, response=True)
    return type(name, (Service,), {"_request": req, "_response": res}), req, res


# grasp_gaits/srv/RelocateFingerKin.srv @ ddbda3c^ (rewritten in ddbda3c, after his runs)
RelocateFingerKin, RelocateFingerKinRequest, RelocateFingerKinResponse = service(
    "RelocateFingerKin",
    [("obj_pose", PoseStamped), ("contact_pts", Arr(PointStamped)), ("f_idx", "int64"),
     ("des_contact_pt", PointStamped), ("js", JointState), ("T", "int64")],
    [("next_contact_pt", PointStamped), ("n_js", JointState), ("stability_score", "float64"),
     ("joint_traj", JointTrajectory)],
)  # fmt: skip
# in_grasp_manipulation/srv/InGraspManipulationSd.srv (unchanged 2017-09-08 .. HEAD)
InGraspManipulationSd, InGraspManipulationSdRequest, InGraspManipulationSdResponse = service(
    "InGraspManipulationSd",
    [("init_joints", JointState), ("object_pose", PoseStamped), ("des_contact_pts", Arr(PointStamped)),
     ("f_index", Arr("int16")), ("T", "int16"), ("weights", Arr("float64")), ("desired_object_pose", PoseStamped)],
    [("n_js", JointState), ("n_obj_pose", PoseStamped), ("joint_traj", JointTrajectory)],
)  # fmt: skip
# in_hand_manipulation/srv/GetHandContact.srv @ ddbda3c^
GetHandContact, GetHandContactRequest, GetHandContactResponse = service(
    "GetHandContact",
    [("obj_pose", PoseStamped), ("joint_state", JointState), ("f_index", Arr(Int64)), ("transform_points", "bool"),
     ("initial_obj_pose", PoseStamped)],
    [("vertex_idx_arr", Arr("int64")), ("contact_pts", Arr(PointStamped))],
)  # fmt: skip
# Imported by his gait loop, never called there (in_hand_manipulation_msgs/srv, grasp_gaits/srv @ ddbda3c^).
GetHandIK, GetHandIKRequest, GetHandIKResponse = service(
    "GetHandIK",
    [("f_index", Arr("int64")), ("init_joint_state", JointState), ("desired_poses", Arr(Pose)),
     ("optimize_full_pose", "bool")],
    [("joint_state", JointState), ("joint_traj", JointTrajectory)],
)  # fmt: skip
RelocateObjSd, RelocateObjSdRequest, RelocateObjSdResponse = service(
    "RelocateObjSd",
    [("f_index", Arr(Int64)), ("obj_pose", PoseStamped), ("des_contact_pts", Arr(PointStamped)),
     ("contact_pts", Arr(PointStamped))],
    [("n_obj_pose", PoseStamped)],
)  # fmt: skip
GetEllipse, GetEllipseRequest, GetEllipseResponse = service(
    "GetEllipse", [("obj_pose", PoseStamped), ("f_index", Arr(Int64))], [("ellipses", Arr("string"))]
)


# ---------------- rospy ----------------
_SERVICES: dict = {}
_PARAMS: dict = {}


def _name(name: str) -> str:
    return "/" + name.lstrip("/")


class _ServiceRegistration:
    """rospy.Service: registers ``handler`` for calls through ``rospy.ServiceProxy``."""

    def __init__(self, name, service_class, handler):
        _SERVICES[_name(name)] = (service_class, handler)


class _ServiceProxy:
    def __init__(self, name, service_class):
        self.name, self.service_class = _name(name), service_class

    def __call__(self, *args, **kwds):
        return self.call(*args, **kwds)

    def call(self, *args, **kwds):
        req_cls, res_cls = self.service_class._request, self.service_class._response
        if len(args) == 1 and not kwds and isinstance(args[0], req_cls):
            request = args[0]
        else:
            request = req_cls(*args, **kwds)
        request = _transport(request, req_cls, "request")
        if SHELL_FIXES["f_index_as_int64"] and req_cls is InGraspManipulationSdRequest:
            request.f_index = [Int64(i) for i in request.f_index]
        if self.name not in _SERVICES:
            raise ServiceException(f"service {self.name} is not registered (in_grasp.bala.ros)")
        response = _SERVICES[self.name][1](request)
        if response is None:
            raise ServiceException(f"service {self.name} returned None")
        if not isinstance(response, res_cls):  # rospy accepts a tuple/list of field values or a dict
            if isinstance(response, dict):
                response = res_cls(**response)
            else:
                response = res_cls(*(response if isinstance(response, (list, tuple)) else [response]))
        return _transport(response, res_cls, "response")


class _Null:
    """No-op Publisher / Subscriber / Rate."""

    def __init__(self, *args, **kwargs):
        pass

    def publish(self, *args, **kwargs):
        pass

    def sleep(self):
        pass


def _get_param(name, default=KeyError):
    if _name(name) in _PARAMS:
        return _PARAMS[_name(name)]
    if default is KeyError:
        raise KeyError(name)
    return default


def _wait_for_service(name, timeout=None):
    if _name(name) not in _SERVICES:
        raise ServiceException(f"service {name} is not registered (in_grasp.bala.ros)")


rospy = SimpleNamespace(
    Time=Time,
    Duration=Duration,
    ServiceException=ServiceException,
    Service=_ServiceRegistration,
    ServiceProxy=_ServiceProxy,
    Publisher=_Null,
    Subscriber=_Null,
    Rate=_Null,
    init_node=lambda *a, **k: None,
    get_param=_get_param,
    set_param=lambda name, value: _PARAMS.__setitem__(_name(name), value),
    get_time=_time.time,
    is_shutdown=lambda: False,
    spin=lambda: None,
    sleep=lambda _: None,
    wait_for_service=_wait_for_service,
    loginfo=print,
    logwarn=print,
    logerr=print,
)


def reset():
    """Forget registered services and parameters."""
    _SERVICES.clear()
    _PARAMS.clear()


# ---------------- rospkg / roslib ----------------
BALA_DATA = Path(__file__).resolve().parent / "data"
# Packages his code looks up with rospkg, as they were laid out in his catkin workspace.
PACKAGES = {
    "grasp_gaits": REPO_ROOT / "grasp_gaits",
    "in_grasp_manipulation": REPO_ROOT / "in_grasp_manipulation",
    "in_hand_manipulation": REPO_ROOT / "in_hand_manipulation",
    "urlg_robots_description": BALA_DATA / "urlg_robots_description",
}


class RosPack:
    def list(self):
        return list(PACKAGES)

    def get_path(self, name):
        if name not in PACKAGES:
            raise KeyError(f"package {name} isn't available to the port (in_grasp.bala.ros.PACKAGES)")
        return str(PACKAGES[name])


roslib = SimpleNamespace(load_manifest=lambda *_: None)


# ---------------- his files ----------------
# Python 2 pickles (his gait loop's input r_*.p and output svd_r_*.p) reference genpy classes by
# module; they load into the classes above.
_PICKLED = {"Time": Time, "Duration": Duration}


class _Py2Unpickler(pickle.Unpickler):
    def find_class(self, module, name):
        if module.split(".")[0] in ("geometry_msgs", "sensor_msgs", "std_msgs", "trajectory_msgs", "genpy", "rospy"):
            cls = _PICKLED.get(name) or globals().get(name)
            if isinstance(cls, type):
                return cls
        module = {"copy_reg": "copyreg", "__builtin__": "builtins"}.get(module, module)
        if module.startswith("numpy.core"):
            module = module.replace("numpy.core", "numpy._core", 1)
        return super().find_class(module, name)


def load_py2_pickle(f):
    """``pickle.load`` for his Python 2 pickles of genpy messages."""
    return _Py2Unpickler(f, encoding="latin1").load()


# His /home/bala/object_models/<name>/google_16k: the YCB meshes under the object names his loop
# and servers use (symlinks in the cache to the YCB folders).
OBJECT_NAMES = {"banana": "011_banana", "mustard": "006_mustard_bottle", "mustard_bottle": "006_mustard_bottle",
                "soft_scrub": "021_bleach_cleanser", "sugar_box": "004_sugar_box", "pringles": "001_chips_can"}  # fmt: skip


def object_models() -> str:
    """His ``/home/bala/object_models/`` (with the trailing slash his code appends names to)."""
    from ..paths import ycb_root

    root = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "in_grasp" / "bala_object_models"
    root.mkdir(parents=True, exist_ok=True)
    for name, ycb_id in OBJECT_NAMES.items():
        link, target = root / name, ycb_root() / ycb_id
        if not link.is_symlink() and target.exists():
            link.symlink_to(target)
    return str(root) + "/"

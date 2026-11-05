"""Bala's recorded finger-gaiting runs (ICRA 2018), readable without ROS (MIGRATION.md M8).

``grasp_gaits/python/<prefix>_<object>_<i>.p`` are Python 2 pickles written by
``automated_gait_planner.py``: a list whose first entry is the start state
``[object pose, joint state, target contacts (4), current contacts (4)]``, then one
``[..., solve_time]`` entry per finger relocation or in-grasp move, and finally
``[iterations, total_time, final per-finger errors]``. Messages are ROS 1 genpy
types, which pickle as lists of field values; small stand-ins read them here.

Frames: everything is in ``palm_link``. A "contact" is the fingertip frame
origin (the tip sphere's centre in ``allegro.urdf``) placed on a vertex of the
object's YCB ``google_16k`` mesh at the object pose; FK of the recorded joints
reproduces the recorded contacts (G0).

Two recording artefacts of his loop (MIGRATION.md, port fidelity audit):

- **Targets are aliased.** The loop appended the same target list to every entry and moved
  those points in place after each in-grasp move (AGP:348-395), so every recorded entry
  holds the *final* targets. The loader restores each state's targets by carrying the
  recorded ones back with the object: ``T_k · T_final⁻¹ · recorded``. That reproduces the
  start targets his loop computed from its input file (``load_gait_input``) exactly.
- **Contacts are stale.** The contacts stored with a state are the ones his loop last read:
  at the start, then before each in-grasp move (stored from that in-grasp state on).

The inputs his loop started from are ``r_<object>_<i>.p`` (``load_gait_input``): the start
state of entry 0, and targets from entry -2 placed relative to the start object pose
(AGP:313-331).
"""

from __future__ import annotations

import pickle
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import JOINT_NAMES
from .paths import REPO_ROOT

RUNS_DIR = REPO_ROOT / "grasp_gaits" / "python"
# Gait objects -> YCB google_16k folders (pringles, YCB 001_chips_can, isn't in the workspace's set).
GAIT_OBJECTS = {
    "banana": "011_banana",
    "mustard_bottle": "006_mustard_bottle",
    "soft_scrub": "021_bleach_cleanser",
    "sugar_box": "004_sugar_box",
    "pringles": "001_chips_can",
}

_FIELDS = {
    "Header": ["seq", "stamp", "frame_id"],
    "Time": ["secs", "nsecs"],
    "Point": ["x", "y", "z"],
    "Quaternion": ["x", "y", "z", "w"],
    "Pose": ["position", "orientation"],
    "PoseStamped": ["header", "pose"],
    "PointStamped": ["header", "point"],
    "JointState": ["header", "name", "position", "velocity", "effort"],
}


class _Msg:
    _fields: list[str] = []

    def __setstate__(self, state):
        if isinstance(state, dict):
            self.__dict__.update(state)
        else:
            for k, v in zip(self._fields, state):
                setattr(self, k, v)


_STUBS = {name: type(name, (_Msg,), {"_fields": f}) for name, f in _FIELDS.items()}


class _Unpickler(pickle.Unpickler):
    def find_class(self, module, name):
        if name in _STUBS and module.split(".")[0] in ("geometry_msgs", "sensor_msgs", "std_msgs", "genpy"):
            return _STUBS[name]
        module = {"copy_reg": "copyreg", "__builtin__": "builtins"}.get(module, module)
        if module.startswith("numpy.core"):
            module = module.replace("numpy.core", "numpy._core", 1)
        return super().find_class(module, name)


def _pose(msg) -> np.ndarray:
    p, o = msg.pose.position, msg.pose.orientation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix()
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def _points(msgs) -> np.ndarray:
    return np.array([[m.point.x, m.point.y, m.point.z] for m in msgs])


def _joints(msg) -> np.ndarray:
    by_name = dict(zip(msg.name, msg.position))
    return np.array([by_name[n] for n in JOINT_NAMES])


@dataclass
class GaitState:
    object_pose: np.ndarray  # (4, 4) in palm_link
    joints: np.ndarray  # (16,)
    targets: np.ndarray  # (4, 3) desired contacts at this state, palm_link (de-aliased, see above)
    # (4, 3) contacts (nearest mesh vertex to each fingertip) as his loop last read them: at the start
    # and before each in-grasp move (stored from the in-grasp state on, not moved with the object).
    # They match this state's joints only at the start; the final errors are for the final joints.
    contacts: np.ndarray
    solve_time: float = 0.0


@dataclass
class GaitStep:
    kind: str  # "finger" (one finger relocated) or "in_grasp" (object moved)
    finger: int | None
    state: GaitState


@dataclass
class GaitRun:
    obj: str
    index: int
    start: GaitState
    steps: list[GaitStep] = field(default_factory=list)
    iterations: int = 0
    total_time: float = 0.0
    final_errors: np.ndarray | None = None  # (4,) m, target vs contact per finger

    @property
    def converged(self) -> bool:
        """The planner stopped before its iteration cap (all fingers within 1 cm)."""
        return self.iterations < 10

    @property
    def finger_order(self) -> list[int]:
        """The order fingers were relocated in, from the first iteration."""
        order = []
        for s in self.steps:
            if s.kind == "in_grasp":
                break
            order.append(s.finger)
        return order

    @property
    def ycb_id(self) -> str:
        return GAIT_OBJECTS[self.obj]


# His input files name the mustard bottle "mustard".
INPUT_NAMES = {"mustard_bottle": "mustard"}


def gait_run_path(obj: str, index: int, prefix: str = "svd_r") -> Path:
    return RUNS_DIR / f"{prefix}_{obj}_{index}.p"


def gait_input_path(obj: str, index: int) -> Path:
    return RUNS_DIR / f"r_{INPUT_NAMES.get(obj, obj)}_{index}.p"


def _load(path: Path):
    with open(path, "rb") as f:
        return _Unpickler(f, encoding="latin1").load()


def _carry(points: np.ndarray, T_from: np.ndarray, T_to: np.ndarray) -> np.ndarray:
    """Points fixed on an object that moves from ``T_from`` to ``T_to`` (palm_link)."""
    M = T_to @ np.linalg.inv(T_from)
    return points @ M[:3, :3].T + M[:3, 3]


def load_gait_input(obj: str, index: int) -> GaitState:
    """The start his loop computed from ``r_<object>_<i>.p`` (AGP:296-331): the joints, object pose
    and contacts of entry 0, and the targets of entry -2 placed relative to the start pose."""
    raw = _load(gait_input_path(obj, index))
    # His loop read entry -2, the last state before the summary. r_mustard_1.p has the summary
    # flattened into three entries (his loop would fail on it), so take the last state entry.
    desired = next(e for e in reversed(raw) if isinstance(e, list) and len(e) >= 4 and hasattr(e[0], "pose"))
    pose0 = _pose(raw[0][0])
    targets = _carry(_points(desired[2]), _pose(desired[0]), pose0)
    return GaitState(pose0, _joints(raw[0][1]), targets, _points(raw[0][3]))


def load_gait_run(obj: str, index: int, prefix: str = "svd_r") -> GaitRun:
    return parse_gait_record(_load(gait_run_path(obj, index, prefix)), obj, index)


def parse_gait_record(raw: list, obj: str, index: int) -> GaitRun:
    """His loop's record (the list it pickles), from his files or from his loop run here."""
    final_pose = _pose(raw[-2][0])

    def state(entry) -> GaitState:
        t = float(entry[4]) if len(entry) > 4 else 0.0
        pose = _pose(entry[0])
        targets = _carry(_points(entry[2]), final_pose, pose)  # de-alias (module docstring)
        return GaitState(pose, _joints(entry[1]), targets, _points(entry[3]), t)

    run = GaitRun(obj, index, state(raw[0]))
    prev = run.start
    for entry in raw[1:-1]:
        s = state(entry)
        moved = [k for k in range(4) if np.abs(s.joints[4 * k : 4 * k + 4] - prev.joints[4 * k : 4 * k + 4]).max() > 1e-9]
        object_moved = not np.allclose(s.object_pose, prev.object_pose)
        if object_moved:
            run.steps.append(GaitStep("in_grasp", None, s))
        else:
            run.steps.append(GaitStep("finger", moved[0] if moved else None, s))
        prev = s
    run.iterations, run.total_time, errors = raw[-1]
    run.final_errors = np.asarray(errors, dtype=float)
    return run


def available_gait_runs(prefix: str = "svd_r") -> list[tuple[str, int]]:
    """(object, index) of the recorded runs whose YCB mesh is available."""
    from .paths import ycb_root

    runs = []
    for obj, ycb_id in GAIT_OBJECTS.items():
        if not (ycb_root() / ycb_id / "google_16k" / "nontextured.stl").exists():
            continue
        for i in range(10):
            if gait_run_path(obj, i, prefix).exists():
                runs.append((obj, i))
    return runs

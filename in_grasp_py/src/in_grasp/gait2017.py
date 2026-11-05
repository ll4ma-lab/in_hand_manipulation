"""Bala's final committed 2017 C++ gait servers as his ROS services (MIGRATION.md M9 P2).

His servers' problems are compiled unmodified from their original sources against his 2017 stack
(``cpp/third_party/bala2017``); ``cpp/gait2017_*.cpp`` port their ROS shells line by line. The
``start_*`` functions here do what each server's ``main()`` did (read ``/obj_name``, load the hand
and object clouds) and register it under his service name in ``in_grasp.bala.ros``, where his gait
loop (``in_grasp.bala_gait``) calls it.

Inputs his servers read from his workspace:

- the hand convex-hull vertex clouds, urlg_robots_description@a3f4eff (``bala/data``);
- ``in_grasp_manipulation/urdf/allegro.urdf`` @ ddbda3c (``bala/data``);
- the object cloud ``/home/bala/object_models/<obj>/google_16k/vertices.ply``, which isn't
  available. YCB's ``google_16k/nontextured.ply`` stands in: PCL reads its vertices, as his
  vertex-only export of the same mesh would have held (his hand clouds are such MeshLab exports).
  His final relocation problem has its collision constraints switched off, and his in-grasp problems
  check only the reachable hulls (or nothing), so none of them uses it.
- the four reachable-workspace hulls ``reachable_cvx_{index,middle,ring,thumb}.ply``, which are
  lost. The sd and dpt servers' problem (``in_grasp_gait.cpp``) moves the object by the desired
  contacts' signed distances to them; gait_traj's (``in_grasp_gait_traj.cpp``) has that term
  commented out and moves the object toward ``desired_object_pose`` instead, so it doesn't read
  them. :func:`reachable_hulls` reconstructs them from his 2017 workspace meshes
  (``grasp_gaits/data/robot_models``); every in-grasp service records the recipe used.

His relocation server and the dpt and gait_traj in-grasp servers started SNOPT from one random
individual (pagmo's random seed each call); the sd server from the current joints. ``seed`` makes a
server's calls reproducible: call k uses the k-th 32-bit draw from ``seed``.
"""

from __future__ import annotations

import importlib
import os
import random
from pathlib import Path

import numpy as np

from .bala import ros
from .paths import REPO_ROOT, snopt_library

HAND_MESHES = ros.BALA_DATA / "urlg_robots_description" / "meshes" / "allegro" / "convex_hull" / "vertices"
URDF = ros.BALA_DATA / "in_grasp_manipulation" / "urdf" / "allegro.urdf"
WORKSPACES = REPO_ROOT / "grasp_gaits" / "data" / "robot_models"  # his 2017 finger workspace meshes
FINGERS = ("index", "middle", "ring", "thumb")
IN_GRASP_SERVERS = ("sd", "dpt", "gait_traj")

# Reconstructions of his reachable_cvx_<finger>.ply. Two hulls of his survive, in
# grasp_gaits/data/robot_models (2017-08-28): cvx_index.ply is exactly the convex hull of
# poisson_index.ply, and cvx_thumb.ply is the convex hull of voxel_thumb.ply scaled by 0.9 about
# the palm origin.
#   "poisson":   hull(poisson_<finger>), the convex versions of the workspaces his Python in-grasp
#                server used (cvx_index, poisson_middle/ring/thumb); index = his cvx_index (default)
#   "voxel_0.9": 0.9 hull(voxel_<finger>), his cvx_thumb recipe; thumb = his cvx_thumb
#   "surviving": his cvx_index and cvx_thumb, hull(poisson_<finger>) for middle and ring
HULL_RECIPES = ("poisson", "voxel_0.9", "surviving")


def _hull_vertices(points: np.ndarray) -> np.ndarray:
    from scipy.spatial import ConvexHull

    return points[ConvexHull(points).vertices]


def _workspace_points(name: str) -> np.ndarray:
    import trimesh

    return np.asarray(trimesh.load(WORKSPACES / name, process=False).vertices, dtype=float)


def _write_vertex_ply(path: Path, points: np.ndarray) -> None:
    lines = ["ply", "format ascii 1.0", f"element vertex {len(points)}", "property float x", "property float y",
             "property float z", "end_header"] + [f"{x!r} {y!r} {z!r}" for x, y, z in points.tolist()]  # fmt: skip
    path.write_text("\n".join(lines) + "\n")


def reachable_hulls(recipe: str = "poisson") -> list[str]:
    """Reconstructed ``reachable_cvx_{index,middle,ring,thumb}.ply`` (vertex clouds, palm frame)."""
    if recipe not in HULL_RECIPES:
        raise ValueError(f"unknown hull recipe {recipe!r}; expected one of {HULL_RECIPES}")
    out = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "in_grasp" / "bala_reachable" / recipe
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for f in FINGERS:
        path = out / f"reachable_cvx_{f}.ply"
        if not path.exists():
            if recipe == "surviving" and f in ("index", "thumb"):
                points = _workspace_points(f"cvx_{f}.ply")
            elif recipe == "voxel_0.9":
                points = 0.9 * _hull_vertices(_workspace_points(f"voxel_{f}.ply"))
            else:
                points = _hull_vertices(_workspace_points(f"poisson_{f}.ply"))
            _write_vertex_ply(path, points)
        paths.append(str(path))
    return paths


def load_server(name: str):
    """The extension module of one server (``relocation``, ``in_grasp_sd``, ``in_grasp_dpt``,
    ``in_grasp_gait_traj``)."""
    try:
        return importlib.import_module(f"in_grasp._gait2017_{name}")
    except ImportError as e:
        raise ImportError(
            f"in_grasp._gait2017_{name} is not built (needs PCL and pagmo_plugins_nonfree); install the "
            "package with `pip install --no-build-isolation -e in_grasp_py` in the ihm env"
        ) from e


def available() -> bool:
    try:
        load_server("relocation")
    except ImportError:
        return False
    return snopt_library() is not None


def object_cloud(obj_name: str) -> str:
    """His ``/home/bala/object_models/<obj_name>/google_16k/vertices.ply`` (see the module docstring)."""
    return ros.object_models() + obj_name + "/google_16k/nontextured.ply"


def _seeds(seed: int | None):
    rng = None if seed is None else random.Random(seed)
    while True:
        yield None if rng is None else rng.getrandbits(32)


def _snopt() -> str:
    lib = snopt_library()
    if lib is None:
        raise RuntimeError("SNOPT library not found (his servers used SNOPT; see scripts/build_snopt.sh)")
    return lib


class RelocationService:
    """finger_gaiting_sd_server: regrasp_planner/relocate_finger (grasp_gaits/RelocateFingerKin)."""

    def __init__(self, obj_name: str, seed: int | None = None):
        m = load_server("relocation")
        self._m = m
        self.server = m.RelocationServer(str(URDF), str(HAND_MESHES), object_cloud(obj_name), _snopt())
        self._seeds = _seeds(seed)
        self.results = []  # the solver's result for each call (his server printed cost and constraints)

    def request(self, req) -> object:
        r = self._m.RelocationRequest()
        p, o = req.obj_pose.pose.position, req.obj_pose.pose.orientation
        r.obj_pose = [p.x, p.y, p.z, o.x, o.y, o.z, o.w]
        r.contact_pts = [[c.point.x, c.point.y, c.point.z] for c in req.contact_pts]
        r.f_idx = req.f_idx
        d = req.des_contact_pt.point
        r.des_contact_pt = [d.x, d.y, d.z]
        r.js = list(req.js.position)
        return r

    def __call__(self, req):
        result = self.server.plan(self.request(req), next(self._seeds))
        self.results.append(result)
        js = ros.JointState()
        js.name = [f"{f}_joint_{j}" for f in ("index", "middle", "ring", "thumb") for j in range(4)]
        js.position = list(result.n_js)
        return ros.RelocateFingerKinResponse(n_js=js)  # his server set only n_js


def start_relocation_server(seed: int | None = None) -> RelocationService:
    """finger_gaiting_sd_server's main()."""
    service = RelocationService(ros.rospy.get_param("/obj_name"), seed)
    ros.rospy.Service("regrasp_planner/relocate_finger", ros.RelocateFingerKin, service)
    return service


def _pose(msg) -> list[float]:
    p, o = msg.pose.position, msg.pose.orientation
    return [p.x, p.y, p.z, o.x, o.y, o.z, o.w]


class InGraspService:
    """in_grasp_{sd,dpt,gait_traj}_server: in_hand/primitive/in_grasp_manipulation
    (in_grasp_manipulation/InGraspManipulationSd).

    ``fixes`` (``c_tol_size``, ``f_dof``; off by default) are the toggles for his shells' defects
    (``gait2017_in_grasp.hpp``): as committed, his sd and dpt servers fail in pagmo's ``set_c_tol``.
    """

    def __init__(self, server: str, obj_name: str, hulls: str = "poisson", seed: int | None = None,
                 fixes: dict | None = None):  # fmt: skip
        if server not in IN_GRASP_SERVERS:
            raise ValueError(f"unknown in-grasp server {server!r}; expected one of {IN_GRASP_SERVERS}")
        m = load_server(f"in_grasp_{server}")
        self._m, self.server_name, self.hulls = m, server, hulls
        # His sd and gait_traj servers loaded the banana's cloud whatever the object; dpt read /obj_name.
        cloud = object_cloud(obj_name if server == "dpt" else "banana")
        self.server = m.InGraspServer(str(URDF), str(HAND_MESHES), reachable_hulls(hulls), cloud, _snopt())
        self.fixes = m.ShellFixes(**(fixes or {}))
        self._seeds = _seeds(seed)
        self.results = []

    def request(self, req) -> object:
        r = self._m.InGraspRequest()
        r.init_joints = list(req.init_joints.position)
        r.object_pose = _pose(req.object_pose)
        r.des_contact_pts = [[c.point.x, c.point.y, c.point.z] for c in req.des_contact_pts]
        r.f_index = [int(getattr(i, "data", i)) for i in req.f_index]
        r.T = req.T
        r.weights = list(req.weights)
        r.desired_object_pose = _pose(req.desired_object_pose)
        return r

    def __call__(self, req):
        result = self.server.plan(self.request(req), next(self._seeds), self.fixes)
        self.results.append(result)
        names = [f"{f}_joint_{j}" for f in FINGERS for j in range(4)]
        js = ros.JointState()
        js.name, js.position = names, list(result.n_js)
        pose = ros.PoseStamped()
        p, o = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z, o.x, o.y, o.z, o.w = result.n_obj_pose
        traj = ros.JointTrajectory()
        traj.joint_names = names
        traj.points = [ros.JointTrajectoryPoint(positions=list(q)) for q in result.joint_traj]
        return ros.InGraspManipulationSdResponse(n_js=js, n_obj_pose=pose, joint_traj=traj)


def start_in_grasp_server(server: str, hulls: str = "poisson", seed: int | None = None,
                          fixes: dict | None = None) -> InGraspService:  # fmt: skip
    """in_grasp_<server>_server's main()."""
    service = InGraspService(server, ros.rospy.get_param("/obj_name"), hulls, seed, fixes)
    ros.rospy.Service("in_hand/primitive/in_grasp_manipulation", ros.InGraspManipulationSd, service)
    return service

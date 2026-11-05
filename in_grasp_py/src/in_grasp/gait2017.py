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
  His final relocation problem has its collision constraints switched off, so it doesn't use it.

His relocation server started SNOPT from one random individual (pagmo's random seed each call).
``seed`` makes a server's calls reproducible: call k uses the k-th 32-bit draw from ``seed``.
"""

from __future__ import annotations

import importlib
import random

from .bala import ros
from .paths import snopt_library

HAND_MESHES = ros.BALA_DATA / "urlg_robots_description" / "meshes" / "allegro" / "convex_hull" / "vertices"
URDF = ros.BALA_DATA / "in_grasp_manipulation" / "urdf" / "allegro.urdf"


def load_server(name: str):
    """The extension module of one server (``relocation``)."""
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

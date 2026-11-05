"""Runs Bala's ICRA 2018 gait loop with his servers, without ROS (MIGRATION.md M9).

``in_grasp.bala`` holds his Python code on Python 3. This shell does what his launch files and
terminals did: it starts his servers as their ``__main__`` blocks did, registers them under their
service names (``in_grasp.bala.ros``), and runs his ``get_gait_plan`` on one of his input files
``grasp_gaits/python/r_<object>_<i>.p``. His loop writes its record, ``<prefix>_<object>_<i>.p``,
into ``out_dir``; :func:`load_record` reads it like his recorded runs (targets de-aliased).

Servers: ``"python"`` are his committed Python servers. As committed they can't answer his loop
(``RelocateFingerKin`` gets 3 of 4 response fields; the in-grasp server reads ``f_index[i].data``
and fails on ``linear_finger_poses`` at T = 10); ``in_grasp.bala.ros.SHELL_FIXES`` documents the
toggles that get the first two past. ``"cpp"`` (relocation) and ``"cpp_sd"``, ``"cpp_dpt"``,
``"cpp_gait_traj"`` (in-grasp) are his final committed C++ servers (``in_grasp.gait2017``); his
recorded relocations came from the first. Of the in-grasp servers only gait_traj runs as committed.
"""

from __future__ import annotations

import contextlib
import os
from pathlib import Path

from .bala import ros
from .gait_data import GAIT_OBJECTS, INPUT_NAMES, RUNS_DIR, GaitRun, gait_input_path, parse_gait_record

# His object names (input files, /obj_name) for the gait objects.
HIS_NAMES = {obj: INPUT_NAMES.get(obj, obj) for obj in GAIT_OBJECTS}
# His runs relocated fingers in this order (his loop's P; the sugar_box runs used the commented line).
FINGER_ORDER = {"sugar_box": [3, 2, 1, 0]}


def start_contact_server(obj: str) -> None:
    """hand_contact_point_server.py's __main__."""
    from .bala.in_hand_manipulation import hand_contact_point_server as hc

    ros.rospy.set_param("/obj_name", HIS_NAMES[obj])
    obj_mesh = ros.object_models() + HIS_NAMES[obj] + "/google_16k/nontextured.stl"
    ros.rospy.Service("in_hand_manipulation/get_hand_contacts", ros.GetHandContact,
                      hc.handContactServer(obj_mesh).call)  # fmt: skip


def start_python_relocation_server() -> None:
    """relocate_finger_kinematic_server.py's __main__ (its relocateOpt reads the module-global obj_mesh)."""
    from .bala.grasp_gaits import relocate_finger_kinematic_server as rfk
    from .bala.ll4ma_kdl.kdl_allegro_model import allegroKinematics

    rfk.obj_mesh = str(ros.PACKAGES["grasp_gaits"] / "data" / "object_models" / "banana_bin.stl")
    server = rfk.relocateServer(rfk.obj_mesh, allegroKinematics(fingers=[0, 1, 2, 3]))
    ros.rospy.Service("regrasp_planner/relocate_finger", ros.RelocateFingerKin, server.optimize)


def start_python_in_grasp_server() -> None:
    """in_grasp_sd_server.py's main()."""
    from .bala.grasp_gaits import grasp_class
    from .bala.in_grasp_manipulation import in_grasp_sd_server as igs

    g = ros.PACKAGES["grasp_gaits"]
    robot_meshes = [str(g / "data" / "robot_models" / f"{m}.ply")
                    for m in ("cvx_index", "poisson_middle", "poisson_ring", "poisson_thumb")]  # fmt: skip
    grasp_g = grasp_class.grasp([0, 1, 2, 3], robot_meshes, str(g / "data" / "object_models" / "banana.stl"))
    planner = igs.inGraspPlanner(grasp_g.finger_meshes, grasp_g.obj_mesh)
    ros.rospy.Service("in_hand/primitive/in_grasp_manipulation", ros.InGraspManipulationSd, planner.call)


def start_cpp_relocation_server(seed: int | None = None) -> None:
    """finger_gaiting_sd_server's main() (in_grasp.gait2017)."""
    from . import gait2017

    gait2017.start_relocation_server(seed)


def _cpp_in_grasp(server: str):
    def start(hulls: str = "poisson", seed: int | None = None, fixes: dict | None = None) -> None:
        f"""in_grasp_{server}_server's main() (in_grasp.gait2017)."""
        from . import gait2017

        gait2017.start_in_grasp_server(server, hulls, seed, fixes)

    return start


RELOCATION_SERVERS = {"python": start_python_relocation_server, "cpp": start_cpp_relocation_server}
IN_GRASP_SERVERS = {"python": start_python_in_grasp_server, "cpp_sd": _cpp_in_grasp("sd"),
                    "cpp_dpt": _cpp_in_grasp("dpt"), "cpp_gait_traj": _cpp_in_grasp("gait_traj")}  # fmt: skip


@contextlib.contextmanager
def _cwd(path: Path):
    old = Path.cwd()
    os.chdir(path)
    try:
        yield
    finally:
        os.chdir(old)


def run_his_loop(
    obj: str,
    index: int,
    out_dir: Path,
    relocation: str = "python",
    in_grasp: str = "python",
    prefix: str = "port",
    shell_fixes: dict | None = None,
    relocation_options: dict | None = None,
    in_grasp_options: dict | None = None,
) -> Path:
    """His ``get_gait_plan`` on ``r_<object>_<index>.p`` with the chosen servers; returns its record.
    ``*_options`` go to the server starters (C++ servers: ``seed``; in-grasp also ``hulls``, ``fixes``)."""
    from .bala.grasp_gaits import automated_gait_planner as agp

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    old_fixes = dict(ros.SHELL_FIXES)
    ros.SHELL_FIXES.update(shell_fixes or {})
    ros.reset()
    try:
        with _cwd(out_dir):  # his loop writes its record here; SNOPT its print files
            start_contact_server(obj)
            RELOCATION_SERVERS[relocation](**(relocation_options or {}))
            IN_GRASP_SERVERS[in_grasp](**(in_grasp_options or {}))
            agp.get_gait_plan(HIS_NAMES[obj], str(gait_input_path(obj, index)), prefix, index,
                              P=FINGER_ORDER.get(obj, [0, 1, 2, 3]))  # fmt: skip
    finally:
        ros.SHELL_FIXES.clear()
        ros.SHELL_FIXES.update(old_fixes)
    return out_dir / f"{prefix}_{HIS_NAMES[obj]}_{index}.p"


def plan_his_run(obj: str, index: int, relocation: str = "cpp", in_grasp: str = "cpp_gait_traj", **kwargs) -> GaitRun:
    """His loop on a recorded run's start, in a temporary directory; its record (``run_his_loop``'s
    keyword arguments pass through). His servers keep process-global state, so callers that stay
    alive (the viewer) run this in a fresh process."""
    import tempfile

    with tempfile.TemporaryDirectory() as out:
        return load_record(run_his_loop(obj, index, Path(out), relocation, in_grasp, **kwargs), obj, index)


def load_record(path: Path, obj: str, index: int) -> GaitRun:
    """A record written by his loop here, read like his recorded runs."""
    import pickle

    with open(path, "rb") as f:
        return parse_gait_record(pickle.load(f), obj, index)


__all__ = ["run_his_loop", "plan_his_run", "load_record", "RUNS_DIR"]

"""Provenance of the vendored copies of Bala's code (MIGRATION.md M9 P1, P2).

Every vendored file is its original at a pinned revision (``2to3``-converted for his Python 2 files)
plus the changes recorded in a committed patch, a unified diff regenerated from the edited copy:
``patches/<file>.patch`` for the Python copies in this package, and
``cpp/third_party/bala2017/patches/<file>.patch`` for his 2017 C++ dependencies. ``check()``
(``tests/test_bala_port.py``) recomputes each diff from the original source and fails if a copy
contains any change its patch doesn't show.

    python -m in_grasp.bala.vendor init FILE...   # write 2to3(original) as the starting copy
    python -m in_grasp.bala.vendor update         # regenerate every patch from the edited copies
    python -m in_grasp.bala.vendor check          # every copy matches 2to3(original) + its patch

Sources outside this repo are read from the user's clones in ``$BALA_DEPS``
(default ``~/pkgs/bala_deps``); entries whose clone is missing are skipped by ``check``.
"""

from __future__ import annotations

import difflib
import os
import subprocess
import sys
import warnings
from pathlib import Path

from ..paths import REPO_ROOT

HERE = Path(__file__).resolve().parent
CPP = REPO_ROOT / "in_grasp_py" / "cpp" / "third_party" / "bala2017"
DEPS = Path(os.environ.get("BALA_DEPS", Path.home() / "pkgs" / "bala_deps"))
REPOS = {"repo": REPO_ROOT, "ll4ma_kdl": DEPS / "ll4ma_kdl", "hrl-kdl": DEPS / "hrl-kdl",
         "ll4ma_opt_utils": DEPS / "ll4ma_opt_utils", "ll4ma_collision_wrapper": DEPS / "ll4ma_collision_wrapper",
         "libccd": DEPS / "libccd"}  # fmt: skip

# (repo, revision, source path, copy relative to this package). Revisions: ddbda3c is the commit
# that added his recorded runs (his files are unchanged since, except where noted in
# PROVENANCE.md); ll4ma_kdl@02a3440 is its Python model current until 2018-03; hrl-kdl@d2f3bd1 is
# pykdl_utils current until 2018-04.
MANIFEST = [
    ("repo", "ddbda3c", "grasp_gaits/python/automated_gait_planner.py", "grasp_gaits/automated_gait_planner.py"),
    ("repo", "ddbda3c", "grasp_gaits/python/relocate_finger_kinematic_server.py",
     "grasp_gaits/relocate_finger_kinematic_server.py"),
    ("repo", "ddbda3c", "grasp_gaits/python/frames.py", "grasp_gaits/frames.py"),
    ("repo", "ddbda3c", "grasp_gaits/python/grasp_class.py", "grasp_gaits/grasp_class.py"),
    ("repo", "ddbda3c", "grasp_gaits/python/splocs.py", "grasp_gaits/splocs.py"),
    ("repo", "ddbda3c", "grasp_gaits/python/util.py", "grasp_gaits/util.py"),
    ("repo", "ddbda3c", "in_hand_manipulation/scripts/hand_contact_point_server.py",
     "in_hand_manipulation/hand_contact_point_server.py"),
    ("repo", "ddbda3c", "in_grasp_manipulation/python/in_grasp_sd_server.py",
     "in_grasp_manipulation/in_grasp_sd_server.py"),
    ("repo", "ddbda3c", "in_grasp_manipulation/python/cost_relaxed_rigid_gait.py",
     "in_grasp_manipulation/cost_relaxed_rigid_gait.py"),
    ("repo", "ddbda3c", "in_grasp_manipulation/python/traj_opt.py", "in_grasp_manipulation/traj_opt.py"),
    ("repo", "ddbda3c", "in_grasp_manipulation/python/pyOpt_wrapper_manipulator.py",
     "in_grasp_manipulation/pyOpt_wrapper_manipulator.py"),
    ("repo", "ddbda3c", "in_grasp_manipulation/python/manipulator_opt_functions_time_parsing.py",
     "in_grasp_manipulation/manipulator_opt_functions_time_parsing.py"),
    ("repo", "ddbda3c", "in_grasp_manipulation/python/kdl_allegro_model.py",
     "in_grasp_manipulation/kdl_allegro_model.py"),
    ("repo", "ddbda3c", "in_grasp_manipulation/python/handModel.py", "in_grasp_manipulation/handModel.py"),
    ("ll4ma_kdl", "02a3440", "scripts/kdl_allegro_model.py", "ll4ma_kdl/kdl_allegro_model.py"),
    ("ll4ma_kdl", "02a3440", "scripts/handModel.py", "ll4ma_kdl/handModel.py"),
    ("hrl-kdl", "d2f3bd1", "pykdl_utils/src/pykdl_utils/kdl_kinematics.py", "pykdl_utils/kdl_kinematics.py"),
    ("hrl-kdl", "d2f3bd1", "pykdl_utils/src/pykdl_utils/kdl_parser.py", "pykdl_utils/kdl_parser.py"),
    ("hrl-kdl", "d2f3bd1", "hrl_geom/src/hrl_geom/transformations.py", "hrl_geom/transformations.py"),
    ("hrl-kdl", "d2f3bd1", "hrl_geom/src/hrl_geom/pose_converter.py", "hrl_geom/pose_converter.py"),
]  # fmt: skip
# His 2017 C++ dependencies (destinations under cpp/third_party/bala2017). optimization_pkg =
# ll4ma_opt_utils@4936713, the last revision with the wrappers his servers include; pcl_mesh_tools =
# ll4ma_collision_wrapper@9e52e83, the first revision with the checker API his final sources call;
# robot_kdl = ll4ma_kdl@990f089, current at his relocation sources' last commit (has getFKEigen).
_O, _C, _K = "include/optimization_pkg", "include/pcl_mesh_tools", "include/ll4ma_kdl/manipulator_kdl"
MANIFEST += [
    ("ll4ma_opt_utils", "4936713", f"{_O}/{f}", f"cpp:{_O}/{f}")
    for f in ("debug.h", "problems/opt_problem.hpp", "problems/opt_problem_full.hpp",
              "pagmo_opt/problems/trajectory_optimization.hpp", "pagmo_opt/problems/trajectory_optimization_full.hpp",
              "wrapper/pagmo_wrapper_full.hpp")
] + [
    ("ll4ma_collision_wrapper", "9e52e83", f, f"cpp:{f}")
    for f in (f"{_C}/debug.h", f"{_C}/collision_checker/convex_collision_checker.h",
              f"{_C}/collision_checker/collision_obj_template.h", f"{_C}/pcl_add/pcl_eigen_conversion.h",
              f"{_C}/pcl_add/convexdecomp.hpp", f"{_C}/pcl_add/sphere_sampling.hpp",
              "src/collision_checker/convex_collision_checker.cpp", "src/pcl_add/pcl_eigen_conversion.cpp",
              "src/pcl_add/convexdecomp.cpp", "src/pcl_add/sphere_sampling.cpp")
] + [
    ("ll4ma_kdl", "990f089", f, f"cpp:{f}")
    for f in ("include/ll4ma_kdl/debug.h", f"{_K}/robot_kdl.h", "src/manipulator_kdl/robot_kdl.cpp")
] + [
    # libccd master as his install script cloned it (2017-12-26; last commit 2017-11-14), built single
    # precision (its default) as a static library; his ~/local/include/ccd also held the internal
    # simplex.h his checker includes.
    ("libccd", "5677d38", f"src/{f}", f"cpp:libccd/src/{f}")
    for f in ("ccd.c", "mpr.c", "polytope.c", "support.c", "vec3.c", "alloc.h", "dbg.h", "list.h", "polytope.h",
              "simplex.h", "support.h", "ccd/ccd.h", "ccd/compiler.h", "ccd/ccd_export.h", "ccd/quat.h", "ccd/vec3.h",
              "ccd/config.h.cmake.in")
] + [("libccd", "5677d38", "src/simplex.h", "cpp:include/ccd/simplex.h")]  # fmt: skip


def original(repo: str, rev: str, path: str) -> str:
    return subprocess.run(["git", "-C", str(REPOS[repo]), "show", f"{rev}:{path}"], check=True,
                          capture_output=True, text=True).stdout  # fmt: skip


def to_py3(source: str, name: str) -> str:
    """lib2to3 with its default fixers. Implicit relative imports are left alone (the fixer can't
    see sibling files for a source string); making them package-relative is part of each patch."""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", PendingDeprecationWarning)
        warnings.simplefilter("ignore", DeprecationWarning)
        from lib2to3 import refactor

    tool = refactor.RefactoringTool(refactor.get_fixers_from_package("lib2to3.fixes"))
    if not source.endswith("\n"):
        source += "\n"
    return str(tool.refactor_string(source, name))


def baseline(entry) -> str:
    repo, rev, path, dest = entry
    source = original(repo, rev, path)
    return to_py3(source, path) if path.endswith(".py") else source


def copy_path(entry) -> Path:
    dest = entry[3]
    return CPP / dest[4:] if dest.startswith("cpp:") else HERE / dest


def diff(entry) -> str:
    repo, rev, path, dest = entry
    copy = copy_path(entry).read_text()
    lines = difflib.unified_diff(baseline(entry).splitlines(keepends=True), copy.splitlines(keepends=True),
                                 fromfile=f"a/{repo}@{rev}/{path}" + (" (2to3)" if path.endswith(".py") else ""),
                                 tofile=f"b/{dest.removeprefix('cpp:')}")  # fmt: skip
    return "".join(lines)


def patch_path(entry) -> Path:
    dest = entry[3]
    return CPP / "patches" / (dest[4:] + ".patch") if dest.startswith("cpp:") else HERE / "patches" / (dest + ".patch")


def available(entry) -> bool:
    return (REPOS[entry[0]] / ".git").exists()


def check() -> list[str]:
    """Copies whose differences from 2to3(original) aren't exactly their committed patch."""
    bad = []
    for entry in MANIFEST:
        if not available(entry):
            continue
        p = patch_path(entry)
        if not copy_path(entry).exists() or not p.exists() or diff(entry) != p.read_text():
            bad.append(entry[3])
    return bad


def main(argv: list[str]) -> int:
    cmd, args = argv[0], argv[1:]
    by_dest = {e[3]: e for e in MANIFEST}
    if cmd == "init":
        for dest in args:
            out = copy_path(by_dest[dest])
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(baseline(by_dest[dest]))
            print("wrote", out)
    elif cmd == "update":
        for entry in MANIFEST:
            if available(entry) and copy_path(entry).exists():
                p = patch_path(entry)
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(diff(entry))
        print("patches updated")
    elif cmd == "check":
        bad = check()
        print("\n".join(bad) if bad else "all copies match 2to3(original) + patch")
        return 1 if bad else 0
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

"""Provenance of the vendored copies of Bala's Python 2 code (MIGRATION.md M9 P1).

Every file in this package that comes from his code is ``2to3(original at its pinned revision)``
plus the changes recorded in ``patches/<file>.patch``, a unified diff that is regenerated from the
edited copy and committed. ``check()`` (``tests/test_bala_provenance.py``) recomputes each diff from
the original source and fails if a copy contains any change its patch doesn't show.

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
PATCHES = HERE / "patches"
DEPS = Path(os.environ.get("BALA_DEPS", Path.home() / "pkgs" / "bala_deps"))
REPOS = {"repo": REPO_ROOT, "ll4ma_kdl": DEPS / "ll4ma_kdl", "hrl-kdl": DEPS / "hrl-kdl"}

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
    return to_py3(original(repo, rev, path), path)


def diff(entry) -> str:
    repo, rev, path, dest = entry
    copy = (HERE / dest).read_text()
    lines = difflib.unified_diff(baseline(entry).splitlines(keepends=True), copy.splitlines(keepends=True),
                                 fromfile=f"a/{repo}@{rev}/{path} (2to3)", tofile=f"b/{dest}")  # fmt: skip
    return "".join(lines)


def patch_path(entry) -> Path:
    return PATCHES / (entry[3] + ".patch")


def available(entry) -> bool:
    return (REPOS[entry[0]] / ".git").exists()


def check() -> list[str]:
    """Copies whose differences from 2to3(original) aren't exactly their committed patch."""
    bad = []
    for entry in MANIFEST:
        if not available(entry):
            continue
        p = patch_path(entry)
        if not (HERE / entry[3]).exists() or not p.exists() or diff(entry) != p.read_text():
            bad.append(entry[3])
    return bad


def main(argv: list[str]) -> int:
    cmd, args = argv[0], argv[1:]
    by_dest = {e[3]: e for e in MANIFEST}
    if cmd == "init":
        for dest in args:
            out = HERE / dest
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(baseline(by_dest[dest]))
            print("wrote", out)
    elif cmd == "update":
        for entry in MANIFEST:
            if available(entry) and (HERE / entry[3]).exists():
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

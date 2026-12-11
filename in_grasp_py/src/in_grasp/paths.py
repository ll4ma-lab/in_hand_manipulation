"""Filesystem locations used by in_grasp.

The package lives inside the in_hand_manipulation repo and reads the planner's
URDF and benchmark data from it. Override with environment variables when
running from elsewhere.
"""

from __future__ import annotations

import os
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent
ASSET_ROOT = PACKAGE_ROOT / "assets"

# in_grasp_py/src/in_grasp/paths.py -> repo root is three levels above src/
REPO_ROOT = Path(os.environ.get("IN_GRASP_REPO_ROOT", PACKAGE_ROOT.parents[2])).resolve()

IN_GRASP_PKG = REPO_ROOT / "in_grasp_manipulation"
# Bala's Allegro V4 (his benchmark's hand; hand.ALLEGRO_V4_BALA)
PLANNER_URDF = IN_GRASP_PKG / "urdf" / "allegro.urdf"
# The pipeline's hand: the lab's Allegro V5 (hand.ALLEGRO_V5; made by scripts/make_allegro_v5.py)
ALLEGRO_V5_URDF = ASSET_ROOT / "allegro_v5" / "allegro_v5_right_b.urdf"
DATA_ROOT = IN_GRASP_PKG / "data"

# YCB google_16k meshes. Without IN_GRASP_YCB_ROOT, the first existing
# gepetto_solvers checkout among these is used: one next to this repo
# (grasping_stack/gepetto_solvers) or the gepetto_project one beside
# grasping_stack (~/git_repos/gepetto_project/gepetto_solvers).
_YCB_SUBPATH = "gepetto_solvers/python/gepetto_solvers/core/objects/ycb/ycb_data/google_16k"
YCB_CANDIDATES = (
    REPO_ROOT.parent / _YCB_SUBPATH,
    REPO_ROOT.parent.parent / "gepetto_project" / _YCB_SUBPATH,
)


def ycb_root() -> Path:
    env = os.environ.get("IN_GRASP_YCB_ROOT")
    if env:
        return Path(env).expanduser()
    for candidate in YCB_CANDIDATES:
        if candidate.is_dir():
            return candidate
    return YCB_CANDIDATES[0]


# SNOPT's C API for pagmo_plugins_nonfree, as scripts/build_snopt.sh installs it (outside the repo;
# SNOPT is licensed). Set IN_GRASP_SNOPT_LIB to use another.
_DEFAULT_SNOPT_LIB = Path.home() / ".local/opt/snopt7/lib/libsnopt7_c_ppnf.so"


def lightning_root() -> Path:
    """The Lightning Grasp checkout (``$LIGHTNING_GRASP_ROOT``; default: next to this repo)."""
    return Path(os.environ.get("LIGHTNING_GRASP_ROOT", REPO_ROOT.parent / "lightning-grasp"))


def lightning_python() -> Path:
    """Lightning Grasp's interpreter (``$LIGHTNING_GRASP_PYTHON``; default: its ``.venv``)."""
    return Path(os.environ.get("LIGHTNING_GRASP_PYTHON", lightning_root() / ".venv/bin/python"))


def cache_root() -> Path:
    """Generated data (grasps, object extents): ``$IN_GRASP_CACHE``, default ``~/.cache/in_grasp``."""
    return Path(os.environ.get("IN_GRASP_CACHE", Path.home() / ".cache/in_grasp"))


def snopt_library() -> str | None:
    if "IN_GRASP_SNOPT_LIB" in os.environ:
        return os.environ["IN_GRASP_SNOPT_LIB"]
    return str(_DEFAULT_SNOPT_LIB) if _DEFAULT_SNOPT_LIB.is_file() else None

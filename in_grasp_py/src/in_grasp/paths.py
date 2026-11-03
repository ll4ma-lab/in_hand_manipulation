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
PLANNER_URDF = IN_GRASP_PKG / "urdf" / "allegro.urdf"
DATA_ROOT = IN_GRASP_PKG / "data"

# YCB google_16k meshes. Default points at the copy in this workspace's
# gepetto_solvers checkout; set IN_GRASP_YCB_ROOT to use another.
_DEFAULT_YCB = (
    REPO_ROOT.parent
    / "gepetto_solvers/python/gepetto_solvers/core/objects/ycb/ycb_data/google_16k"
)


def ycb_root() -> Path:
    return Path(os.environ.get("IN_GRASP_YCB_ROOT", _DEFAULT_YCB))


# SNOPT's C API for pagmo_plugins_nonfree, as scripts/build_snopt.sh installs it (outside the repo;
# SNOPT is licensed). Set IN_GRASP_SNOPT_LIB to use another.
_DEFAULT_SNOPT_LIB = Path.home() / ".local/opt/snopt7/lib/libsnopt7_c_ppnf.so"


def snopt_library() -> str | None:
    if "IN_GRASP_SNOPT_LIB" in os.environ:
        return os.environ["IN_GRASP_SNOPT_LIB"]
    return str(_DEFAULT_SNOPT_LIB) if _DEFAULT_SNOPT_LIB.is_file() else None

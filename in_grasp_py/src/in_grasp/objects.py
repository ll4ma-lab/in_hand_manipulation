"""Benchmark object meshes (YCB google_16k) and where they sit in Bala's object frame.

Bala's object frame has no geometry behind it: its position is the thumb tip plus a fixed offset
measured from an ArUco marker, its orientation is the palm's. ``fit_objects`` fits the YCB mesh's
pose in that frame for each grasp (contacting fingertips on the surface, no hand penetration);
the results are in ``object_placements.json``. Planning never uses the meshes.
"""

from __future__ import annotations

import json
import warnings
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh

from .kinematics import pose6_to_matrix
from .paths import PACKAGE_ROOT, ycb_root

YCB_MESHES = {
    "Apple": "013_apple",
    "Banana": "011_banana",
    "Jello": "009_gelatin_box",
    "Lego": "073-a_lego_duplo",
    "Fork": "030_fork",
    "Orange": "017_orange",
    "Plane": "072-a_toy_airplane",
    "Screwdriver": "044_flat_screwdriver",
    "Spatula": "033_spatula",
    "Tuna": "007_tuna_fish_can",
}

PLACEMENTS_FILE = PACKAGE_ROOT / "object_placements.json"


def base_name(name: str) -> str:
    """'Jello-2f' -> 'Jello' (two-finger variants share the mesh)."""
    return name.split("-")[0]


def mesh_file(name: str, textured: bool = True) -> Path | None:
    ycb_id = YCB_MESHES.get(base_name(name))
    if ycb_id is None:
        return None
    folder = ycb_root() / ycb_id / "google_16k"
    for f in ("textured.obj", "nontextured.stl") if textured else ("nontextured.stl",):
        if (folder / f).exists():
            return folder / f
    return None


@lru_cache(maxsize=None)
def load_object_mesh(name: str, textured: bool = True) -> trimesh.Trimesh | None:
    """The YCB mesh in its own frame, or None if unavailable."""
    path = mesh_file(name, textured)
    return None if path is None else trimesh.load(path, force="mesh")


@lru_cache(maxsize=1)
def placements() -> list[dict]:
    """All fitted placements in object_placements.json."""
    if not PLACEMENTS_FILE.exists():
        return []
    with open(PLACEMENTS_FILE) as f:
        return json.load(f)["placements"]


def placement_entry(name: str, grasp: np.ndarray) -> dict | None:
    """The fitted placement for this object and grasp (matched by its joint angles)."""
    for p in placements():
        if p["object"] == name and np.allclose(p["grasp_joints"], grasp, atol=1e-3):
            return p
    return None


def mesh_placement(name: str, grasp: np.ndarray) -> np.ndarray:
    """Pose of the YCB mesh in the object frame for this grasp.

    Falls back to centring the mesh's bounding box on the frame (often wrong for long objects)."""
    entry = placement_entry(name, grasp)
    if entry is not None:
        return pose6_to_matrix(entry["mesh_pose"])
    warnings.warn(f"no fitted placement for {name} with this grasp; centring the mesh on the object frame")
    mesh = load_object_mesh(name, textured=False)
    T = np.eye(4)
    if mesh is not None:
        T[:3, 3] = -mesh.bounds.mean(axis=0)
    return T

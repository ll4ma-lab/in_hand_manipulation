"""Benchmark object meshes (YCB google_16k) placed in Bala's object frame.

Bala's object frame came from ArUco markers / object centroids, not from YCB,
so there is no exact transform. Meshes are centred on their bounding box at the
object pose, which puts the contacting fingertips 7-14 mm from the surface for
compact objects (about a fingertip radius). Elongated or flat objects (Fork,
Spatula, and to a lesser degree Jello, Tuna) also need a rotation: tune it with
the viewer's "Object alignment" sliders and record it in OBJECT_CORRECTIONS.
"""

from __future__ import annotations

from functools import lru_cache

import numpy as np
import trimesh

from .paths import ycb_root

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

# Per-object mesh correction in the object frame: [x, y, z, roll, pitch, yaw]
# (metres, radians, static XYZ), applied after bounding-box centring.
OBJECT_CORRECTIONS: dict[str, np.ndarray] = {}


def base_name(name: str) -> str:
    """'Jello-2f' -> 'Jello' (two-finger variants share the mesh)."""
    return name.split("-")[0]


def correction(name: str) -> np.ndarray:
    return OBJECT_CORRECTIONS.get(base_name(name), np.zeros(6))


@lru_cache(maxsize=None)
def load_object_mesh(name: str, textured: bool = True) -> trimesh.Trimesh | None:
    """YCB mesh centred on its bounding box, or None if unavailable."""
    ycb_id = YCB_MESHES.get(base_name(name))
    if ycb_id is None:
        return None
    folder = ycb_root() / ycb_id / "google_16k"
    path = folder / ("textured.obj" if textured else "nontextured.stl")
    if not path.exists():
        path = folder / "nontextured.stl"
        if not path.exists():
            return None
    mesh = trimesh.load(path, force="mesh")
    mesh.apply_translation(-mesh.bounds.mean(axis=0))
    return mesh

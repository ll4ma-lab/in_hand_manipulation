"""Object meshes (YCB google_16k): the grasp demo's catalogue, and the benchmark objects and where
they sit in Bala's object frame.

Bala's object frame has no geometry behind it: its position is the thumb tip plus a fixed offset
measured from an ArUco marker, its orientation is the palm's. ``fit_objects`` fits the YCB mesh's
pose in that frame for each grasp (contacting fingertips on the surface, no hand penetration);
the results are in ``object_placements.json``. Planning never uses the meshes.
"""

from __future__ import annotations

import json
import warnings
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh

from .kinematics import pose6_to_matrix
from .paths import PACKAGE_ROOT, cache_root, ycb_root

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


# ---------------- the grasp demo's catalogue ----------------

HAND_SIZED = 0.12  # m: the largest bounding-box side of an object the catalogue offers (besides Bala's)


@dataclass(frozen=True)
class ObjectEntry:
    """An object to grasp: ``display_mesh`` is drawn, ``grasp_mesh`` (a single mesh, same frame) is what
    Lightning Grasp and the contact readout use. Meshes are in metres; the object frame is the file's."""

    name: str
    display_mesh: Path
    grasp_mesh: Path
    max_extent: float  # m, largest side of the axis-aligned bounding box
    ycb_id: str | None = None

    @classmethod
    def from_path(cls, path: str | Path, name: str | None = None) -> ObjectEntry:
        """A custom mesh file (anything trimesh loads), in metres."""
        path = Path(path).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh = trimesh.load(path, force="mesh")
        if len(mesh.faces) == 0:
            raise ValueError(f"{path} has no faces")
        extent = float(mesh.extents.max())
        if extent > 1.0:
            raise ValueError(f"{path} is {extent:.1f} across; meshes must be in metres")
        return cls(name or path.stem, path, path, extent)


def _ycb_entry(ycb_id: str, name: str, extents: dict) -> ObjectEntry | None:
    folder = ycb_root() / ycb_id / "google_16k"
    grasp = folder / "nontextured.stl"
    if not grasp.is_file():
        return None
    display = folder / "textured.obj" if (folder / "textured.obj").is_file() else grasp
    stat = grasp.stat()
    key = f"{ycb_id}:{stat.st_size}:{int(stat.st_mtime)}"
    if key not in extents:
        extents[key] = float(trimesh.load(grasp, force="mesh").extents.max())
    return ObjectEntry(name, display, grasp, extents[key], ycb_id)


def catalog(max_extent: float = HAND_SIZED) -> list[ObjectEntry]:
    """Bala's benchmark objects (``YCB_MESHES`` order, whatever their size), then every other YCB
    object no larger than ``max_extent``, by YCB id. Empty without the YCB meshes (``ycb_root()``)."""
    root = ycb_root()
    if not root.is_dir():
        return []
    cache = cache_root() / "ycb_extents.json"
    extents = json.loads(cache.read_text()) if cache.is_file() else {}
    n_cached = len(extents)
    out = [e for name, i in YCB_MESHES.items() if (e := _ycb_entry(i, name, extents)) is not None]
    bala = set(YCB_MESHES.values())
    for d in sorted(root.iterdir()):
        if d.name in bala or not d.is_dir():
            continue
        e = _ycb_entry(d.name, d.name, extents)
        if e is not None and e.max_extent <= max_extent:
            out.append(e)
    if len(extents) != n_cached:
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_text(json.dumps(extents, indent=0, sort_keys=True))
    return out

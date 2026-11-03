"""Binvox voxel files of object meshes, for Bala's FCL collision layer (MIGRATION.md M8).

His ``fcl_ccheck::handEnv::load_obj`` reads a ``.binvox`` file (made with Patrick Min's ``binvox``
tool) into an octomap octree of 2 mm cells and turns the occupied cells into FCL boxes. This
writes the same format from trimesh's filled voxelisation, on a grid aligned to the octree's
cells, so each voxel becomes exactly one octree leaf.
"""

from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
import trimesh

from .sdf import CACHE_DIR, SignedDistanceGrid

BINVOX_DIR = CACHE_DIR.parent / "binvox"


def _rle(values: np.ndarray) -> bytes:
    out = bytearray()
    i, n = 0, len(values)
    while i < n:
        v = values[i]
        j = i
        while j < n and values[j] == v and j - i < 255:
            j += 1
        out += bytes((int(v), j - i))
        i = j
    return bytes(out)


def write_binvox(mesh: trimesh.Trimesh, path: Path, pitch: float = 0.002) -> int:
    """Write the filled voxelisation of ``mesh`` (its own frame); returns the occupied voxel count.

    Layout as ``pclEigen::loadBinvoxOctree`` reads it: header ``dim depth height width`` with
    x slowest, then z, then y; a voxel's world position is ``index * scale / max(dim) + translate``.
    """
    # Cells on the octree's lattice (edges at multiples of the pitch), occupied when their centre is
    # inside the mesh: an exact containment test for watertight meshes, the signed-distance grid's
    # sign (from a filled voxelisation) for scans with small holes.
    lo_k = np.floor(mesh.bounds[0] / pitch).astype(np.int64)
    hi_k = np.ceil(mesh.bounds[1] / pitch).astype(np.int64)
    grid = np.stack(np.meshgrid(*[np.arange(a, b) for a, b in zip(lo_k, hi_k)], indexing="ij"), -1).reshape(-1, 3)
    centres = (grid + 0.5) * pitch
    if mesh.is_watertight:
        inside = mesh.contains(centres)
    else:
        inside = SignedDistanceGrid.from_mesh(mesh, pitch=pitch / 2, margin=2 * pitch)(centres) < 0
    keys = grid[inside]
    lo = keys.min(axis=0)
    dims = keys.max(axis=0) - lo + 1  # (nx, ny, nz)
    occupied = np.zeros(dims, dtype=np.uint8)
    occupied[tuple((keys - lo).T)] = 1
    data = occupied.transpose(0, 2, 1).ravel()  # x slowest, z, y fastest
    nx, ny, nz = (int(d) for d in dims)
    tx, ty, tz = (float(v) for v in lo * pitch)
    header = (
        f"#binvox 1\ndim {nx} {nz} {ny}\ntranslate {tx!r} {ty!r} {tz!r}\nscale {pitch * max(nx, ny, nz)!r}\ndata\n"
    )
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "wb") as f:
        f.write(header.encode() + _rle(data))
    return int(occupied.sum())


def cached_binvox(mesh_path: Path, pitch: float = 0.002) -> Path:
    """The binvox file for a mesh file (vertices merged), cached by content and pitch."""
    mesh_path = Path(mesh_path)
    key = hashlib.sha1(mesh_path.read_bytes() + f"{pitch}".encode()).hexdigest()[:16]
    path = BINVOX_DIR / f"{mesh_path.parent.parent.name}_{key}.binvox"
    if not path.exists():
        mesh = trimesh.load(mesh_path, force="mesh")
        mesh.merge_vertices()
        write_binvox(mesh, path, pitch)
    return path

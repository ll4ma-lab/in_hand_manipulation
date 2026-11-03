"""Signed-distance grids of meshes (positive outside, negative inside), cached on disk.

The distance comes from dense surface samples and the sign from a filled voxelisation, so meshes
with small holes (several YCB scans) still get a usable inside. Accuracy is about the voxel pitch.
"""

from __future__ import annotations

import hashlib
import os
from pathlib import Path

import numpy as np
import trimesh
from scipy.interpolate import RegularGridInterpolator
from scipy.spatial import cKDTree

CACHE_DIR = Path(os.environ.get("IN_GRASP_CACHE", Path.home() / ".cache" / "in_grasp")) / "sdf"


class SignedDistanceGrid:
    """Trilinear lookup of a mesh's signed distance; points outside the grid count as far outside."""

    def __init__(self, origin: np.ndarray, pitch: float, values: np.ndarray):
        self.origin = np.asarray(origin, dtype=float)
        self.pitch = float(pitch)
        self.values = values
        axes = [self.origin[i] + self.pitch * np.arange(values.shape[i]) for i in range(3)]
        self._interp = RegularGridInterpolator(axes, values, bounds_error=False, fill_value=None)
        self._lo = np.array([a[0] for a in axes])
        self._hi = np.array([a[-1] for a in axes])

    def __call__(self, points: np.ndarray) -> np.ndarray:
        p = np.atleast_2d(np.asarray(points, dtype=float))
        inside_box = np.clip(p, self._lo, self._hi)
        d = self._interp(inside_box)
        # Beyond the grid: the boundary value plus the distance to the box (an upper bound, positive).
        return d + np.linalg.norm(p - inside_box, axis=1)

    @classmethod
    def from_mesh(cls, mesh: trimesh.Trimesh, pitch: float = 0.002, margin: float = 0.03, samples: int = 400_000):
        lo = mesh.bounds[0] - margin
        shape = np.ceil((mesh.bounds[1] + margin - lo) / pitch).astype(int) + 1
        axes = [lo[i] + pitch * np.arange(shape[i]) for i in range(3)]
        grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
        surface = mesh.sample(samples, return_index=False)
        dist, _ = cKDTree(surface).query(grid, workers=-1)
        inside = mesh.voxelized(pitch).fill().is_filled(grid)
        values = np.where(inside, -dist, dist).astype(np.float32).reshape(shape)
        return cls(lo, pitch, values)

    @classmethod
    def cached(cls, mesh_path: Path, pitch: float = 0.002, margin: float = 0.03) -> SignedDistanceGrid:
        """Grid for the mesh file (vertices merged), cached by file content and parameters."""
        mesh_path = Path(mesh_path)
        key = hashlib.sha1(mesh_path.read_bytes() + f"{pitch}-{margin}".encode()).hexdigest()[:16]
        path = CACHE_DIR / f"{mesh_path.parent.parent.name}_{key}.npz"
        if path.exists():
            data = np.load(path)
            return cls(data["origin"], float(data["pitch"]), data["values"])
        mesh = trimesh.load(mesh_path, force="mesh")
        mesh.merge_vertices()
        grid = cls.from_mesh(mesh, pitch, margin)
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, origin=grid.origin, pitch=grid.pitch, values=grid.values)
        return grid

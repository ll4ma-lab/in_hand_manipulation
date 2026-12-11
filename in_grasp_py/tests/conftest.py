"""Shared fixtures: a synthetic Lightning Grasp result on the Allegro V5 (no GPU needed)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
import trimesh


def write_synthetic_grasps(path: Path, mesh: Path, n: int = 3) -> Path:
    """A grasp file in lg_worker's format: index+middle+thumb (and one with all four fingers) at
    mid-range joints, the object centred between the contact fingertips. Planning needs no geometry,
    so the contacts need not lie on ``mesh``."""
    from in_grasp.hand import ALLEGRO_V5
    from in_grasp.kinematics import HandModel

    hand = HandModel(ALLEGRO_V5)
    rng = np.random.default_rng(0)
    rows = []
    for i in range(n):
        fingers = np.array([True, True, i == n - 1, True])
        q = hand.lower + (0.4 + 0.2 * rng.random(16)) * (hand.upper - hand.lower)
        tips = hand.tip_transforms(q)[:, :3, 3]
        contact = np.where(fingers)[0][:3]
        T = np.eye(4)
        T[:3, 3] = tips[contact].mean(axis=0)
        normals = T[:3, 3] - tips[contact]
        normals /= np.linalg.norm(normals, axis=1, keepdims=True)
        rows.append(dict(q=q, object_pose=T, fingers=fingers, contact_finger=contact,
                         contact_pos=tips[contact] + normals * ALLEGRO_V5.tip_radius, contact_normal=normals))
    arrays = {k: np.stack([r[k] for r in rows]) for k in rows[0]}
    arrays.update(
        palm_contact=np.zeros(n, dtype=bool),
        epsilon=np.linspace(0.2, 0.1, n),
        wrench_residual=np.zeros(n),
        joint_margin=np.linspace(0.1, 0.3, n),
        contact_error_mm=np.full(n, 0.5),
        com_offset_mm=np.full(n, 3.0),
    )
    meta = dict(protocol=1, mesh=str(mesh), n_raw=10 * n, seconds=0.1, params={})
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, meta=np.array(json.dumps(meta)), **arrays)
    return path


@pytest.fixture
def sphere_mesh(tmp_path) -> Path:
    path = tmp_path / "ball.stl"
    trimesh.creation.icosphere(radius=0.035, subdivisions=3).export(path)
    return path


@pytest.fixture
def synthetic_grasps(tmp_path, sphere_mesh) -> Path:
    return write_synthetic_grasps(tmp_path / "grasps.npz", sphere_mesh)

"""A grasp library for finger gaiting: an object's Lightning Grasp grasp sets as one set of in-hand object poses.

The hand is fixed in ``palm_link`` and each grasp carries its own object pose, so an object's grasps are also a
library of poses the hand can hold the object in. :class:`GraspLibrary` merges the grasp sets of one object
(3 or 4 fingertips, with or without the palm) and :func:`search_library` finds the grasps whose object pose is
near a goal pose: within ``k_sigma`` standard deviations,

    d = sqrt((Δpos / σ_pos)² + (Δrot / σ_rot)²) ≤ k_sigma

Δpos is the distance between the object's centre of mass at the two poses (so a rotation alone doesn't count
as a translation); Δrot is the geodesic rotation angle, or, for objects symmetric about their z axis, only the
tilt between their z axes. Numpy only (no viser, no GPU); the viewer is :mod:`in_grasp.viz.goal_search`.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import numpy as np

from .grasps import GraspGenerationError, GraspSet

ROT_FULL, ROT_AXIS, ROT_NONE = "Full rotation", "Tilt of the object's z axis", "Position only"
ROT_MODES = (ROT_FULL, ROT_AXIS, ROT_NONE)


def category_name(n_fingers: int, palm: bool) -> str:
    """'3f', '3f+palm', '4f', ..."""
    return f"{n_fingers}f+palm" if palm else f"{n_fingers}f"


def object_com(object_pose: np.ndarray, com_local: np.ndarray) -> np.ndarray:
    """The object's centre of mass in ``palm_link`` for poses (..., 4, 4); ``com_local`` in the object frame."""
    T = np.asarray(object_pose, dtype=float)
    return T[..., :3, :3] @ np.asarray(com_local, dtype=float) + T[..., :3, 3]


def pose_errors(object_pose: np.ndarray, com_local: np.ndarray, goal: np.ndarray,
                rot_mode: str = ROT_FULL) -> tuple[np.ndarray, np.ndarray]:
    """Δpos (m, between centres of mass) and Δrot (rad) of each pose in ``object_pose`` (N, 4, 4) from ``goal``."""
    T = np.asarray(object_pose, dtype=float).reshape(-1, 4, 4)
    G = np.asarray(goal, dtype=float)
    dpos = np.linalg.norm(object_com(T, com_local) - object_com(G, com_local), axis=-1)
    R, Rg = T[:, :3, :3], G[:3, :3]
    if rot_mode == ROT_FULL:
        cos = (np.einsum("ij,nij->n", Rg, R) - 1.0) / 2.0  # (trace(Rgᵀ R) - 1) / 2
    elif rot_mode == ROT_AXIS:
        cos = R[:, :, 2] @ Rg[:, 2]
    elif rot_mode == ROT_NONE:
        cos = np.ones(len(T))
    else:
        raise ValueError(f"unknown rotation mode {rot_mode!r} (one of {ROT_MODES})")
    return dpos, np.arccos(np.clip(cos, -1.0, 1.0))


@dataclass
class SearchResult:
    d: np.ndarray  # (N,) distance in standard deviations
    dpos: np.ndarray  # (N,) m
    drot: np.ndarray  # (N,) rad
    candidates: np.ndarray  # grasps with d <= k_sigma among the allowed ones, nearest first
    nearest: int | None  # the nearest allowed grasp (None if none is allowed)


def search_library(object_pose: np.ndarray, com_local: np.ndarray, goal: np.ndarray, sigma_pos: float,
                   sigma_rot: float, k_sigma: float, rot_mode: str = ROT_FULL,
                   mask: np.ndarray | None = None) -> SearchResult:
    """The poses in ``object_pose`` (N, 4, 4) within ``k_sigma`` standard deviations of ``goal`` (4, 4).

    ``sigma_pos`` in m, ``sigma_rot`` in rad; ``mask`` (N,) limits the search to some grasps."""
    n = len(object_pose)
    dpos, drot = pose_errors(object_pose, com_local, goal, rot_mode)
    d = np.sqrt((dpos / sigma_pos) ** 2 + (drot / sigma_rot) ** 2)
    allowed = np.ones(n, dtype=bool) if mask is None else np.asarray(mask, dtype=bool)
    idx = np.flatnonzero(allowed & (d <= k_sigma))
    idx = idx[np.argsort(d[idx], kind="stable")]
    nearest = int(np.flatnonzero(allowed)[np.argmin(d[allowed])]) if allowed.any() else None
    return SearchResult(d, dpos, drot, idx, nearest)


class GraspLibrary:
    """Grasp sets of one object, merged and indexed as one list of grasps (index ``i``).

    ``sets`` maps a name (e.g. '3f, palm allowed') to its :class:`GraspSet`; ``com_local`` is the object's
    centre of mass in its mesh frame."""

    def __init__(self, sets: dict[str, GraspSet], com_local: np.ndarray):
        self.sets = {name: gs for name, gs in sets.items() if len(gs) > 0}
        self.names = list(self.sets)
        self.com_local = np.asarray(com_local, dtype=float)
        gss = list(self.sets.values())
        cat = lambda key: np.concatenate([key(gs) for gs in gss]) if gss else np.zeros(0)  # noqa: E731
        self.set_idx = cat(lambda gs: np.full(len(gs), self.names.index(self._name(gs)))).astype(int)
        self.local_idx = cat(lambda gs: np.arange(len(gs))).astype(int)
        self.object_pose = cat(lambda gs: gs.object_pose).reshape(-1, 4, 4).astype(float)
        self.n_fingers = cat(lambda gs: gs.fingers.sum(axis=1)).astype(int)
        self.palm = cat(lambda gs: gs.palm_contact).astype(bool)
        self.category = np.array([category_name(k, p) for k, p in zip(self.n_fingers, self.palm)], dtype=object)
        self.epsilon = cat(lambda gs: gs.metrics["epsilon"]).astype(float)
        self.contact_margin = cat(lambda gs: gs.metrics["contact_margin"]).astype(float)
        self.com = object_com(self.object_pose, self.com_local)
        # Lightning Grasp finds many contact sets for each object pose it samples, so grasps share poses.
        if len(self):
            _, group = np.unique(np.round(self.object_pose[:, :3, :].reshape(len(self), -1), 6), axis=0,
                                 return_inverse=True)
            self.pose_group = group.reshape(-1).astype(int)
        else:
            self.pose_group = np.zeros(0, dtype=int)

    def _name(self, gs: GraspSet) -> str:
        return next(n for n, g in self.sets.items() if g is gs)

    def __len__(self) -> int:
        return len(self.set_idx)

    @property
    def n_poses(self) -> int:
        return int(self.pose_group.max()) + 1 if len(self) else 0

    def locate(self, i: int) -> tuple[GraspSet, int]:
        """Library index -> (its grasp set, index within it)."""
        return self.sets[self.names[self.set_idx[i]]], int(self.local_idx[i])

    def search(self, goal: np.ndarray, sigma_pos: float, sigma_rot: float, k_sigma: float,
               rot_mode: str = ROT_FULL, categories: set[str] | None = None) -> SearchResult:
        """:func:`search_library` over this library, limited to grasps of ``categories`` (default: all)."""
        mask = None if categories is None else np.isin(self.category, list(categories))
        return search_library(self.object_pose, self.com_local, goal, sigma_pos, sigma_rot, k_sigma, rot_mode, mask)

    def mean_pose(self) -> np.ndarray:
        """Mean centre of mass and chordal mean rotation (the mean rotation matrix projected onto SO(3))."""
        U, _, Vt = np.linalg.svd(self.object_pose[:, :3, :3].mean(axis=0))
        R = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = self.com.mean(axis=0) - R @ self.com_local
        return T


# ---------------- building a library ----------------
SETS = ((3, False), (3, True), (4, False), (4, True))  # (n_contact, palm_contacts) of a library's grasp sets
# Lightning Grasp's batch_inner for the palm-allowed sets: with the palm in the contact field the V5 runs out of GPU
# memory at grasps.yaml's 128 (in its contact adjustment, ~11k candidates on the apple); 64 fits.
PALM_BATCH_INNER = 64
DEFAULT_LIBRARY_SIZE = 5000  # grasps kept per set: every one that passes Lightning Grasp's filter


def set_name(n_contact: int, palm: bool) -> str:
    return f"{n_contact} fingertips{', palm allowed' if palm else ''}"


def set_params(n_contact: int, palm: bool, keep: int = DEFAULT_LIBRARY_SIZE,
               palm_batch_inner: int = PALM_BATCH_INNER) -> dict:
    """The Lightning Grasp parameter overrides (``GraspSettings.params()`` names) of one grasp set."""
    params = dict(n_contact=n_contact, palm_contacts=palm, keep=int(keep))
    if palm:
        params["batch_inner"] = int(palm_batch_inner)
    return params


def mesh_com(mesh_path: str | Path) -> np.ndarray:
    """The mesh's centre of mass (its centroid when it isn't a closed volume), in its frame."""
    import trimesh

    mesh = trimesh.load(mesh_path, force="mesh")
    return np.asarray(mesh.center_mass if mesh.is_volume else mesh.centroid, dtype=float)


def load_library(client, mesh: str | Path, keep: int = DEFAULT_LIBRARY_SIZE, palm_batch_inner: int = PALM_BATCH_INNER,
                 force: bool = False, sets=SETS, progress: Callable[[str], None] | None = None
                 ) -> tuple[GraspLibrary, list[str]]:
    """An object's grasp library: its grasp sets from ``client`` (a :class:`~in_grasp.grasps.LightningGrasp`),
    from the cache, generating missing ones (all of them with ``force``). Returns the library and one message per
    set that couldn't be had."""
    found: dict[str, GraspSet] = {}
    errors = []
    for j, (k, palm) in enumerate(sets):
        name = set_name(k, palm)
        params = set_params(k, palm, keep, palm_batch_inner)
        gs = None if force else client.cached(mesh, **params)
        if gs is None:
            reason = client.unavailable_reason()
            if reason:
                errors.append(f"{name}: not cached, and {reason}")
                continue
            if progress is not None:
                progress(f"Generating grasp set {j + 1} of {len(sets)} ({name}) with Lightning Grasp … "
                         "(the first also prepares the hand, about 10 s)")
            try:
                gs = client.generate(mesh, force=force, **params)
            except GraspGenerationError as e:
                errors.append(f"{name}: {e}")
                continue
        found[name] = gs
    return GraspLibrary(found, mesh_com(mesh)), errors

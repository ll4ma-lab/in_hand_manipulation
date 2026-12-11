"""Grasp quality for fingertip contacts: Ferrari–Canny ε (force closure) and contacts read off a signed-distance grid.

The same measure Lightning Grasp's ``grasp_metrics`` reports (linearized friction cones with unit normal force,
torques divided by the object's characteristic length), in numpy so in_grasp can evaluate contact sets that Lightning
Grasp never produced, such as the ones a finger gait passes through (:mod:`in_grasp.gait_graph`).
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import ConvexHull, QhullError

from .sdf import SignedDistanceGrid


def friction_cone_edges(normals: np.ndarray, mu: float, n_edges: int = 8) -> np.ndarray:
    """Linearized friction cones: (k, 3) unit inward normals -> (k, n_edges, 3) forces with unit normal part."""
    n = np.asarray(normals, dtype=float)
    n = n / np.linalg.norm(n, axis=-1, keepdims=True)
    helper = np.where(np.abs(n[:, :1]) < 0.9, np.array([[1.0, 0.0, 0.0]]), np.array([[0.0, 1.0, 0.0]]))
    t1 = np.cross(n, helper)
    t1 /= np.linalg.norm(t1, axis=-1, keepdims=True)
    t2 = np.cross(n, t1)
    th = np.linspace(0.0, 2.0 * np.pi, n_edges, endpoint=False)
    return n[:, None] + mu * (np.cos(th)[None, :, None] * t1[:, None] + np.sin(th)[None, :, None] * t2[:, None])


def ferrari_canny(points: np.ndarray, normals: np.ndarray, com: np.ndarray, r_char: float, mu: float,
                  n_edges: int = 8) -> float:
    """ε: the radius of the largest origin-centred ball in the grasp wrench space. > 0 iff force closure.

    ``points`` (k, 3) contact points, ``normals`` (k, 3) inward (the direction each contact pushes), ``com`` the
    object's centre of mass, all in one frame; ``r_char`` scales torques (the object's largest radius)."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(points) < 2:
        return 0.0
    forces = friction_cone_edges(normals, mu, n_edges)  # (k, E, 3)
    torques = np.cross((points - np.asarray(com, dtype=float))[:, None] / r_char, forces)
    wrenches = np.concatenate([forces, torques], axis=-1).reshape(-1, 6)
    try:
        hull = ConvexHull(wrenches)
    except (QhullError, ValueError):  # flat wrench set (too few or degenerate contacts): not force closure
        return 0.0
    offsets = hull.equations[:, -1]  # facets: normal . x + offset <= 0 inside, unit normals
    return float(-offsets.max()) if (offsets < 0).all() else 0.0


def sdf_gradient(sdf: SignedDistanceGrid, points: np.ndarray, h: float = 1e-3) -> np.ndarray:
    """Unit outward normals (the SDF's gradient by central differences) at ``points`` (n, 3), object frame."""
    p = np.atleast_2d(np.asarray(points, dtype=float))
    g = np.stack([sdf(p + h * e) - sdf(p - h * e) for e in np.eye(3)], axis=-1)
    return g / np.maximum(np.linalg.norm(g, axis=-1, keepdims=True), 1e-12)


def fingertip_contacts(sdf: SignedDistanceGrid, object_pose: np.ndarray, tip_centres: np.ndarray, tip_radius: float
                       ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Contacts of fingertip spheres (centres (k, 3), palm frame) on the object at ``object_pose``.

    Returns the surface points nearest the centres, the inward normals there (both palm frame) and each sphere's
    gap to the surface (m; negative = penetrating)."""
    T = np.asarray(object_pose, dtype=float)
    c = np.atleast_2d(np.asarray(tip_centres, dtype=float))
    c_obj = (c - T[:3, 3]) @ T[:3, :3]  # into the object frame
    dist = sdf(c_obj)
    n_out = sdf_gradient(sdf, c_obj)
    p_obj = c_obj - dist[:, None] * n_out
    points = p_obj @ T[:3, :3].T + T[:3, 3]
    normals = -(n_out @ T[:3, :3].T)
    return points, normals, dist - tip_radius

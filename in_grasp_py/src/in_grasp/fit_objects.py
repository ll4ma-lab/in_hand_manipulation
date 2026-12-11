"""Fit where each benchmark object's YCB mesh sits in Bala's object frame (MIGRATION.md M7).

Bala's object frame has no geometry behind it: its position is the thumb tip plus a fixed offset
from an ArUco marker, its orientation is the palm's. So for every grasp (two per object) this fits
the mesh pose M in that frame such that:
- each contacting fingertip (a 12 mm sphere in allegro.urdf) touches the surface;
- no hand collision primitive (palm, link boxes, other tips) penetrates the mesh;
- weakly, the mesh centroid sits near the frame origin (the offset was meant as the centroid).
The object frame moves with the object, so M holds for every plan from that grasp.

    python -m in_grasp.fit_objects            # writes src/in_grasp/object_placements.json
"""

from __future__ import annotations

import argparse
import json
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import trimesh
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .data import REPLAY_METHODS, load_goal_poses
from .hand import ALLEGRO_V4_BALA
from .kinematics import FINGERS, PALM_FRAME, HandModel, matrix_to_pose6, pose6_to_matrix
from .objects import PLACEMENTS_FILE, YCB_MESHES, base_name, mesh_file
from .sdf import SignedDistanceGrid

TIP_RADIUS = 0.012  # allegro.urdf *_tip collision spheres
SAMPLE_SPACING = 0.004  # m, on the hand's collision boxes
CONTACT_LINK_TOLERANCE = 0.003  # m a contacting finger's last link box may overlap the surface
W_PENETRATION = 3.0
W_CENTROID = 0.05
N_STARTS = 48


@dataclass
class GraspCase:
    name: str
    index: int  # 0 / 1: the object's grasps in CSV order
    rows: list[int]
    grasp: np.ndarray
    fingers: tuple[int, ...]
    T_obj: np.ndarray  # initial object pose in palm_link


def grasp_cases(methods: tuple[str, ...] = REPLAY_METHODS) -> list[GraspCase]:
    """The distinct grasps of the benchmark goal sets, in first-seen order. The four goal CSVs share
    their grasps except Fork rows 45-49 of relaxed-position (middle joint 1 differs by 0.1 rad)."""
    cases: list[GraspCase] = []
    for g in (g for m in methods for g in load_goal_poses(m)):
        for c in cases:
            if c.name == g.name and np.allclose(c.grasp, g.grasp, atol=1e-3) and c.fingers == g.fingers:
                if g.row not in c.rows:
                    c.rows.append(g.row)
                break
        else:
            index = sum(c.name == g.name for c in cases)
            cases.append(GraspCase(g.name, index, [g.row], g.grasp, g.fingers, pose6_to_matrix(g.initial_pose)))
    return cases


def _box_surface(size: np.ndarray, spacing: float) -> np.ndarray:
    axes = [np.linspace(-s / 2, s / 2, max(2, int(np.ceil(s / spacing)) + 1)) for s in size]
    pts = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    on_face = np.any(np.isclose(np.abs(pts), size / 2), axis=1)
    return pts[on_face]


def _sphere_surface(radius: float, n: int = 64) -> np.ndarray:
    i = np.arange(n) + 0.5
    phi, theta = np.arccos(1 - 2 * i / n), np.pi * (1 + 5**0.5) * i
    return radius * np.c_[np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)]


def hand_samples(hand: HandModel, case: GraspCase) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Penetration sample points (palm frame) with per-point tolerance, and the contact tip centres."""
    hand.urdf.update_cfg(hand.urdf_cfg(case.grasp))
    contact_links = {f"{FINGERS[f]}_link_3" for f in case.fingers}
    contact_tips = {f"{FINGERS[f]}_tip" for f in case.fingers}
    points, tol = [], []
    for name, link in hand.urdf.link_map.items():
        if name in contact_tips:
            continue  # the contact residual handles these
        T_link = np.asarray(hand.urdf.get_transform(name, PALM_FRAME))
        for c in link.collisions:
            g = c.geometry
            if g.box is not None:
                local = _box_surface(np.asarray(g.box.size), SAMPLE_SPACING)
            elif g.sphere is not None:
                local = _sphere_surface(g.sphere.radius)
            else:
                continue  # the mount mesh, below the palm
            T = T_link @ (c.origin if c.origin is not None else np.eye(4))
            points.append(local @ T[:3, :3].T + T[:3, 3])
            tol.append(np.full(len(local), CONTACT_LINK_TOLERANCE if name in contact_links else 0.0))
    tips = hand.tip_transforms(case.grasp)[list(case.fingers), :3, 3]
    return np.concatenate(points), np.concatenate(tol), tips


def _pose(x: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
    T[:3, 3] = x[3:]
    return T


def fit_case(case: GraspCase, hand: HandModel, sdf: SignedDistanceGrid, centroid: np.ndarray, seed: int = 0):
    """Best mesh pose (in the object frame) over N_STARTS starts, and its residuals."""
    points, tol, tips = hand_samples(hand, case)
    inv_obj = np.linalg.inv(case.T_obj)
    points_obj = points @ inv_obj[:3, :3].T + inv_obj[:3, 3]
    tips_obj = tips @ inv_obj[:3, :3].T + inv_obj[:3, 3]

    def parts(x):
        M = _pose(x)
        R, t = M[:3, :3], M[:3, 3]
        to_mesh = lambda p: (p - t) @ R  # noqa: E731  object frame -> mesh frame
        contact = sdf(to_mesh(tips_obj)) - TIP_RADIUS
        penetration = np.maximum(0.0, -sdf(to_mesh(points_obj)) - tol)
        return contact, penetration, R @ centroid + t

    def residuals(x):
        contact, penetration, c = parts(x)
        return np.concatenate([contact, W_PENETRATION * penetration, W_CENTROID * c])

    best = None
    for R0 in Rotation.random(N_STARTS - 1, random_state=seed).as_matrix().tolist() + [np.eye(3).tolist()]:
        R0 = np.asarray(R0)
        x0 = np.concatenate([Rotation.from_matrix(R0).as_rotvec(), -R0 @ centroid])
        sol = least_squares(residuals, x0, method="trf", x_scale=np.r_[np.ones(3), 0.05 * np.ones(3)])
        if best is None or sol.cost < best.cost:
            best = sol
    contact, penetration, c = parts(best.x)
    return _pose(best.x), {
        "contact_error_mm": {FINGERS[f]: round(float(e) * 1e3, 2) for f, e in zip(case.fingers, contact)},
        "max_penetration_mm": round(float(penetration.max()) * 1e3, 2),
        "centroid_offset_mm": round(float(np.linalg.norm(c)) * 1e3, 1),
    }


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m in_grasp.fit_objects", description=__doc__.split("\n\n")[0])
    parser.add_argument("--objects", nargs="+", help="refit only these objects (others are kept)")
    parser.add_argument("--out", default=str(PLACEMENTS_FILE))
    args = parser.parse_args()

    hand = HandModel(ALLEGRO_V4_BALA)  # Bala's grasps: V4
    entries = []
    if args.objects and Path(args.out).exists():
        with open(args.out) as f:
            entries = [e for e in json.load(f)["placements"] if e["object"] not in args.objects]
    for case in grasp_cases():
        if args.objects and case.name not in args.objects:
            continue
        mesh_path = mesh_file(case.name, textured=False)
        sdf = SignedDistanceGrid.cached(mesh_path)
        centroid = trimesh.load(mesh_path, force="mesh").centroid
        t0 = time.time()
        M, res = fit_case(case, hand, sdf, centroid)
        entries.append(
            {
                "object": case.name,
                "grasp": case.index,
                "rows": case.rows,
                "grasp_joints": [round(float(v), 6) for v in case.grasp],
                "fingers": list(case.fingers),
                "ycb": YCB_MESHES[base_name(case.name)],
                "mesh_pose": [round(float(v), 6) for v in matrix_to_pose6(M)],
                **res,
            }
        )
        print(f"{case.name:12s} grasp {case.index}: contact {res['contact_error_mm']} mm, "
              f"penetration {res['max_penetration_mm']} mm, centroid {res['centroid_offset_mm']} mm "
              f"({time.time() - t0:.1f} s)", flush=True)
    order = {(c.name, c.index): i for i, c in enumerate(grasp_cases())}
    entries.sort(key=lambda e: order[(e["object"], e["grasp"])])
    with open(args.out, "w") as f:
        json.dump({"version": 1, "frame": "mesh pose in Bala's object frame [x y z roll pitch yaw]",
                   "placements": entries}, f, indent=1)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()

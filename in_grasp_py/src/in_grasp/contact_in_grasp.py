"""Bala's gait-time in-grasp step: move the object so the target contacts come to the fingers
(MIGRATION.md M8, G3/G4).

A port of ``in_grasp_manipulation/python/in_grasp_sd_server.py`` and ``cost_relaxed_rigid_gait.py``
(``in_grasp._finger_gait.ContactInGraspPlanner``; the formulation is in ``cpp/contact_in_grasp.hpp``).
The object moves rigidly with the thumb; the other fingers keep their relaxed-rigidity offsets;
at the end each target contact (fixed on the object) should be where its finger touched the object
at the start. That target term replaces his distance to reachable-workspace meshes (changed with
the user: his, through trimesh's sign and inverted meshes, didn't pull targets toward the fingers);
the workspace distance is still reported.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .collision import _gait_module
from .paths import PLANNER_URDF, REPO_ROOT
from .planner import _SOLVE_LOCK, SolverOptions, SolverOutcome, solver_options_to_ext
from .sdf import SignedDistanceGrid

WORKSPACE_DIR = REPO_ROOT / "grasp_gaits" / "data" / "robot_models"
# The reachable-workspace meshes his server loaded (in_grasp_sd_server.py main()), one per finger.
BALA_WORKSPACES = ("cvx_index.ply", "poisson_middle.ply", "poisson_ring.ply", "poisson_thumb.ply")
# His server's hard-coded weights [wp, wr, wo, wl, max_iter] (in_grasp_sd_server.py:60).
BALA_WEIGHTS = (100.0, 10.0, 0.1, 0.0, 50.0)


@dataclass(frozen=True)
class ContactInGraspResult(SolverOutcome):
    joint_traj: np.ndarray  # (T+1, 16), row 0 = start
    final_object_pose: np.ndarray  # (4, 4), palm_link
    contact_distance_start: float  # summed L1 distance (m) of the targets to the contacts
    contact_distance_end: float
    workspace_distance_start: float  # summed L1 distance (m) of targets outside their workspaces
    workspace_distance_end: float
    solve_time: float
    initial_cost: float
    final_cost: float
    max_constraint_violation: float
    feasible: bool
    solver_status: int
    solver: str


class ContactInGrasp:
    def __init__(self, workspaces=BALA_WORKSPACES, pitch: float = 0.004, margin: float = 0.12):
        self._ext = _gait_module()
        self._planner = self._ext.ContactInGraspPlanner(str(PLANNER_URDF))
        self.grids = []
        for finger, name in enumerate(workspaces):
            # Sign from a filled voxelisation, so inverted normals (cvx_index, poisson_middle,
            # poisson_ring) don't matter; the margin covers targets far outside the workspace.
            g = SignedDistanceGrid.cached(Path(WORKSPACE_DIR / name), pitch=pitch, margin=margin)
            self.grids.append(g)
            self._planner.set_workspace(finger, self._ext.DistanceGrid(g.origin, g.pitch, g.values))

    def plan(
        self,
        q: np.ndarray,
        object_pose: np.ndarray,
        targets: np.ndarray,
        contacts: np.ndarray | None = None,
        fingers=(0, 1, 2, 3),
        T: int = 10,
        options: SolverOptions | None = None,
        weights=BALA_WEIGHTS,
        target_term: str = "contacts",
    ) -> ContactInGraspResult:
        """Move the object from ``object_pose`` so ``targets`` reach ``contacts`` (both (4, 3),
        palm_link; contacts default to the fingertips at ``q``). ``target_term="workspace"`` uses the
        G3 term instead: targets outside their finger's workspace pulled onto it."""
        req = self._ext.ContactInGraspRequest()
        req.init_joints = np.asarray(q, dtype=float).ravel()
        req.object_pose = np.asarray(object_pose, dtype=float)
        req.targets = np.asarray(targets, dtype=float).reshape(4, 3)
        if contacts is not None:
            req.contacts = np.asarray(contacts, dtype=float).reshape(4, 3)
        req.fingers = [int(f) for f in fingers]
        req.T = int(T)
        req.weights = [float(w) for w in weights]
        req.target_term = target_term
        opts = solver_options_to_ext(self._ext, options)
        with _SOLVE_LOCK:
            r = self._planner.plan(req, opts)
        return ContactInGraspResult(
            joint_traj=np.array(r.joint_traj),
            final_object_pose=np.array(r.final_object_pose),
            contact_distance_start=r.contact_distance_start,
            contact_distance_end=r.contact_distance_end,
            workspace_distance_start=r.workspace_distance_start,
            workspace_distance_end=r.workspace_distance_end,
            solve_time=r.solve_time,
            initial_cost=r.initial_cost,
            final_cost=r.final_cost,
            max_constraint_violation=r.max_constraint_violation,
            feasible=r.feasible,
            solver_status=r.solver_status,
            solver=r.solver,
        )

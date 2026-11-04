"""Finger relocation: Bala's 2018 trajectory problem (MIGRATION.md M8, G2) and the kinematic
relocation his recorded gait runs used (G4).

``in_grasp._finger_gait.FingerRelocator`` runs his hardware-tested formulation
(``finger_relocation/src/problem/finger_gait.cpp@15c9c78``) through a port of his service: plan
one finger's joint trajectory so its tip ends at a target point on the object while the other
fingers stay put. Cost: 0.01 * joint acceleration^2 + 100 * |tip(T) - target|^2. Constraints:
0.2 rad/step joint speed; the finger's links clear of the object in the middle of the motion; at
the end its two lower links clear and the tip in contact (signed distance <= 0, i.e. the tip-frame
centre at or inside the surface, his contact model). Collision uses his FCL layer
(``in_grasp.collision``).

SNOPT is the solver to use: his constraints accumulate absolute violations, which IPOPT doesn't
handle well (it runs into its iteration or time limit).

``in_grasp._finger_gait.KinematicRelocator`` is a port of ``grasp_gaits/python/
relocate_finger_kinematic_server.py``, the service his gait loop called for the recorded runs: one
configuration minimising the L1 distance from the fingertip to the target, with only his
"stability" constraint (thumb tip y within 1 mm of the index/middle tips' mean y); no collision, no
contact (formulation in ``cpp/kinematic_relocation.hpp``).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .binvox import cached_binvox
from .collision import _gait_module
from .paths import PLANNER_URDF
from .planner import _SOLVE_LOCK, SolverOptions, SolverOutcome, solver_options_to_ext


@dataclass(frozen=True)
class RelocationResult(SolverOutcome):
    joint_traj: np.ndarray  # (T+1, 16); row 0 = start, only the relocated finger moves
    final_tip: np.ndarray  # (3,) fingertip at the last step, palm_link
    solve_time: float
    initial_cost: float
    final_cost: float
    max_constraint_violation: float
    feasible: bool  # every constraint within c_tol = 1e-4
    solver_status: int
    solver: str


class FingerRelocation:
    def __init__(self, octree_resolution: float = 0.002):
        self._ext = _gait_module()
        self._relocator = self._ext.FingerRelocator(str(PLANNER_URDF), octree_resolution)
        self.resolution = octree_resolution

    def set_object(self, mesh_path: Path, pose: np.ndarray) -> None:
        """The object (its mesh file's frame, voxelised at the octree resolution) at ``pose``."""
        self._relocator.set_object(str(cached_binvox(mesh_path, self.resolution)), np.asarray(pose, dtype=float))

    def set_object_pose(self, pose: np.ndarray) -> None:
        self._relocator.set_object_pose(np.asarray(pose, dtype=float))

    def fingertip(self, q: np.ndarray, finger: int) -> np.ndarray:
        return np.array(self._relocator.fingertip(np.asarray(q, dtype=float), int(finger)))

    def plan(
        self,
        q: np.ndarray,
        finger: int,
        target: np.ndarray,
        T: int = 10,
        options: SolverOptions | None = None,
        target_normal: np.ndarray | None = None,
        target_joints: np.ndarray | None = None,
        initial_jtraj: np.ndarray | None = None,
    ) -> RelocationResult:
        """Relocate ``finger`` from joints ``q`` (16) so its tip reaches ``target`` (palm_link)."""
        req = self._ext.RelocationRequest()
        req.init_joints = np.asarray(q, dtype=float).ravel()
        req.finger = int(finger)
        req.target = np.asarray(target, dtype=float).reshape(3)
        if target_normal is not None:
            req.target_normal = np.asarray(target_normal, dtype=float).reshape(3)
        if target_joints is not None:
            req.target_joints = np.asarray(target_joints, dtype=float).ravel()
        req.T = int(T)
        if initial_jtraj is not None:
            req.initial_jtraj = np.atleast_2d(np.asarray(initial_jtraj, dtype=float))
        opts = solver_options_to_ext(self._ext, options)
        with _SOLVE_LOCK:
            r = self._relocator.plan(req, opts)
        return RelocationResult(
            joint_traj=np.array(r.joint_traj),
            final_tip=np.array(r.final_tip),
            solve_time=r.solve_time,
            initial_cost=r.initial_cost,
            final_cost=r.final_cost,
            max_constraint_violation=r.max_constraint_violation,
            feasible=r.feasible,
            solver_status=r.solver_status,
            solver=r.solver,
        )


@dataclass(frozen=True)
class KinematicRelocationResult(SolverOutcome):
    joints: np.ndarray  # (16,) SNOPT's final point, whatever the outcome (as his server returned it)
    final_tip: np.ndarray  # (3,) palm_link
    stability: float  # his constraint's value (bound 0.001)
    solve_time: float
    initial_cost: float
    final_cost: float  # L1 distance (m) from the tip to the target
    max_constraint_violation: float
    feasible: bool
    solver_status: int
    solver: str


class KinematicRelocation:
    def __init__(self):
        self._ext = _gait_module()
        self._relocator = self._ext.KinematicRelocator(str(PLANNER_URDF))

    def plan(
        self, q: np.ndarray, finger: int, target: np.ndarray, options: SolverOptions | None = None
    ) -> KinematicRelocationResult:
        """Move ``finger`` from joints ``q`` (16) so its tip reaches ``target`` (palm_link)."""
        req = self._ext.KinematicRelocationRequest()
        req.init_joints = np.asarray(q, dtype=float).ravel()
        req.finger = int(finger)
        req.target = np.asarray(target, dtype=float).reshape(3)
        opts = solver_options_to_ext(self._ext, options)
        with _SOLVE_LOCK:
            r = self._relocator.plan(req, opts)
        return KinematicRelocationResult(
            joints=np.array(r.joints),
            final_tip=np.array(r.final_tip),
            stability=r.stability,
            solve_time=r.solve_time,
            initial_cost=r.initial_cost,
            final_cost=r.final_cost,
            max_constraint_violation=r.max_constraint_violation,
            feasible=r.feasible,
            solver_status=r.solver_status,
            solver=r.solver,
        )

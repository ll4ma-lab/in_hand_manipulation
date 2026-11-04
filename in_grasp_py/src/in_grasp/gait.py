"""Finger gaiting: Bala's regrasp loop (ICRA 2018), ported (MIGRATION.md M8, G4).

A port of ``grasp_gaits/python/automated_gait_planner.py`` (``get_gait_plan``): to move a grasp
onto target contact points fixed on the object, repeat at most ``max_iterations`` times:
1. relocate each finger, in a fixed order, toward its target (``relocation``; his loop used a
   single-configuration relocation, this uses his 2018 collision-free trajectory problem, seeded
   toward the end configuration of a single-configuration solve: "two-stage", decision log);
2. read the contacts: the object-mesh vertex nearest each fingertip;
3. stop when every contact is within ``threshold`` (1 cm) of its target;
4. otherwise move the object in-grasp so the targets come to the contacts (``contact_in_grasp``;
   the intent of his loop's SVD rigid fit), carry the targets with the object, and repeat.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from .contact_in_grasp import ContactInGrasp
from .kinematics import HandModel
from .paths import snopt_library
from .planner import SolverOptions
from .relocation import FingerRelocation, RelocationResult


def default_options() -> SolverOptions:
    """SNOPT when available (his solver; IPOPT doesn't converge on the relocation), else IPOPT."""
    lib = snopt_library()
    return SolverOptions(solver="snopt", snopt_library=lib) if lib else SolverOptions()


@dataclass
class GaitSegment:
    kind: str  # "relocate" (one finger moves, the object stays) or "in_grasp" (the object moves)
    finger: int | None
    joint_traj: np.ndarray  # (N, 16)
    object_poses: np.ndarray  # (N, 4, 4) palm_link
    targets: np.ndarray  # (4, 3) target contacts during the segment, palm_link
    solve_time: float
    status: str
    feasible: bool


@dataclass
class GaitPlan:
    segments: list[GaitSegment] = field(default_factory=list)
    errors: list[np.ndarray] = field(default_factory=list)  # per iteration: |target - contact| (4,)
    contacts: list[np.ndarray] = field(default_factory=list)  # per iteration: (4, 3) palm_link
    iterations: int = 0  # in-grasp moves made (his k_it)
    converged: bool = False
    total_time: float = 0.0

    @property
    def final_errors(self) -> np.ndarray:
        return self.errors[-1] if self.errors else np.full(4, np.nan)

    @property
    def joint_traj(self) -> np.ndarray:
        """The whole gait as one joint trajectory (segments joined, shared points once)."""
        return np.concatenate([self.segments[0].joint_traj] + [s.joint_traj[1:] for s in self.segments[1:]])

    @property
    def object_poses(self) -> np.ndarray:
        return np.concatenate([self.segments[0].object_poses] + [s.object_poses[1:] for s in self.segments[1:]])


class GaitPlanner:
    def __init__(
        self,
        mesh_path: Path,
        relocation_T: int = 10,
        in_grasp_T: int = 10,
        octree_resolution: float = 0.002,
        reject_failed_relocations: bool = False,
        target_term: str = "contacts",
    ):
        """``reject_failed_relocations`` keeps a finger where it is when its relocation ends
        infeasible or farther from its target than it started (his loop applied every result)."""
        self.mesh_path = Path(mesh_path)
        mesh = trimesh.load(self.mesh_path, force="mesh")
        self._vertices = np.asarray(mesh.vertices)
        self._tree = cKDTree(self._vertices)
        self.relocation = FingerRelocation(octree_resolution)
        self.relocation.set_object(self.mesh_path, np.eye(4))
        self.in_grasp = ContactInGrasp()
        self.hand = HandModel()
        self.relocation_T = relocation_T
        self.in_grasp_T = in_grasp_T
        self.reject_failed_relocations = reject_failed_relocations
        self.target_term = target_term

    def contacts(self, q: np.ndarray, object_pose: np.ndarray) -> np.ndarray:
        """His get_hand_contacts: the mesh vertex nearest each fingertip, in palm_link."""
        tips = np.stack([self.relocation.fingertip(q, f) for f in range(4)])
        inv = np.linalg.inv(object_pose)
        _, idx = self._tree.query(tips @ inv[:3, :3].T + inv[:3, 3])
        v = self._vertices[idx]
        return v @ object_pose[:3, :3].T + object_pose[:3, 3]

    def relocate(self, q: np.ndarray, finger: int, target: np.ndarray, options: SolverOptions) -> RelocationResult:
        """Two-stage: a single-configuration solve finds where the finger ends, then the trajectory
        problem starts from the straight line in joint space to it (the time includes both)."""
        end = self.relocation.plan(q, finger, target, T=1, options=options)
        T = self.relocation_T
        if T == 1:
            return end
        seed = q + np.linspace(0.0, 1.0, T + 1)[:, None] * (end.joint_traj[-1] - q)
        r = self.relocation.plan(q, finger, target, T=T, options=options, initial_jtraj=seed)
        return replace(r, solve_time=r.solve_time + end.solve_time)

    def plan(
        self,
        q: np.ndarray,
        object_pose: np.ndarray,
        targets: np.ndarray,
        finger_order=(0, 1, 2, 3),
        fingers=(0, 1, 2, 3),
        max_iterations: int = 10,
        threshold: float = 0.01,
        options: SolverOptions | None = None,
        progress=None,
    ) -> GaitPlan:
        """Regrasp from joints ``q`` and ``object_pose`` (palm_link) onto ``targets`` (4, 3)."""
        options = options if options is not None else default_options()
        q = np.asarray(q, dtype=float).copy()
        pose = np.asarray(object_pose, dtype=float).copy()
        targets = np.asarray(targets, dtype=float).reshape(4, 3).copy()
        plan = GaitPlan()
        while plan.iterations < max_iterations:
            self.relocation.set_object_pose(pose)
            for f in finger_order:
                r = self.relocate(q, f, targets[f], options)
                traj, status = r.joint_traj, r.status_text
                if self.reject_failed_relocations:
                    before = np.linalg.norm(self.relocation.fingertip(q, f) - targets[f])
                    if not r.feasible or np.linalg.norm(r.final_tip - targets[f]) > before:
                        traj, status = np.stack([q, q]), f"rejected ({status})"
                q = traj[-1].copy()
                plan.segments.append(
                    GaitSegment("relocate", f, traj, np.repeat(pose[None], len(traj), axis=0), targets.copy(),
                                r.solve_time, status, r.feasible)
                )  # fmt: skip
                plan.total_time += r.solve_time
                if progress:
                    progress(plan, plan.segments[-1])
            contacts = self.contacts(q, pose)
            errors = np.linalg.norm(targets - contacts, axis=1)
            plan.contacts.append(contacts)
            plan.errors.append(errors)
            if (errors < threshold).all():
                plan.converged = True
                break
            ig = self.in_grasp.plan(q, pose, targets, contacts, fingers=fingers, T=self.in_grasp_T, options=options,
                                    target_term=self.target_term)  # fmt: skip
            new_pose = ig.final_object_pose
            object_poses = self.hand.object_trajectory(ig.joint_traj, pose)
            plan.segments.append(
                GaitSegment("in_grasp", None, ig.joint_traj, object_poses, targets.copy(), ig.solve_time,
                            ig.status_text, ig.feasible)
            )  # fmt: skip
            plan.total_time += ig.solve_time
            motion = new_pose @ np.linalg.inv(pose)  # targets are fixed on the object
            targets = targets @ motion[:3, :3].T + motion[:3, 3]
            q, pose = ig.joint_traj[-1].copy(), new_pose
            plan.iterations += 1
            if progress:
                progress(plan, plan.segments[-1])
        return plan

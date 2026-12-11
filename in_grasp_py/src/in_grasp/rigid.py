"""Rigid grasp kinematics: where the object can go while every contact fingertip keeps its place on it.

Bala's methods carry the object rigidly with the thumb tip. Under rr_const, every other contact fingertip
must stay near its starting position relative to the thumb (within ``sqrt(c_tol / wr)``, the drift limit:
:func:`in_grasp.planner.drift_limit`). It may also roll against its place by at most ``sqrt(c_tol / wo)``
about the palm's y axis; the other two rotation axes are free. With the contacts held, a grasp can move
the object only where the thumb can carry it *and* every other contact finger can follow within its joint
limits. This module computes that with the planner's own KDL model (:meth:`Planner.fingertip_pose`):

- :func:`follow_thumb`: the other contact fingers' joints that keep their fingertips' positions relative to
  the thumb tip, for a new thumb configuration;
- :func:`closest_rigid`: the pose nearest a goal that the grasp reaches with its contacts held (and the
  roll within its limit), and its joints;
- :func:`rigid_path`: a joint trajectory to those joints that holds the contacts at every step (the grasp
  demo seeds the planner with it);
- :func:`finger_drift`: how far each contact fingertip drifted from its place along a plan.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .kinematics import THUMB
from .planner import CONSTRAINT_TOL, Planner

ROTATION_LENGTH = 0.05  # m: a radian of object rotation counts like this much translation in closest_rigid
HOLD_WEIGHT = 50.0  # closest_rigid: a fingertip's error from its place counts this many times a goal error
ROLL_WEIGHT = 1.0  # closest_rigid: per radian of roll beyond ROLL_MARGIN * the roll limit
ROLL_MARGIN = 0.9


def roll_limit(wo: float, c_tol: float = CONSTRAINT_TOL) -> float | None:
    """rr_const's bound (rad) on a contact fingertip's roll about the palm y axis, for orientation weight
    ``wo`` (``wo * roll^2 <= c_tol``); None when wo is 0 (no bound)."""
    return float(np.sqrt(c_tol / wo)) if wo > 0 else None


def _roll(current: np.ndarray, held: np.ndarray) -> float:
    """rr_const's orientation error: the palm-y part of the rotation from ``current`` to ``held``
    (KDL::diff of the two frames, as robotKDL::euler_diff computes it)."""
    rv = current[:3, :3] @ Rotation.from_matrix(current[:3, :3].T @ held[:3, :3]).as_rotvec()
    return float(rv[1])


def _clip(planner: Planner, q: np.ndarray, s) -> np.ndarray:
    # Lightning Grasp keeps joints within 1e-6 of a limit, and least_squares needs a start inside its bounds
    return np.clip(q[s], planner.lower_limits[s], planner.upper_limits[s])


def follow_thumb(planner: Planner, q0: np.ndarray, q: np.ndarray, fingers, start: np.ndarray | None = None
                 ) -> tuple[np.ndarray, float]:
    """``q`` with the joints of each non-thumb finger in ``fingers`` re-solved so that its fingertip keeps
    the position relative to the thumb tip it had at ``q0``, starting from ``start`` (default ``q0``).
    Returns the joints and the largest remaining fingertip error (m); 0 means the fingers can follow
    exactly within their limits."""
    q0, q = np.asarray(q0, dtype=float), np.array(q, dtype=float)
    start = q0 if start is None else np.asarray(start, dtype=float)
    thumb0 = planner.fingertip_pose(q0, THUMB)
    move = planner.fingertip_pose(q, THUMB) @ np.linalg.inv(thumb0)
    worst = 0.0
    for f in fingers:
        if f == THUMB:
            continue
        target = (move @ planner.fingertip_pose(q0, f))[:3, 3]
        s = slice(4 * f, 4 * f + 4)

        def residual(x, s=s, f=f, target=target):
            qq = q.copy()
            qq[s] = x
            return planner.fingertip_pose(qq, f)[:3, 3] - target

        sol = least_squares(residual, _clip(planner, start, s),
                            bounds=(planner.lower_limits[s], planner.upper_limits[s]), xtol=1e-8, ftol=1e-10,
                            max_nfev=60)  # a reachable place converges in ~20; an unreachable one would run on
        q[s] = sol.x
        worst = max(worst, float(np.linalg.norm(sol.fun)))
    return q, worst


@dataclass(frozen=True)
class RigidPose:
    q: np.ndarray  # (16,) joints that carry the object there with the contacts held
    object_pose: np.ndarray  # (4, 4) where the object is at q (it follows the thumb)
    position_error: float  # m, object_pose vs the goal
    rotation_error: float  # rad
    finger_residual: float  # m, the largest error of a contact fingertip from its place
    roll: float  # rad, the largest contact-fingertip roll about the palm y axis (rr_const's orientation term)

    @property
    def holds_contacts(self) -> bool:
        return self.finger_residual < 3e-4


def closest_rigid(planner: Planner, q0, object_pose0, goal, fingers, roll_max: float | None = None) -> RigidPose:
    """The object pose nearest ``goal`` (position, plus rotation weighted by ``ROTATION_LENGTH``) that grasp
    ``q0`` reaches with every contact held and, when ``roll_max`` is given (:func:`roll_limit`), every
    contact fingertip's roll within it; and the joints that carry it there.

    One bounded least-squares fit over the joints of all contact fingers, starting at the grasp: the goal
    error; each other contact fingertip's error from its place relative to the thumb tip, weighted by
    ``HOLD_WEIGHT``; and its roll beyond ``ROLL_MARGIN * roll_max``. Then :func:`follow_thumb` polishes the
    other fingers onto their places exactly where they can. A local fit: it finds the nearest such pose
    along the way from the grasp."""
    q0 = np.asarray(q0, dtype=float)
    object_pose0, goal = np.asarray(object_pose0, dtype=float), np.asarray(goal, dtype=float)
    thumb0_inv = np.linalg.inv(planner.fingertip_pose(q0, THUMB))
    others = [int(f) for f in fingers if f != THUMB]
    rel = {f: thumb0_inv @ planner.fingertip_pose(q0, f) for f in others}  # each fingertip's place, thumb frame
    idx = np.concatenate([np.arange(4 * f, 4 * f + 4) for f in [THUMB, *others]])
    R_goal_inv = goal[:3, :3].T
    roll_free = None if roll_max is None else ROLL_MARGIN * roll_max

    def residual(x):
        q = q0.copy()
        q[idx] = x
        thumb = planner.fingertip_pose(q, THUMB)
        T = thumb @ thumb0_inv @ object_pose0
        terms = [T[:3, 3] - goal[:3, 3], ROTATION_LENGTH * Rotation.from_matrix(R_goal_inv @ T[:3, :3]).as_rotvec()]
        for f in others:
            held, tip = thumb @ rel[f], planner.fingertip_pose(q, f)
            terms.append(HOLD_WEIGHT * (held[:3, 3] - tip[:3, 3]))
            if roll_free is not None:
                terms.append([ROLL_WEIGHT * max(0.0, abs(_roll(tip, held)) - roll_free)])
        return np.concatenate(terms)

    lo, hi = planner.lower_limits[idx], planner.upper_limits[idx]
    sol = least_squares(residual, np.clip(q0[idx], lo, hi), bounds=(lo, hi), xtol=1e-6, ftol=1e-8, max_nfev=100)
    fit = q0.copy()
    fit[idx] = sol.x
    q, finger_residual = follow_thumb(planner, q0, fit, fingers, start=fit)
    thumb = planner.fingertip_pose(q, THUMB)
    T = thumb @ thumb0_inv @ object_pose0
    rot = float(np.linalg.norm(Rotation.from_matrix(R_goal_inv @ T[:3, :3]).as_rotvec()))
    roll = max([abs(_roll(planner.fingertip_pose(q, f), thumb @ rel[f])) for f in others], default=0.0)
    return RigidPose(q, T, float(np.linalg.norm(T[:3, 3] - goal[:3, 3])), rot, finger_residual, roll)


def rigid_path(planner: Planner, q0, q_end, fingers, T: int) -> np.ndarray:
    """A (T+1, 16) joint trajectory from ``q0`` to ``q_end`` (e.g. :attr:`RigidPose.q`) that holds the
    contacts at every step, not just at the ends: all joints move linearly, then each other contact finger
    is re-solved from there to keep its place (:func:`follow_thumb`). Starting each solve from the linear
    joints keeps the fingers on the same of their redundant solutions as at the ends."""
    q0, q_end = np.asarray(q0, dtype=float), np.asarray(q_end, dtype=float)
    path = [q0.copy()]
    for t in range(1, T):
        q = q0 + (t / T) * (q_end - q0)
        q, _ = follow_thumb(planner, q0, q, fingers, start=q)
        path.append(q)
    path.append(q_end.copy())
    return np.array(path)


def finger_drift(planner: Planner, joint_traj: np.ndarray, fingers) -> dict[int, float]:
    """For each non-thumb finger in ``fingers``: the largest distance (m) along ``joint_traj`` between its
    fingertip and where it would be had it stayed in place relative to the thumb tip (rr_const's measure)."""
    tips = np.array([[planner.fingertip_pose(q, f) for f in range(4)] for q in np.atleast_2d(joint_traj)])
    thumb0_inv = np.linalg.inv(tips[0, THUMB])
    out = {}
    for f in fingers:
        if f == THUMB:
            continue
        rel = thumb0_inv @ tips[0, f]
        held = tips[:, THUMB] @ rel
        out[int(f)] = float(np.linalg.norm(held[:, :3, 3] - tips[:, f, :3, 3], axis=1).max())
    return out

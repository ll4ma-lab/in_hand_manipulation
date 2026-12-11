"""Rigid grasp kinematics (in_grasp.rigid) and the drift limit of rr_const, on the Allegro V5."""

from __future__ import annotations

import numpy as np
import pytest

from in_grasp.planner import PRESETS, drift_limit, wr_for_drift

pytest.importorskip("in_grasp._rr_const", reason="extension modules not built: uv sync")

from in_grasp import Planner  # noqa: E402
from in_grasp.kinematics import THUMB, pose_error  # noqa: E402
from in_grasp.planner import Request  # noqa: E402
from in_grasp.rigid import closest_rigid, finger_drift, follow_thumb, rigid_path, roll_limit  # noqa: E402

FINGERS = [0, 1, 3]


@pytest.fixture(scope="module")
def planner():
    return Planner()


@pytest.fixture(scope="module")
def grasp(planner):
    """Mid-range joints (index, middle and thumb in contact) and an object at the fingertips' centroid."""
    rng = np.random.default_rng(3)
    lo, hi = planner.lower_limits, planner.upper_limits
    q0 = lo + (0.4 + 0.2 * rng.random(16)) * (hi - lo)
    T0 = np.eye(4)
    T0[:3, 3] = np.mean([planner.fingertip_pose(q0, f)[:3, 3] for f in FINGERS], axis=0)
    return q0, T0


def _thumb_step(q0, step, seed=0):
    q = q0.copy()
    q[12:16] += np.random.default_rng(seed).uniform(-step, step, 4)
    return q


def test_drift_limit_of_balas_preset_and_round_trip():
    assert drift_limit(PRESETS["rr"][1]) == pytest.approx(0.04472, abs=1e-5)  # his rr: 44.7 mm
    assert drift_limit(wr_for_drift(0.005)) == pytest.approx(0.005)
    assert drift_limit(0.0) == float("inf")
    assert roll_limit(PRESETS["rr"][0]) == pytest.approx(0.316, abs=1e-3) and roll_limit(0.0) is None
    with pytest.raises(ValueError):
        wr_for_drift(0.0)


def test_follow_thumb_keeps_the_fingertips_in_place(planner, grasp):
    q0, _ = grasp
    q, residual = follow_thumb(planner, q0, _thumb_step(q0, 0.05), FINGERS)
    assert residual < 1e-6
    assert (q >= planner.lower_limits - 1e-12).all() and (q <= planner.upper_limits + 1e-12).all()
    assert finger_drift(planner, np.stack([q0, q]), FINGERS)[0] < 1e-6
    np.testing.assert_array_equal(q[8:12], q0[8:12])  # the ring finger isn't in contact: untouched


def test_follow_thumb_reports_what_the_fingers_cant_reach(planner, grasp):
    q0, _ = grasp
    small = follow_thumb(planner, q0, _thumb_step(q0, 0.05), FINGERS)[1]
    big = follow_thumb(planner, q0, np.clip(_thumb_step(q0, 1.5, seed=1), planner.lower_limits,
                                            planner.upper_limits), FINGERS)[1]
    assert big > 1e-3 > small


def test_closest_rigid_reaches_a_goal_the_fingers_can_follow(planner, grasp):
    q0, T0 = grasp
    q1, _ = follow_thumb(planner, q0, _thumb_step(q0, 0.08, seed=2), FINGERS)
    goal = planner.fingertip_pose(q1, THUMB) @ np.linalg.inv(planner.fingertip_pose(q0, THUMB)) @ T0
    assert np.linalg.norm(goal[:3, 3] - T0[:3, 3]) > 0.002  # it does move
    rigid = closest_rigid(planner, q0, T0, goal, FINGERS, roll_limit(PRESETS["rr"][0]))
    assert rigid.holds_contacts and rigid.position_error < 5e-4 and rigid.rotation_error < np.radians(0.5)


def test_closest_rigid_stops_where_the_contacts_would_break(planner, grasp):
    q0, T0 = grasp
    goal = T0.copy()
    goal[:3, 3] += [0.0, 0.0, 0.2]  # 20 cm away: out of any grasp's reach
    rigid = closest_rigid(planner, q0, T0, goal, FINGERS)
    assert rigid.holds_contacts and rigid.position_error > 0.1
    assert finger_drift(planner, np.stack([q0, rigid.q]), FINGERS)[0] < 3e-4


def test_rigid_path_holds_the_contacts_at_every_step(planner, grasp):
    q0, T0 = grasp
    q1, _ = follow_thumb(planner, q0, _thumb_step(q0, 0.15, seed=4), FINGERS)
    path = rigid_path(planner, q0, q1, FINGERS, T=10)
    assert path.shape == (11, 16)
    np.testing.assert_array_equal(path[0], q0)
    np.testing.assert_array_equal(path[-1], q1)
    assert max(finger_drift(planner, path, FINGERS).values()) < 1e-5


def test_finger_drift_measures_a_finger_leaving_its_place(planner, grasp):
    q0, _ = grasp
    q = q0.copy()
    q[1] += 0.2  # index flexes; the thumb (and so the object) stays
    drift = finger_drift(planner, np.stack([q0, q]), FINGERS)
    moved = np.linalg.norm(planner.fingertip_pose(q, 0)[:3, 3] - planner.fingertip_pose(q0, 0)[:3, 3])
    assert drift[0] == pytest.approx(moved) and drift[1] == pytest.approx(0.0, abs=1e-12) and THUMB not in drift


def test_a_drift_limit_bounds_the_plan(planner, grasp):
    """rr_const with wr from a 5 mm drift limit keeps every contact fingertip within 5 mm of its place,
    on a goal far past what the contacts allow (with Bala's rr weights the fingers drift several cm)."""
    q0, T0 = grasp
    goal = T0.copy()
    goal[:3, 3] += [0.0, 0.03, 0.0]
    w = list(PRESETS["rr"])
    w[1] = wr_for_drift(0.005)
    from in_grasp import plan_two_stage

    _, res = plan_two_stage(planner, Request(q0, T0, goal, weights=w, fingers=FINGERS))
    assert res.feasible
    assert max(finger_drift(planner, res.joint_traj, FINGERS).values()) <= 0.005 + 1e-4


def test_the_rigid_seed_plans_with_the_contacts_held(planner, grasp):
    q0, T0 = grasp
    goal = T0.copy()
    goal[:3, 3] += [0.0, 0.0, 0.01]
    w = list(PRESETS["rr"])
    w[1] = wr_for_drift(0.002)
    rigid = closest_rigid(planner, q0, T0, goal, FINGERS, roll_limit(w[0]))
    path = rigid_path(planner, q0, rigid.q, FINGERS, T=10)
    res = planner.plan(Request(q0, T0, goal, weights=w, fingers=FINGERS, initial_jtraj=path))
    assert res.feasible and max(finger_drift(planner, res.joint_traj, FINGERS).values()) <= 0.002 + 1e-4
    # it moves the object toward the goal (Bala's objective trades position and rotation its own way, so
    # it needn't end exactly at the fit's nearest pose)
    assert pose_error(res.final_object_pose, goal)[0] < 0.75 * pose_error(T0, goal)[0]

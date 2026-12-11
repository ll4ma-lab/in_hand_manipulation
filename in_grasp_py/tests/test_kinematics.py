import numpy as np
import pytest

from in_grasp.hand import ALLEGRO_V4_BALA
from in_grasp.data import load_joint_trajectory, load_replay_goals
from in_grasp.kinematics import (
    HandModel,
    THUMB,
    matrix_to_pose6,
    pose6_to_matrix,
    pose_error,
)


@pytest.fixture(scope="module")
def hand():
    return HandModel(ALLEGRO_V4_BALA)


def test_pose6_round_trip():
    pose = np.array([0.1, -0.02, 0.05, 0.3, -0.4, 1.2])
    np.testing.assert_allclose(matrix_to_pose6(pose6_to_matrix(pose)), pose, atol=1e-12)


def test_palm_root_transform_matches_urdf_mount_joint(hand):
    # allegro_mount -> palm_link: xyz (0.065, 0, 0.0275), rpy (0, 1.57, 0)
    mount_T_palm = pose6_to_matrix([0.065, 0.0, 0.0275, 0.0, 1.57, 0.0])
    np.testing.assert_allclose(hand.palm_T_root(), np.linalg.inv(mount_T_palm), atol=1e-9)


def test_object_trajectory_starts_at_initial_pose(hand):
    goal = load_replay_goals("relaxed-rigidity")[0]
    q = load_joint_trajectory("relaxed-rigidity", goal.traj_file)
    T0 = pose6_to_matrix(goal.initial_pose)
    T = hand.object_trajectory(q[[0, -1]], T0)
    np.testing.assert_allclose(T[0], T0, atol=1e-12)


def test_fk_reproduces_recorded_reached_poses(hand):
    """The planner's object-follows-thumb rule, applied with this URDF, must
    reproduce the 'reached' poses Bala recorded for every relaxed-rigidity goal.
    Checks URDF, joint order, palm frame and Euler convention in one go."""
    worst_p, worst_r = 0.0, 0.0
    for goal in load_replay_goals("relaxed-rigidity"):
        q = load_joint_trajectory("relaxed-rigidity", goal.traj_file)
        T_end = hand.object_trajectory(q[[0, -1]], pose6_to_matrix(goal.initial_pose), THUMB)[-1]
        dp, dr = pose_error(T_end, pose6_to_matrix(goal.reached_pose))
        worst_p, worst_r = max(worst_p, dp), max(worst_r, dr)
    assert worst_p < 1e-6 and worst_r < 1e-5, (worst_p, worst_r)

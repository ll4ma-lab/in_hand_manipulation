import numpy as np
import pytest

from in_grasp.data import REPLAY_METHODS, load_goal_poses, load_joint_trajectory, load_replay_goals


@pytest.mark.parametrize("method", REPLAY_METHODS)
def test_replay_index_rows_match_goal_poses(method):
    goals, replay = load_goal_poses(method), load_replay_goals(method)
    assert len(goals) == len(replay) == 100
    for g, r in zip(goals, replay):
        assert g.name == r.name
        np.testing.assert_array_equal(g.grasp, r.grasp)
        np.testing.assert_array_equal(g.initial_pose, r.initial_pose)
        np.testing.assert_array_equal(g.desired_pose, r.desired_pose)


def test_relaxed_rigidity_trajectories_start_at_the_grasp():
    for goal in load_replay_goals("relaxed-rigidity"):
        q = load_joint_trajectory("relaxed-rigidity", goal.traj_file)
        assert q.shape == (100, 16)
        np.testing.assert_allclose(q[0], goal.grasp, atol=1e-9)

"""The grasp library's goal-pose search (in_grasp.grasp_library): numpy only, synthetic poses and grasps."""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from conftest import write_synthetic_grasps
from in_grasp.grasp_library import ROT_AXIS, ROT_FULL, ROT_NONE, GraspLibrary, category_name, search_library
from in_grasp.grasps import GraspSet

COM = np.array([0.001, -0.002, 0.003])
SIGMA_POS, SIGMA_ROT = 0.005, np.radians(15.0)


def random_poses(n: int = 500, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    T = np.tile(np.eye(4), (n, 1, 1))
    T[:, :3, :3] = Rotation.random(n, random_state=seed).as_matrix()
    T[:, :3, 3] = rng.uniform(-0.05, 0.05, (n, 3)) + [0.1, 0.0, 0.0]
    return T


def test_a_library_pose_as_the_goal_is_the_first_candidate():
    T = random_poses()
    res = search_library(T, COM, T[42], SIGMA_POS, SIGMA_ROT, 2.0)
    assert res.candidates[0] == 42 and res.d[42] < 1e-6 and res.nearest == 42
    assert np.all(np.diff(res.d[res.candidates]) >= 0)  # nearest first
    assert np.all(res.d[res.candidates] <= 2.0)


def test_a_goal_out_of_reach_has_no_candidates_but_a_nearest_grasp():
    T = random_poses()
    goal = np.eye(4)
    goal[:3, 3] = (1.0, 1.0, 1.0)
    res = search_library(T, COM, goal, SIGMA_POS, SIGMA_ROT, 2.0)
    assert len(res.candidates) == 0 and res.nearest == int(np.argmin(res.d))


def test_distance_combines_position_and_rotation_in_standard_deviations():
    T = random_poses(1)
    goal = T[0].copy()
    goal[:3, :3] = goal[:3, :3] @ Rotation.from_rotvec([0.0, 0.0, SIGMA_ROT]).as_matrix()  # 1 σ of rotation
    goal[:3, 3] = (T[0, :3, :3] @ COM + T[0, :3, 3]) - goal[:3, :3] @ COM + [0.0, 0.0, SIGMA_POS]  # 1 σ of COM motion
    res = search_library(T, COM, goal, SIGMA_POS, SIGMA_ROT, 2.0)
    np.testing.assert_allclose(res.dpos[0], SIGMA_POS, atol=1e-9)
    np.testing.assert_allclose(res.drot[0], SIGMA_ROT, atol=1e-9)
    np.testing.assert_allclose(res.d[0], np.sqrt(2.0), atol=1e-9)
    assert len(search_library(T, COM, goal, SIGMA_POS, SIGMA_ROT, 1.4).candidates) == 0


def test_axis_mode_ignores_spins_about_the_object_z_axis():
    T = random_poses()
    goal = T[7].copy()
    goal[:3, :3] = goal[:3, :3] @ Rotation.from_rotvec([0.0, 0.0, 1.3]).as_matrix()
    goal[:3, 3] = (T[7, :3, :3] @ COM + T[7, :3, 3]) - goal[:3, :3] @ COM  # same centre of mass
    full = search_library(T, COM, goal, SIGMA_POS, SIGMA_ROT, 2.0, ROT_FULL)
    axis = search_library(T, COM, goal, SIGMA_POS, SIGMA_ROT, 2.0, ROT_AXIS)
    np.testing.assert_allclose(full.drot[7], 1.3, atol=1e-9)
    assert 7 not in full.candidates and axis.candidates[0] == 7 and axis.d[7] < 1e-6
    assert search_library(T, COM, goal, SIGMA_POS, SIGMA_ROT, 2.0, ROT_NONE).drot.max() == 0.0


def test_the_mask_limits_the_search():
    T = random_poses()
    res = search_library(T, COM, T[3], SIGMA_POS, SIGMA_ROT, 2.0, mask=np.arange(len(T)) != 3)
    assert 3 not in res.candidates and res.nearest != 3
    none = search_library(T, COM, T[3], SIGMA_POS, SIGMA_ROT, 2.0, mask=np.zeros(len(T), dtype=bool))
    assert len(none.candidates) == 0 and none.nearest is None


def test_the_library_merges_grasp_sets_and_labels_grasp_types(tmp_path, sphere_mesh):
    a = GraspSet.load(write_synthetic_grasps(tmp_path / "a.npz", sphere_mesh, n=3))
    b = GraspSet.load(write_synthetic_grasps(tmp_path / "b.npz", sphere_mesh, n=2))
    b.palm_contact[:] = True
    empty = GraspSet.load(write_synthetic_grasps(tmp_path / "c.npz", sphere_mesh, n=1))
    empty_view = GraspSet(empty.path, empty.meta, *(x[:0] for x in (empty.q, empty.object_pose, empty.fingers,
                          empty.contact_finger, empty.contact_pos, empty.contact_normal)))
    lib = GraspLibrary({"a": a, "b": b, "empty": empty_view}, COM)
    assert len(lib) == 5 and lib.names == ["a", "b"]
    # synthetic sets: index+middle+thumb, with the last grasp of a set using all four fingers
    assert list(lib.category) == ["3f", "3f", "4f", "3f+palm", "4f+palm"]
    assert category_name(4, True) == "4f+palm"
    gs, j = lib.locate(3)
    assert gs is b and j == 0
    np.testing.assert_array_equal(lib.object_pose[3], b.object_pose[0])
    np.testing.assert_allclose(lib.com[3], b.object_pose[0, :3, :3] @ COM + b.object_pose[0, :3, 3])
    np.testing.assert_array_equal(lib.epsilon, np.concatenate([a.metrics["epsilon"], b.metrics["epsilon"]]))
    # a and b are drawn with the same seed: their first grasps share a pose, the rest differ (other contacts)
    assert lib.n_poses == 4 and lib.pose_group[0] == lib.pose_group[3]

    res = lib.search(a.object_pose[1], SIGMA_POS, SIGMA_ROT, 2.0)
    assert res.candidates[0] == 1
    palm_only = lib.search(a.object_pose[1], SIGMA_POS, SIGMA_ROT, 100.0, categories={"3f+palm", "4f+palm"})
    assert set(palm_only.candidates) <= {3, 4}
    R = lib.mean_pose()[:3, :3]
    np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-9)


def test_grasp_sets_keep_the_palm_flag(tmp_path, sphere_mesh):
    gs = GraspSet.load(write_synthetic_grasps(tmp_path / "g.npz", sphere_mesh, n=3))
    assert gs.palm_contact.dtype == bool and gs.palm_contact.shape == (3,) and not gs.palm_contact.any()

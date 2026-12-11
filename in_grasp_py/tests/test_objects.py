import warnings

import numpy as np
import pytest

from in_grasp.data import REPLAY_METHODS, load_goal_poses
from in_grasp.kinematics import pose6_to_matrix
from in_grasp.objects import (
    YCB_MESHES,
    placements,
    base_name,
    load_object_mesh,
    mesh_placement,
    placement_entry,
)
from in_grasp.paths import ycb_root

needs_ycb = pytest.mark.skipif(not ycb_root().is_dir(), reason="YCB meshes not downloaded (uv run in-grasp-fetch-ycb)")


def test_every_benchmark_object_has_a_ycb_mapping():
    names = {base_name(g.name) for g in load_goal_poses("relaxed-rigidity")}
    assert names <= set(YCB_MESHES), names - set(YCB_MESHES)


@needs_ycb
@pytest.mark.parametrize("name", sorted(YCB_MESHES))
def test_object_mesh_loads(name):
    mesh = load_object_mesh(name, textured=False)
    assert mesh is not None and len(mesh.faces) > 1000


@pytest.mark.parametrize("method", REPLAY_METHODS)
def test_every_grasp_has_a_fitted_placement(method):
    for g in load_goal_poses(method):
        assert placement_entry(g.name, g.grasp) is not None, (method, g.row, g.name)


def test_fitted_placements_touch_without_penetrating():
    """M7 targets: contacting fingertips on the surface, no hand primitive inside the mesh."""
    entries = placements()
    assert len(entries) == 21  # 2 grasps per object, plus Fork's relaxed-position variant
    for p in entries:
        key = (p["object"], p["grasp"])
        assert max(abs(e) for e in p["contact_error_mm"].values()) <= 3.0, key
        assert p["max_penetration_mm"] <= 2.0, key


def test_mesh_placement_uses_the_fit():
    g = load_goal_poses("relaxed-rigidity")[80]
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        T = mesh_placement(g.name, g.grasp)
    np.testing.assert_allclose(T, pose6_to_matrix(placement_entry(g.name, g.grasp)["mesh_pose"]))

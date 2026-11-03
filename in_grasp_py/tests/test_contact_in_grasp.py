"""Bala's gait-time in-grasp step, ported with the workspace term fixed (MIGRATION.md M8, G3)."""

import numpy as np
import pytest

from in_grasp.gait_data import available_gait_runs, load_gait_run
from in_grasp.paths import snopt_library
from in_grasp.planner import SolverOptions

pytest.importorskip("in_grasp._finger_gait", reason="gait module not built (needs fcl and octomap)")
if not available_gait_runs():
    pytest.skip("YCB meshes for the gait objects not available", allow_module_level=True)

from in_grasp.contact_in_grasp import ContactInGrasp  # noqa: E402
from in_grasp.kinematics import HandModel  # noqa: E402

SNOPT_LIB = snopt_library()


@pytest.fixture(scope="module")
def planner():
    return ContactInGrasp()


@pytest.fixture(scope="module")
def before():
    """His banana run, just before its first in-grasp step (after the first round of relocations)."""
    run = load_gait_run("banana", 0)
    k = next(n for n, s in enumerate(run.steps) if s.kind == "in_grasp")
    return run.steps[k - 1].state


def test_distance_grid_binding_matches_python(planner):
    g = planner.grids[0]
    cpp = planner._ext.DistanceGrid(g.origin, g.pitch, g.values)
    rng = np.random.default_rng(0)
    lo, hi = g.origin, g.origin + g.pitch * (np.array(g.values.shape) - 1)
    for p in rng.uniform(lo, hi, size=(20, 3)):
        assert cpp.eval(p)[0] == pytest.approx(g(p[None])[0], abs=1e-6)


@pytest.mark.parametrize(
    "solver", ["ipopt", pytest.param("snopt", marks=pytest.mark.skipif(not SNOPT_LIB, reason="needs SNOPT"))]
)
def test_targets_move_toward_the_workspaces(planner, before, solver):
    res = planner.plan(
        before.joints, before.object_pose, before.targets, T=10,
        options=SolverOptions(solver=solver, snopt_library=SNOPT_LIB, time_limit=30),
    )  # fmt: skip
    assert res.joint_traj.shape == (11, 16)
    np.testing.assert_array_equal(res.joint_traj[0], before.joints)
    assert res.feasible
    assert res.workspace_distance_start > 0.03
    assert res.workspace_distance_end < 0.6 * res.workspace_distance_start
    # The object stays rigid with the thumb (his object model).
    hand = HandModel()
    expected = hand.object_trajectory(res.joint_traj[[0, -1]], before.object_pose)[-1]
    np.testing.assert_allclose(res.final_object_pose, expected, atol=1e-6)


def test_request_validation(planner, before):
    with pytest.raises(ValueError, match="unique ids"):
        planner.plan(before.joints, before.object_pose, before.targets, fingers=(0, 0, 3))
    with pytest.raises(ValueError, match="T must be"):
        planner.plan(before.joints, before.object_pose, before.targets, T=0)

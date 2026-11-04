"""Port of the kinematic relocation his recorded gait runs used (MIGRATION.md M8, G4)."""

import numpy as np
import pytest

from in_grasp.gait_data import available_gait_runs, load_gait_run
from in_grasp.paths import snopt_library
from in_grasp.planner import SolverOptions

pytest.importorskip("in_grasp._finger_gait", reason="gait module not built (needs fcl and octomap)")
if not available_gait_runs():
    pytest.skip("YCB meshes for the gait objects not available", allow_module_level=True)

from in_grasp.kinematics import HandModel  # noqa: E402
from in_grasp.relocation import KinematicRelocation  # noqa: E402

SNOPT_LIB = snopt_library()


@pytest.fixture(scope="module")
def kr():
    return KinematicRelocation()


def stability(hand, q):
    t = hand.tip_transforms(q)[:, :3, 3]
    return abs(0.5 * (t[0, 1] + t[1, 1]) - t[3, 1])


@pytest.mark.parametrize(
    "solver", ["ipopt", pytest.param("snopt", marks=pytest.mark.skipif(not SNOPT_LIB, reason="needs SNOPT"))]
)
def test_only_the_finger_moves_and_results_are_consistent(kr, solver):
    run = load_gait_run("banana", 0)
    q, hand = run.start.joints, HandModel()
    for f in range(4):
        r = kr.plan(q, f, run.start.targets[f], SolverOptions(solver=solver, snopt_library=SNOPT_LIB, time_limit=30))
        others = [j for j in range(16) if j // 4 != f]
        np.testing.assert_allclose(r.joints[others], q[others])
        np.testing.assert_allclose(r.final_tip, hand.tip_transforms(r.joints)[f, :3, 3], atol=1e-9)
        assert r.final_cost == pytest.approx(np.abs(run.start.targets[f] - r.final_tip).sum())
        assert r.stability == pytest.approx(stability(hand, r.joints), abs=1e-9)


@pytest.mark.skipif(not SNOPT_LIB, reason="needs SNOPT")
def test_snopt_stops_at_his_violated_stability_constraint(kr):
    # Every recorded start violates his 1 mm bound and his constraint gradient is zero there;
    # SNOPT 7.5 reports the infeasibility (INFO 13) without moving the finger (MIGRATION.md G4).
    run = load_gait_run("banana", 0)
    r = kr.plan(run.start.joints, 2, run.start.targets[2], SolverOptions(solver="snopt", snopt_library=SNOPT_LIB))
    assert r.solver_status == 13 and not r.feasible
    np.testing.assert_allclose(r.joints, run.start.joints)


def test_validation(kr):
    q = load_gait_run("banana", 0).start.joints
    with pytest.raises(ValueError, match="finger must be"):
        kr.plan(q, 4, np.zeros(3))
    with pytest.raises(ValueError, match="16 entries"):
        kr.plan(q[:8], 0, np.zeros(3))

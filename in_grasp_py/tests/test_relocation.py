"""Bala's 2018 finger relocation (MIGRATION.md M8, G2), on the start of his banana gait run."""

import numpy as np
import pytest

from in_grasp.gait_data import available_gait_runs, load_gait_run
from in_grasp.paths import snopt_library, ycb_root
from in_grasp.planner import SolverOptions

pytest.importorskip("in_grasp._finger_gait", reason="gait module not built (needs fcl and octomap)")
if not available_gait_runs():
    pytest.skip("YCB meshes for the gait objects not available", allow_module_level=True)

from in_grasp.collision import BALA_LINKS, HandCollision  # noqa: E402
from in_grasp.relocation import FingerRelocation  # noqa: E402

SNOPT_LIB = snopt_library()
needs_snopt = pytest.mark.skipif(not SNOPT_LIB, reason="needs SNOPT (scripts/build_snopt.sh)")
T = 10


@pytest.fixture(scope="module")
def run():
    return load_gait_run("banana", 0)


@pytest.fixture(scope="module")
def mesh(run):
    return ycb_root() / run.ycb_id / "google_16k" / "nontextured.stl"


@pytest.fixture(scope="module")
def relocation(run, mesh):
    r = FingerRelocation()
    r.set_object(mesh, run.start.object_pose)
    return r


@needs_snopt
@pytest.mark.parametrize("finger", [0, 3])
def test_relocation_moves_the_finger_toward_its_target(run, mesh, relocation, finger):
    q0, target = run.start.joints, run.start.targets[finger]
    res = relocation.plan(q0, finger, target, T=T, options=SolverOptions(solver="snopt", snopt_library=SNOPT_LIB))
    assert res.converged and res.feasible
    assert res.joint_traj.shape == (T + 1, 16)
    np.testing.assert_array_equal(res.joint_traj[0], q0)
    others = [j for j in range(16) if j // 4 != finger]
    np.testing.assert_array_equal(res.joint_traj[:, others], np.tile(q0[others], (T + 1, 1)))
    start = np.linalg.norm(relocation.fingertip(q0, finger) - target)
    assert np.linalg.norm(res.final_tip - target) < start - 0.005

    # His constraints, checked with the same collision layer: the finger's links clear of the object
    # for steps 3..T-3 (joint_traj rows 4..T-2), and the tip in contact at the end.
    hc = HandCollision()
    hc.set_object(mesh, run.start.object_pose)
    links = [finger * 3 + i for i in range(3)]
    for row in range(4, T - 1):
        assert min(d for d, _, _ in hc.distances(res.joint_traj[row], links)) > -1e-3, row
    tip = BALA_LINKS.index(("index", "middle", "ring", "thumb")[finger] + "_tip")
    assert hc.distances(res.joint_traj[-1], [tip])[0][0] <= 1e-4


def test_request_validation(run, relocation):
    with pytest.raises(ValueError, match="finger must be in 0..3"):
        relocation.plan(run.start.joints, 4, run.start.targets[0])
    with pytest.raises(ValueError, match="16 entries"):
        relocation.plan(run.start.joints[:15], 0, run.start.targets[0])
    with pytest.raises(ValueError, match="solver must be"):
        relocation.plan(run.start.joints, 0, run.start.targets[0], options=SolverOptions(solver="cplex"))


def test_ipopt_runs(run, relocation):
    """IPOPT is available but struggles with his non-smooth constraints; it must still return."""
    res = relocation.plan(run.start.joints, 0, run.start.targets[0], T=T, options=SolverOptions(solver="ipopt", time_limit=2.0))
    assert res.solver == "ipopt" and res.joint_traj.shape == (T + 1, 16)

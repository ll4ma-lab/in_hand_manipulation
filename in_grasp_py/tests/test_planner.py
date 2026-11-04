"""The C++ planner through the Python API (MIGRATION.md M3).

Needs the extension modules: ``pip install --no-build-isolation -e in_grasp_py``.
"""

import dataclasses
import threading

import numpy as np
import pytest

from in_grasp import PRESETS, VARIANTS, Config, Planner, Request, SolverOptions, plan_two_stage
from in_grasp.data import load_goal_poses
from in_grasp.kinematics import JOINT_NAMES, HandModel, pose_error
from in_grasp.planner import load_variant

pytest.importorskip(
    "in_grasp._rr_const", reason="extension modules not built: pip install --no-build-isolation -e in_grasp_py"
)

# relaxed-rigidity.csv rows: Apple, Jello, Fork, Plane, Spatula
SOLVE_ROWS = (0, 20, 40, 60, 80)


@pytest.fixture(scope="module")
def planners():
    return {v: Planner(variant=v) for v in VARIANTS}


@pytest.fixture(scope="module")
def planner(planners):
    return planners["rr_const"]


@pytest.fixture(scope="module")
def hand():
    return HandModel()


@pytest.fixture(scope="module")
def goals():
    return load_goal_poses("relaxed-rigidity")


@pytest.fixture(scope="module")
def request0(goals):
    return Request.from_goal(goals[0], weights=PRESETS["rr"])


@pytest.fixture(scope="module")
def plan0(planner, request0):
    return plan_two_stage(planner, request0)


def test_variant_modules(planners):
    for v, p in planners.items():
        assert load_variant(v).VARIANT == v
        assert p.variant == v


def test_unknown_variant():
    with pytest.raises(ValueError, match="unknown variant"):
        Planner(variant="nope")


def test_missing_urdf(tmp_path):
    with pytest.raises(FileNotFoundError):
        Planner(Config(urdf_path=tmp_path / "missing.urdf"))


@pytest.mark.parametrize(
    "change, message",
    [
        ({"init_joints": np.zeros(15)}, "init_joints must have 16"),
        ({"rigid_finger": 2}, "rigid_finger must be 3"),
        ({"fingers": ()}, "1..4 finger ids"),
        ({"fingers": (0, 1)}, "must include the rigid finger"),
        ({"fingers": (0, 0, 3)}, "unique"),
        ({"fingers": (0, 4, 3)}, "in 0..3"),
        ({"weights": (1.0, 1.0, 1.0, 1.0)}, "at least 5 entries"),
        ({"T": 0}, "T must be >= 1"),
        ({"final_joints": np.zeros(15)}, "final_joints"),
        ({"initial_jtraj": np.zeros((11, 15))}, "16 columns"),
        ({"object_pose": np.eye(3)}, r"object_pose must have shape \(4, 4\)"),
        ({"desired_object_pose": np.zeros(6)}, r"desired_object_pose must have shape \(4, 4\)"),
    ],
)
def test_request_validation(planner, request0, change, message):
    bad = dataclasses.replace(request0, **change)
    with pytest.raises(ValueError, match=message):
        planner.validate(bad)
    with pytest.raises(ValueError, match=message):
        planner.plan(bad)


def test_valid_request_passes_validation(planner, request0):
    planner.validate(request0)


def test_solver_validation(planner, request0):
    with pytest.raises(ValueError, match="solver must be"):
        planner.validate(request0, SolverOptions(solver="cplex"))
    message = "needs snopt_library" if planner.has_snopt else "built without SNOPT"
    with pytest.raises(ValueError, match=message):
        planner.validate(request0, SolverOptions(solver="snopt", snopt_library=None))


def test_joint_limits_match_urdf(planner, hand):
    joints = hand.urdf.joint_map
    np.testing.assert_allclose(planner.lower_limits, [joints[n].limit.lower for n in JOINT_NAMES])
    np.testing.assert_allclose(planner.upper_limits, [joints[n].limit.upper for n in JOINT_NAMES])


def test_cpp_fk_matches_python_fk(planner, hand, goals):
    """KDL (planner) and yourdfpy (viewer) load the same URDF; their fingertips must agree."""
    rng = np.random.default_rng(0)
    qs = [rng.uniform(planner.lower_limits, planner.upper_limits) for _ in range(20)]
    qs += [g.grasp for g in goals[::10]]
    for q in qs:
        for f in range(4):
            np.testing.assert_allclose(planner.fingertip_pose(q, f), hand.tip_transform(q, f), atol=1e-6)


def test_result_shapes_and_fixed_joints(plan0, request0):
    first, res = plan0
    assert first.joint_traj.shape == (2, 16)
    assert res.joint_traj.shape == (request0.T + 1, 16)
    assert res.obj_traj.shape == (request0.T + 1, 4, 4)
    np.testing.assert_array_equal(res.joint_traj[0], request0.init_joints)
    # finger 2 (ring) isn't in the request's fingers, so it doesn't move
    assert 2 not in request0.fingers
    np.testing.assert_array_equal(res.joint_traj[:, 8:12], np.tile(request0.init_joints[8:12], (11, 1)))


def test_obj_traj_follows_thumb_rule(plan0, request0, hand, planner):
    _, res = plan0
    np.testing.assert_allclose(res.obj_traj[0], request0.object_pose, atol=1e-9)
    np.testing.assert_allclose(res.final_object_pose, res.obj_traj[-1], atol=1e-12)
    expected = hand.object_trajectory(res.joint_traj, request0.object_pose)
    np.testing.assert_allclose(res.obj_traj, expected, atol=1e-6)
    assert np.all(res.joint_traj >= planner.lower_limits - 1e-9)
    assert np.all(res.joint_traj <= planner.upper_limits + 1e-9)


@pytest.mark.parametrize("variant", VARIANTS)
@pytest.mark.parametrize("fingers", [(0, 1, 3), (0, 1, 2, 3)])
def test_finger_index_fix_is_a_noop_on_benchmark_finger_sets(planners, request0, variant, fingers):
    """For these finger sets, position in `fingers` equals finger id for every non-rigid finger,
    so the old (by position) and fixed (by id) offset layouts must plan the same trajectory."""
    req = dataclasses.replace(request0, fingers=fingers, T=3)
    fixed = planners[variant].plan(req)
    legacy = planners[variant].plan(dataclasses.replace(req, legacy_finger_offsets=True))
    np.testing.assert_array_equal(fixed.joint_traj, legacy.joint_traj)


def test_finger_index_fix_matters_when_ids_skip(planner, request0):
    """With fingers (0, 2, 3), the old layout gives the ring finger the thumb's offset."""
    req = dataclasses.replace(request0, fingers=(0, 2, 3), T=3)
    fixed = planner.plan(req)
    legacy = planner.plan(dataclasses.replace(req, legacy_finger_offsets=True))
    assert np.abs(fixed.joint_traj - legacy.joint_traj).max() > 1e-3


@pytest.mark.parametrize("row", SOLVE_ROWS)
def test_ipopt_solves_benchmark_goal(planner, goals, row):
    req = Request.from_goal(goals[row], weights=PRESETS["rr"])
    first, res = plan_two_stage(planner, req, SolverOptions(solver="ipopt"))
    assert res.solver == "ipopt" and res.variant == "rr_const"
    assert first.solver_status == 0 and res.solver_status == 0  # Solve_Succeeded
    assert res.feasible and res.max_constraint_violation <= 1e-4
    assert res.final_cost < res.initial_cost
    p0, _ = pose_error(res.obj_traj[0], req.desired_object_pose)
    pf, rf = pose_error(res.final_object_pose, req.desired_object_pose)
    assert pf < 0.25 * p0 and pf < 5e-3 and rf < np.radians(5), (goals[row].name, p0, pf, np.degrees(rf))


def test_rr_cost_solves_goal0(planners, request0):
    """rr_cost often ends with IPOPT status -3/-1 on the benchmark (MIGRATION.md M3), but the plan
    it returns is feasible and close to the goal; check that rather than the status."""
    _, res = plan_two_stage(planners["rr_cost"], request0, SolverOptions(solver="ipopt"))
    assert res.feasible
    p0, _ = pose_error(res.obj_traj[0], request0.desired_object_pose)
    pf, _ = pose_error(res.final_object_pose, request0.desired_object_pose)
    assert pf < 0.25 * p0


def test_plans_from_threads_match_sequential(planner, request0):
    """Solves release the GIL; the module lock serializes them."""
    req = dataclasses.replace(request0, T=2)
    expected = planner.plan(req).joint_traj
    results = [None] * 3

    def run(i):
        results[i] = planner.plan(req).joint_traj

    threads = [threading.Thread(target=run, args=(i,)) for i in range(3)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    for r in results:
        np.testing.assert_array_equal(r, expected)

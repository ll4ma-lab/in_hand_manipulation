"""SNOPT through pagmo_plugins_nonfree (MIGRATION.md M5). Skipped unless the package was built with
the plugin and libsnopt7_c_ppnf.so exists (scripts/build_snopt.sh, or IN_GRASP_SNOPT_LIB)."""

import os

import numpy as np
import pytest

from in_grasp.hand import ALLEGRO_V4_BALA
from in_grasp import PRESETS, Planner, Request, SolverOptions, plan_two_stage
from in_grasp.bench import REFERENCE, read_csv, run
from in_grasp.data import load_goal_poses
from in_grasp.kinematics import pose_error
from in_grasp.paths import snopt_library

pytest.importorskip(
    "in_grasp._rr_const", reason="extension modules not built: uv sync"
)
SNOPT_LIB = snopt_library() or ""
if not (Planner(variant="rr_const", hand=ALLEGRO_V4_BALA).has_snopt and os.path.isfile(SNOPT_LIB)):
    pytest.skip(
        "needs SNOPT: scripts/build_snopt.sh, IN_GRASP_SNOPT_LIB", allow_module_level=True
    )


def snopt(**kwargs):
    return SolverOptions(solver="snopt", snopt_library=SNOPT_LIB, **kwargs)


# relaxed-rigidity agrees with Bala's rows to a few ulps; ik-rigid within 0.5 mm on 91% of goals.
@pytest.mark.parametrize("method, p_tol, o_tol", [("relaxed-rigidity", 1e-6, 1e-6), ("ik-rigid", 5e-4, 2e-3)])
def test_reproduces_bala_results(method, p_tol, o_tol):
    """The benchmark rows Bala recorded with SNOPT, goal for goal."""
    rows = [0, 20, 40, 60, 80]
    ours = run(method, options=snopt(), rows=rows)
    ref = [r for r in read_csv(REFERENCE) if r["method"] == method]
    for rec in ours:
        r = ref[rec["row"]]
        assert rec["P_err"] == pytest.approx(r["P_err"], abs=p_tol), (rec["row"], rec["Object"])
        assert rec["O_err"] == pytest.approx(r["O_err"], abs=o_tol), (rec["row"], rec["Object"])


def test_rr_const_needs_the_shift_under_snopt():
    """rr_const's squared rigidity inequalities make SNOPT stop at the start point; the default
    (shift for rr_const) solves it."""
    planner = Planner(variant="rr_const", hand=ALLEGRO_V4_BALA)
    req = Request.from_goal(load_goal_poses()[0], weights=PRESETS["rr"])
    p0, _ = pose_error(req.object_pose, req.desired_object_pose)

    _, res = plan_two_stage(planner, req, snopt())
    assert res.converged and res.feasible and res.solver == "snopt"
    assert pose_error(res.final_object_pose, req.desired_object_pose)[0] < 5e-3

    _, stalled = plan_two_stage(planner, req, snopt(shift_inequalities=False))
    assert pose_error(stalled.final_object_pose, req.desired_object_pose)[0] > 0.5 * p0


def test_extra_options_reach_snopt():
    planner = Planner(variant="rr_cost", hand=ALLEGRO_V4_BALA)
    req = Request.from_goal(load_goal_poses()[0], weights=PRESETS["rr"], T=10)
    res = planner.plan(req, snopt(integer_options={"Major iterations limit": 1}))
    assert res.solver_status == 32  # major iteration limit reached
    assert np.isfinite(res.final_cost)

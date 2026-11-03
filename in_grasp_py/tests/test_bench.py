"""Benchmark metrics and runner (MIGRATION.md M5)."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from in_grasp.bench import COLUMNS, METHODS, REFERENCE, compare, comparison_table, read_csv, run, write_csv
from in_grasp.data import load_goal_poses
from in_grasp.kinematics import pose6_to_matrix
from in_grasp.metrics import matrix_pose_err, pose_err, quat_norm


@pytest.fixture(scope="module")
def reference():
    return read_csv(REFERENCE)


def test_quat_norm_of_a_rotation():
    theta = 0.3
    q = Rotation.from_rotvec([0.0, 0.0, theta]).as_quat()
    assert quat_norm([0, 0, 0, 1], q) == pytest.approx(np.sqrt(2) * np.sin(theta / 4))
    assert quat_norm(q, -q) == pytest.approx(0.0)  # q and -q are the same rotation
    assert quat_norm([0.0, 0.0, 0.0], [0.0, 0.0, theta]) == pytest.approx(np.sqrt(2) * np.sin(theta / 4))


def test_matrix_pose_err_matches_pose_err():
    a, b = np.array([0.1, 0.0, 0.05, 0.2, -0.1, 0.4]), np.array([0.12, 0.01, 0.05, 0.25, -0.1, 0.3])
    np.testing.assert_allclose(matrix_pose_err(pose6_to_matrix(a), pose6_to_matrix(b)), pose_err(a, b))


def test_reference_distances_are_reproduced(reference):
    """Bala's p_dist / o_dist (initial -> desired pose) for every row of in_grasp_bih, recomputed
    from the goal CSV with the ported metric: checks the port, the Euler convention and row order."""
    goals = load_goal_poses("relaxed-rigidity")
    assert {r["method"] for r in reference} == set(METHODS)
    for method in METHODS:
        rows = [r for r in reference if r["method"] == method]
        assert [r["Object"] for r in rows] == [g.name for g in goals]
        for g, r in zip(goals, rows):
            p, o = pose_err(g.initial_pose, g.desired_pose)
            assert p == pytest.approx(r["p_dist"], abs=1e-12)
            assert o == pytest.approx(r["o_dist"], abs=1e-12)


def test_reference_agrees_with_itself(reference):
    rows = compare(reference, reference)
    assert len(rows) == len(METHODS)
    assert all(c["success_ok"] and c["P_err_ok"] and c["O_err_ok"] for c in rows)
    assert "relaxed-rigidity" in comparison_table(rows)


def test_compare_flags_a_worse_result(reference):
    worse = [dict(r, P_err=r["P_err"] * 3) for r in reference if r["method"] == "relaxed-rigidity"]
    (row,) = compare(worse, reference)
    assert not row["P_err_ok"] and row["O_err_ok"]


def test_run_two_goals_and_round_trip(tmp_path, reference):
    pytest.importorskip(
        "in_grasp._rr_cost", reason="extension modules not built: pip install --no-build-isolation -e in_grasp_py"
    )
    records = run("relaxed-rigidity", rows=[0, 1])
    assert [r["row"] for r in records] == [0, 1] and records[0]["variant"] == "rr_cost"
    ref = [r for r in reference if r["method"] == "relaxed-rigidity"][:2]
    for rec, r in zip(records, ref):
        assert rec["p_dist"] == pytest.approx(r["p_dist"])
        assert rec["P_err"] < 0.25 * rec["p_dist"]
    path = tmp_path / "results.csv"
    write_csv(path, records)
    back = read_csv(path)
    assert list(back[0])[: len(COLUMNS)] == COLUMNS
    assert back[1]["P_err"] == pytest.approx(records[1]["P_err"])

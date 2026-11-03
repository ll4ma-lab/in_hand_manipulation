"""The gait validation runner's bookkeeping (MIGRATION.md M8, G6); planning itself is covered by test_gait."""

from in_grasp.gait_bench import COLUMNS, FINGERS, parse_label, read_csv, run_label, summary_table, write_csv


def record(label, converged, errors, bala_errors):
    rec = {c: 0 for c in COLUMNS}
    rec.update(run=label, converged=converged, iterations=3, solve_time=100.0, bala_converged=1, bala_iterations=5, bala_time=80.0)
    for f, e, b in zip(FINGERS, errors, bala_errors):
        rec[f"err_{f}_mm"], rec[f"bala_err_{f}_mm"] = e, b
    return rec


def test_labels_round_trip():
    assert parse_label("mustard_bottle_3") == ("mustard_bottle", 3)
    assert run_label("soft_scrub", 0) == "soft_scrub_0"


def test_summary_from_a_written_file(tmp_path):
    recs = [
        record("banana_1", 1, [1, 2, 3, 4], [0, 0, 1, 2]),
        record("banana_0", 0, [10, 20, 30, 40], [0, 0, 1, 2]),
        record("sugar_box_0", 1, [5, 5, 5, 5], [0, 0, 1, 2]),
    ]
    path = tmp_path / "gait.csv"
    write_csv(path, recs)
    rows = read_csv(path)
    assert [r["run"] for r in rows] == ["banana_0", "banana_1", "sugar_box_0"]
    table = summary_table(rows)
    assert "| banana | 1/2 | 3 | 22.0 | 100 | 2/2 | 5 | 2.0 | 80 |" in table
    assert "| all | 2/3 | 3 | 5.0 | 100 | 3/3 | 5 | 2.0 | 80 |" in table

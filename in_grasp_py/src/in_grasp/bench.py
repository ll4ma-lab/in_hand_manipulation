"""Benchmark runner (MIGRATION.md M5), a port of in_grasp_manipulation/scripts/generate_in_grasp.py.

Plans the 100 goals of ``initial_data/goal_poses/relaxed-rigidity.csv`` with the
benchmark's two-stage solve, one method at a time, and records the columns of
Bala's results file ``in_grasp_manipulation/scripts/in_grasp_bih``
(method, Object, Planning Time, P_err, O_err, p_dist, o_dist), plus how each
plan was made. ``--compare`` summarizes results against that file::

    python -m in_grasp.bench --out ipopt.csv                      # all five methods
    python -m in_grasp.bench --methods relaxed-rigidity --solver snopt --out snopt.csv
    python -m in_grasp.bench --compare ipopt.csv
"""

from __future__ import annotations

import argparse
import csv
import time
from pathlib import Path
from typing import Callable, Iterable

import numpy as np

from .data import load_goal_poses
from .metrics import matrix_pose_err, pose_err
from .paths import IN_GRASP_PKG, snopt_library
from .hand import ALLEGRO_V4_BALA
from .planner import PRESETS, Planner, Request, SolverOptions, plan_two_stage

REFERENCE = IN_GRASP_PKG / "scripts" / "in_grasp_bih"
COLUMNS = ["method", "Object", "Planning Time", "P_err", "O_err", "p_dist", "o_dist"]
EXTRA_COLUMNS = ["row", "variant", "solver", "solver_status", "feasible"]

# Benchmark method -> (variant, weight preset). generate_in_grasp.py ran one method at a time by
# editing `method` and `weights` (:180-187); the baselines need the server built with their source.
METHODS = {
    "relaxed-rigidity": ("rr_cost", "rr"),
    "relaxed-position-orientation": ("rr_cost", "rpo"),
    "relaxed-position": ("rr_cost", "rp"),
    "ik-rigid": ("ik_rigid", "ik"),
    "point-contact": ("point_contact", "pc"),
}

# Comparison: a plan succeeds when P_err < SUCCESS_P_ERR. Medians agree when within 10% or the
# absolute tolerance, whichever is looser; success rates when within 10 percentage points.
SUCCESS_P_ERR = 0.01  # m
REL_TOL = 0.10
P_ERR_TOL = 0.002  # m
O_ERR_TOL = 0.02  # O_err units (quaternion distance, see metrics.py)
SUCCESS_TOL = 0.10


def run(
    method: str,
    variant: str | None = None,
    options: SolverOptions | None = None,
    rows: Iterable[int] | None = None,
    progress: Callable[[dict], None] | None = None,
) -> list[dict]:
    """Plan the benchmark goals for ``method``; one record per goal."""
    default_variant, preset = METHODS[method]
    variant = variant or default_variant
    planner = Planner(variant=variant, hand=ALLEGRO_V4_BALA)  # Bala's benchmark is V4 data
    goals = load_goal_poses("relaxed-rigidity")
    records = []
    for g in goals if rows is None else [goals[i] for i in rows]:
        req = Request.from_goal(g, weights=PRESETS[preset])
        start = time.perf_counter()
        _, res = plan_two_stage(planner, req, options)
        plan_time = time.perf_counter() - start
        p_err, o_err = matrix_pose_err(req.desired_object_pose, res.final_object_pose)
        p_dist, o_dist = pose_err(g.initial_pose, g.desired_pose)
        rec = {
            "method": method,
            "Object": g.name,
            "Planning Time": plan_time,
            "P_err": p_err,
            "O_err": o_err,
            "p_dist": p_dist,
            "o_dist": o_dist,
            "row": g.row,
            "variant": variant,
            "solver": res.solver,
            "solver_status": res.solver_status,
            "feasible": res.feasible,
        }
        records.append(rec)
        if progress is not None:
            progress(rec)
    return records


def write_csv(path: Path, records: list[dict]) -> None:
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS + EXTRA_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(records)


def read_csv(path: Path) -> list[dict]:
    """Records from a results file (ours, or Bala's, which has only COLUMNS)."""
    with open(path, newline="") as f:
        records = list(csv.DictReader(f))
    for r in records:
        for k in ("Planning Time", "P_err", "O_err", "p_dist", "o_dist"):
            r[k] = float(r[k])
    return records


def summarize(records: list[dict]) -> dict[str, dict]:
    """Per method: n, success rate, median P_err / O_err / planning time."""
    out = {}
    for method in dict.fromkeys(r["method"] for r in records):
        rs = [r for r in records if r["method"] == method]
        p = np.array([r["P_err"] for r in rs])
        out[method] = {
            "n": len(rs),
            "success": float(np.mean(p < SUCCESS_P_ERR)),
            "P_err": float(np.median(p)),
            "O_err": float(np.median([r["O_err"] for r in rs])),
            "time": float(np.median([r["Planning Time"] for r in rs])),
        }
    return out


def _close(ours: float, ref: float, abs_tol: float) -> bool:
    return abs(ours - ref) <= max(REL_TOL * abs(ref), abs_tol)


def compare(records: list[dict], reference: list[dict]) -> list[dict]:
    """Per method present in both: our and the reference summaries and the agreement checks."""
    ours, ref = summarize(records), summarize(reference)
    rows = []
    for method in ours:
        if method not in ref:
            continue
        o, r = ours[method], ref[method]
        rows.append(
            {
                "method": method,
                "ours": o,
                "ref": r,
                "success_ok": abs(o["success"] - r["success"]) <= SUCCESS_TOL,
                "P_err_ok": _close(o["P_err"], r["P_err"], P_ERR_TOL),
                "O_err_ok": _close(o["O_err"], r["O_err"], O_ERR_TOL),
            }
        )
    return rows


def comparison_table(rows: list[dict]) -> str:
    """Markdown table of :func:`compare` rows (ours / reference)."""

    def mark(ok: bool) -> str:
        return "✓" if ok else "✗"

    lines = [
        "| Method | n | Success (P_err < 1 cm) | Median P_err (mm) | Median O_err | Median time (s) |",
        "|---|---|---|---|---|---|",
    ]
    for c in rows:
        o, r = c["ours"], c["ref"]
        lines.append(
            f"| {c['method']} | {o['n']} "
            f"| {o['success']:.0%} / {r['success']:.0%} {mark(c['success_ok'])} "
            f"| {o['P_err'] * 1e3:.1f} / {r['P_err'] * 1e3:.1f} {mark(c['P_err_ok'])} "
            f"| {o['O_err']:.4f} / {r['O_err']:.4f} {mark(c['O_err_ok'])} "
            f"| {o['time']:.2f} / {r['time']:.2f} |"
        )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m in_grasp.bench", description=__doc__.split("\n\n")[0])
    parser.add_argument("--methods", nargs="+", choices=list(METHODS), default=list(METHODS))
    parser.add_argument("--variant", help="override the method's variant (e.g. rr_const)")
    parser.add_argument("--solver", choices=["ipopt", "snopt"], default="snopt" if snopt_library() else "ipopt")
    parser.add_argument("--snopt-library", help="default: $IN_GRASP_SNOPT_LIB or ~/.local/opt/snopt7")
    parser.add_argument("--time-limit", type=float, default=0.0, help="seconds per solve; 0 = none")
    parser.add_argument("--rows", type=int, nargs="+", help="goal rows (default: all 100)")
    parser.add_argument("--out", type=Path, help="write the records to this CSV")
    parser.add_argument("--compare", type=Path, nargs="+", help="summarize existing result files instead")
    parser.add_argument("--reference", type=Path, default=REFERENCE)
    args = parser.parse_args()

    reference = read_csv(args.reference)
    if args.compare:
        records = [r for path in args.compare for r in read_csv(path)]
        print(comparison_table(compare(records, reference)))
        return

    options = SolverOptions(solver=args.solver, time_limit=args.time_limit)
    if args.snopt_library:
        options.snopt_library = args.snopt_library
    records = []
    for method in args.methods:

        def progress(rec: dict) -> None:
            print(
                f"{rec['method']:<29} {rec['row']:3d} {rec['Object']:<12} P_err {rec['P_err'] * 1e3:6.1f} mm"
                f"  O_err {rec['O_err']:.4f}  {rec['Planning Time']:6.2f} s  status {rec['solver_status']}",
                flush=True,
            )

        records += run(method, args.variant, options, args.rows, progress)
        if args.out:
            write_csv(args.out, records)
    print()
    print(comparison_table(compare(records, reference)))


if __name__ == "__main__":
    main()

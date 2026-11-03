"""Gait validation runner (MIGRATION.md M8, G6): the ported gait loop on the starts of Bala's
recorded regrasp runs, compared with his outcomes.

Each recorded run (``grasp_gaits/python/svd_r_*.p``) gives a start grasp, the target contacts and
his finger order; the loop plans from there and the record holds its outcome next to his::

    python -m in_grasp.gait_bench --out gait.csv --jobs 8          # all 20 usable runs
    python -m in_grasp.gait_bench --runs banana_0 sugar_box_2 --relocation-T 1
    python -m in_grasp.gait_bench --compare gait.csv
"""

from __future__ import annotations

import argparse
import csv
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

from .gait_data import available_gait_runs, load_gait_run
from .paths import ycb_root

FINGERS = ("index", "middle", "ring", "thumb")
COLUMNS = (
    ["run", "converged", "iterations", "solve_time", "wall_time"]
    + [f"err_{f}_mm" for f in FINGERS]
    + ["bala_converged", "bala_iterations", "bala_time"]
    + [f"bala_err_{f}_mm" for f in FINGERS]
    + ["relocation_T", "reject_failed_relocations", "infeasible_relocations", "relocations"]
)


def run_label(obj: str, index: int) -> str:
    return f"{obj}_{index}"


def parse_label(label: str) -> tuple[str, int]:
    obj, _, index = label.rpartition("_")
    return obj, int(index)


def plan_run(label: str, relocation_T: int = 10, reject_failed_relocations: bool = False, max_iterations: int = 10) -> dict:
    """Plan one recorded run's regrasp with the ported loop; one record."""
    from .gait import GaitPlanner

    run = load_gait_run(*parse_label(label))
    gp = GaitPlanner(
        ycb_root() / run.ycb_id / "google_16k" / "nontextured.stl",
        relocation_T=relocation_T,
        reject_failed_relocations=reject_failed_relocations,
    )
    t0 = time.perf_counter()
    s = run.start
    plan = gp.plan(s.joints, s.object_pose, s.targets, finger_order=run.finger_order, max_iterations=max_iterations)
    relocations = [seg for seg in plan.segments if seg.kind == "relocate"]
    rec = {
        "run": label,
        "converged": int(plan.converged),
        "iterations": plan.iterations,
        "solve_time": round(plan.total_time, 2),
        "wall_time": round(time.perf_counter() - t0, 2),
        "bala_converged": int(run.converged),
        "bala_iterations": run.iterations,
        "bala_time": round(run.total_time, 2),
        "relocation_T": relocation_T,
        "reject_failed_relocations": int(reject_failed_relocations),
        "infeasible_relocations": sum(not seg.feasible for seg in relocations),
        "relocations": len(relocations),
    }
    for f, name in enumerate(FINGERS):
        rec[f"err_{name}_mm"] = round(float(plan.final_errors[f]) * 1e3, 2)
        rec[f"bala_err_{name}_mm"] = round(float(run.final_errors[f]) * 1e3, 2)
    return rec


def write_csv(path: Path, records: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(sorted(records, key=lambda r: r["run"]))


def read_csv(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def summary_table(records: list[dict]) -> str:
    """Per object and overall: runs converged, median iterations, median max final error, median time."""

    def stats(rows: list[dict], prefix: str, time_key: str) -> str:
        conv = sum(int(r[f"{prefix}converged"]) for r in rows)
        its = np.median([float(r[f"{prefix}iterations"]) for r in rows])
        err = np.median([max(float(r[f"{prefix}err_{f}_mm"]) for f in FINGERS) for r in rows])
        t = np.median([float(r[time_key]) for r in rows])
        return f"{conv}/{len(rows)} | {its:.0f} | {err:.1f} | {t:.0f}"

    by_obj: dict[str, list[dict]] = {}
    for r in records:
        by_obj.setdefault(parse_label(r["run"])[0], []).append(r)
    lines = [
        "| object | ours: converged | iterations | max final error (mm) | time (s) "
        "| Bala: converged | iterations | max final error (mm) | time (s) |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for obj, rows in sorted(by_obj.items()) + [("all", records)]:
        lines.append(f"| {obj} | {stats(rows, '', 'solve_time')} | {stats(rows, 'bala_', 'bala_time')} |")
    return "\n".join(lines) + "\n\nMedians over runs; converged = every contact within 1 cm of its target within 10 iterations."


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m in_grasp.gait_bench", description=__doc__.split("\n\n")[0])
    parser.add_argument("--runs", nargs="+", help="e.g. banana_0 (default: every usable recorded run)")
    parser.add_argument("--relocation-T", type=int, default=10, help="relocation steps (1 = single configuration)")
    parser.add_argument("--reject-failed", action="store_true", help="keep a finger whose relocation failed in place")
    parser.add_argument("--max-iterations", type=int, default=10)
    parser.add_argument("--jobs", type=int, default=1, help="runs planned in parallel (processes)")
    parser.add_argument("--out", type=Path, help="write the records to this CSV")
    parser.add_argument("--compare", type=Path, nargs="+", help="summarize existing result files instead")
    args = parser.parse_args()

    if args.compare:
        for path in args.compare:
            print(f"{path}:\n{summary_table(read_csv(path))}\n")
        return
    labels = args.runs or [run_label(o, i) for o, i in available_gait_runs()]
    kwargs = dict(relocation_T=args.relocation_T, reject_failed_relocations=args.reject_failed,
                  max_iterations=args.max_iterations)  # fmt: skip
    records = []
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        futures = {pool.submit(plan_run, label, **kwargs): label for label in labels}
        for fut in as_completed(futures):
            rec = fut.result()
            records.append(rec)
            errs = " ".join(f"{rec[f'err_{f}_mm']:.1f}" for f in FINGERS)
            bala = " ".join(f"{rec[f'bala_err_{f}_mm']:.1f}" for f in FINGERS)
            print(f"{rec['run']:18s} converged {rec['converged']} it {rec['iterations']:2d} errors [{errs}] mm "
                  f"{rec['solve_time']:.0f}s | Bala {rec['bala_converged']} it {rec['bala_iterations']:2d} [{bala}] mm",
                  flush=True)  # fmt: skip
            if args.out:
                write_csv(args.out, records)
    print(summary_table(records))


if __name__ == "__main__":
    main()

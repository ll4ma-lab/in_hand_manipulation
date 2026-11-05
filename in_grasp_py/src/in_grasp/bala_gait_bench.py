"""His gait loop over his 20 recorded starts, against his recorded outcomes (MIGRATION.md M9 P3).

Runs his ``get_gait_plan`` (``in_grasp.bala_gait``) on each start with the chosen servers, several
seeds each (his C++ servers started SNOPT from random points), one process per loop. It records
the outcome of every loop next to his recorded run of the same start: converged (his loop stops
before 10 iterations when every finger is within 1 cm of its target), iterations, final errors,
time. ``--compare`` summarizes result files::

    python -m in_grasp.bala_gait_bench --seeds 0 1 2 --out results/gait.csv
    python -m in_grasp.bala_gait_bench --hulls voxel_0.9 --seeds 0 1 2 --out results/gait_voxel.csv
    python -m in_grasp.bala_gait_bench --compare results/gait.csv results/gait_voxel.csv
"""

from __future__ import annotations

import argparse
import csv
import json
import multiprocessing
import os
import tempfile
import time
import traceback
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

COLUMNS = ["obj", "index", "relocation", "in_grasp", "hulls", "fixes", "seed", "converged", "iterations",
           "final_errors_mm", "total_time", "error", "his_converged", "his_iterations", "his_final_errors_mm",
           "his_time"]  # fmt: skip


def _mm(errors) -> str:
    return " ".join(f"{1000 * e:.2f}" for e in errors)


def run_one(obj: str, index: int, relocation: str, in_grasp: str, hulls: str, fixes: dict, seed: int) -> dict:
    """One loop, in a fresh process."""
    from .bala_gait import load_record, run_his_loop
    from .gait_data import load_gait_run

    his = load_gait_run(obj, index)
    row = {"obj": obj, "index": index, "relocation": relocation, "in_grasp": in_grasp, "hulls": hulls,
           "fixes": json.dumps(fixes, sort_keys=True), "seed": seed, "his_converged": his.converged,
           "his_iterations": his.iterations, "his_final_errors_mm": _mm(his.final_errors),
           "his_time": round(his.total_time, 2), "error": ""}  # fmt: skip
    in_grasp_options = {"seed": seed, "hulls": hulls, "fixes": fixes} if in_grasp.startswith("cpp") else {}
    relocation_options = {"seed": seed} if relocation == "cpp" else {}
    with tempfile.TemporaryDirectory() as out:
        try:
            path = run_his_loop(obj, index, Path(out), relocation=relocation, in_grasp=in_grasp,
                                relocation_options=relocation_options, in_grasp_options=in_grasp_options)  # fmt: skip
            run = load_record(path, obj, index)
            row.update(converged=run.converged, iterations=run.iterations, final_errors_mm=_mm(run.final_errors),
                       total_time=round(run.total_time, 2))  # fmt: skip
        except Exception as e:  # his loop fails on some inputs; record how
            row.update(converged=False, iterations="", final_errors_mm="", total_time="",
                       error=f"{type(e).__name__}: {e}".splitlines()[0][:200] or traceback.format_exc(limit=1))  # fmt: skip
    return row


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)


def read_csv(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def _true(v) -> bool:
    return str(v) == "True"


def summarize(rows: list[dict]) -> str:
    """Per configuration: converged loops vs his, and per start agreement."""
    lines = []
    configs = sorted({(r["relocation"], r["in_grasp"], r["hulls"], r["fixes"]) for r in rows})
    for cfg in configs:
        sub = [r for r in rows if (r["relocation"], r["in_grasp"], r["hulls"], r["fixes"]) == cfg]
        starts = sorted({(r["obj"], int(r["index"])) for r in sub})
        seeds = sorted({int(r["seed"]) for r in sub})
        his = sum(_true(next(r for r in sub if (r["obj"], int(r["index"])) == s)["his_converged"]) for s in starts)
        per_seed = [sum(_true(r["converged"]) for r in sub if int(r["seed"]) == k) for k in seeds]
        agree = np.mean([_true(r["converged"]) == _true(r["his_converged"]) for r in sub])
        errors = sum(bool(r["error"]) for r in sub)
        conv = [r for r in sub if _true(r["converged"])]
        iters = np.median([int(r["iterations"]) for r in conv]) if conv else float("nan")
        his_iters = np.median([int(r["his_iterations"]) for r in sub if _true(r["his_converged"])])
        lines.append(f"{' / '.join(cfg)}: {len(starts)} starts x {len(seeds)} seeds")
        lines.append(f"  converged per seed: {per_seed} of {len(starts)} (his: {his}); "
                     f"agrees with his run on {100 * agree:.0f}% of loops; loop errors: {errors}")  # fmt: skip
        lines.append(f"  median iterations when converged: {iters:g} (his: {his_iters:g})")
        for s in starts:
            rs = [r for r in sub if (r["obj"], int(r["index"])) == s]
            mark = "".join("C" if _true(r["converged"]) else ("E" if r["error"] else ".") for r in rs)
            lines.append(f"    {s[0]}_{s[1]}: {mark}  (his: {'C' if _true(rs[0]['his_converged']) else '.'}"
                         f" {rs[0]['his_iterations']} it)" + (f"  {rs[0]['error']}" if rs[0]["error"] else ""))  # fmt: skip
    return "\n".join(lines)


def main() -> None:
    from .gait_data import available_gait_runs

    parser = argparse.ArgumentParser(prog="python -m in_grasp.bala_gait_bench", description=__doc__.split("\n\n")[0])
    parser.add_argument("--relocation", default="cpp", help="python | cpp")
    parser.add_argument("--in-grasp", default="cpp_gait_traj", help="python | cpp_sd | cpp_dpt | cpp_gait_traj")
    parser.add_argument("--hulls", default="poisson", help="reachable hull recipe (in_grasp.gait2017.HULL_RECIPES)")
    parser.add_argument("--fixes", default="{}", help='C++ in-grasp shell fixes as JSON, e.g. \'{"c_tol_size": true}\'')
    parser.add_argument("--seeds", type=int, nargs="+", default=[0])
    parser.add_argument("--runs", nargs="+", help="obj_index, e.g. banana_0 (default: all available)")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    parser.add_argument("--out", type=Path, help="write the records to this CSV")
    parser.add_argument("--compare", type=Path, nargs="+", help="summarize existing result files instead")
    args = parser.parse_args()
    if args.compare:
        print(summarize([r for p in args.compare for r in read_csv(p)]))
        return
    runs = available_gait_runs()
    if args.runs:
        runs = [r for r in runs if f"{r[0]}_{r[1]}" in args.runs]
    fixes = json.loads(args.fixes)
    jobs = [(obj, i, args.relocation, args.in_grasp, args.hulls, fixes, seed) for seed in args.seeds for obj, i in runs]
    t0 = time.time()
    with ProcessPoolExecutor(args.jobs, mp_context=multiprocessing.get_context("spawn")) as pool:
        rows = list(pool.map(run_one, *zip(*jobs)))
    print(f"{len(rows)} loops in {time.time() - t0:.0f} s")
    if args.out:
        write_csv(args.out, rows)
    print(summarize(rows))


if __name__ == "__main__":
    main()

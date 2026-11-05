"""Which of his servers produced his recorded steps (MIGRATION.md M9 P3, step level).

For every relocation in his 20 recorded runs, the request his loop sent (the previous recorded
state, the de-aliased target, the stale contacts) goes to each candidate server. His final C++
relocation server started SNOPT from a random point, and a finger has 4 joints for a 3-D target,
so its optima form a curve: no candidate can reproduce his joints, but each step's recorded joints
can be scored with the C++ problem's cost and set against what the candidate reaches.

Candidates:
  cpp     his final committed C++ server (finger_gaiting_sd_server), ``--seeds`` random starts
  python  his Python kinematic server (relocate_finger_kinematic_server.py; response-field shell fix)

Collision checking doesn't enter his final C++ relocation problem (its constraints are switched
off), so the checker variants of the candidate list (libccd precision, pcl_mesh_tools revision)
can't change it.

``--steps in_grasp`` does the same for his in-grasp steps: his loop's request (the previous state,
the de-aliased targets, the contacts read just before, his ``rigid_transform`` fit, T = 10) goes to
his C++ gait_traj server (``--seeds`` random starts) and sd server (shell fixes on; it starts from
the current joints, so one solve). sd runs with each reconstruction of the reachable hulls;
gait_traj doesn't read them. The object pose and joints it returns are compared with the recorded
ones.

    python -m in_grasp.bala_provenance --seeds 20 --out results/relocation_steps.csv
    python -m in_grasp.bala_provenance --steps in_grasp --seeds 5 --out results/in_grasp_steps.csv
"""

from __future__ import annotations

import argparse
import csv
import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

COLUMNS = ["obj", "index", "step", "finger", "candidate", "his_cost", "cost_min", "cost_median", "cost_max",
           "reach_his_cost", "dq_min", "solver_status"]  # fmt: skip
IN_GRASP_COLUMNS = ["obj", "index", "step", "server", "hulls", "seed", "pos_err_mm", "rot_err_deg", "dq_max",
                    "his_moved_mm", "moved_mm", "solver_status", "solve_time"]  # fmt: skip


def relocation_steps(obj: str, index: int):
    """(step, finger, previous state, recorded state) of each relocation in his run."""
    from .gait_data import load_gait_run

    run = load_gait_run(obj, index)
    prev = run.start
    for k, step in enumerate(run.steps):
        if step.kind == "finger":
            yield k, step.finger, prev, step.state
        prev = step.state


def cpp_request(m, state, finger: int):
    req = m.RelocationRequest()
    T = state.object_pose
    req.obj_pose = list(T[:3, 3]) + list(Rotation.from_matrix(T[:3, :3]).as_quat())
    req.contact_pts = [list(map(float, c)) for c in state.contacts]
    req.f_idx = finger
    req.des_contact_pt = [float(v) for v in state.targets[finger]]
    req.js = [float(v) for v in state.joints]
    return req


def _msgs(state, finger: int):
    """His loop's relocation call arguments, as messages."""
    from .bala import ros

    pose = ros.PoseStamped()
    p, o = pose.pose.position, pose.pose.orientation
    T = state.object_pose
    p.x, p.y, p.z = map(float, T[:3, 3])
    o.x, o.y, o.z, o.w = map(float, Rotation.from_matrix(T[:3, :3]).as_quat())
    c_pts = []
    for c in state.contacts:
        m = ros.PointStamped()
        m.point.x, m.point.y, m.point.z = map(float, c)
        c_pts.append(m)
    des = ros.PointStamped()
    des.point.x, des.point.y, des.point.z = map(float, state.targets[finger])
    return pose, c_pts, finger, des, ros.JointState(position=[float(v) for v in state.joints])


def run(runs, seeds: int, candidates=("cpp", "python")) -> list[dict]:
    from . import gait2017
    from .bala import ros
    from .bala_gait import HIS_NAMES, start_contact_server, start_python_relocation_server

    rows, services = [], {}
    for obj, index in runs:
        if obj not in services:
            services[obj] = gait2017.RelocationService(HIS_NAMES[obj])
        cpp = services[obj]
        if "python" in candidates:
            ros.reset()
            ros.SHELL_FIXES["fill_missing_response_fields"] = True
            start_contact_server(obj)
            start_python_relocation_server()
            from .bala.grasp_gaits import automated_gait_planner as agp

            client = agp.relocateClient()
        for k, f, prev, rec in relocation_steps(obj, index):
            req = cpp_request(cpp._m, prev, f)
            his_cost = cpp.server.evaluate(req, list(rec.joints[4 * f:4 * f + 4]))[0]
            base = {"obj": obj, "index": index, "step": k, "finger": f, "his_cost": his_cost}
            if "cpp" in candidates:
                res = [cpp.server.plan(req, s) for s in range(seeds)]
                costs = np.array([r.champion_f[0] for r in res])
                dq = [np.abs(np.array(r.n_js) - rec.joints).max() for r in res]
                rows.append(base | _stats("cpp", costs, his_cost, dq, sorted({r.solver_status for r in res})))
            if "python" in candidates:
                _, n_js, _, _ = client.call(*_msgs(prev, f))
                q = np.array(n_js.position)
                cost = cpp.server.evaluate(req, list(q[4 * f:4 * f + 4]))[0]
                rows.append(base | _stats("python", np.array([cost]), his_cost, [np.abs(q - rec.joints).max()], []))
        ros.SHELL_FIXES["fill_missing_response_fields"] = False
    return rows


def _stats(candidate, costs, his_cost, dq, status) -> dict:
    return {"candidate": candidate, "cost_min": costs.min(), "cost_median": float(np.median(costs)),
            "cost_max": costs.max(), "reach_his_cost": float(np.mean(np.abs(costs - his_cost) < 1e-4)),
            "dq_min": float(np.min(dq)), "solver_status": " ".join(map(str, status))}  # fmt: skip


def summarize(rows: list[dict]) -> str:
    lines = []
    for cand in sorted({r["candidate"] for r in rows}):
        sub = [r for r in rows if r["candidate"] == cand]
        his = np.array([float(r["his_cost"]) for r in sub])
        lo, med, hi = (np.array([float(r[c]) for r in sub]) for c in ("cost_min", "cost_median", "cost_max"))
        dq = np.array([float(r["dq_min"]) for r in sub])
        n = len(sub)
        lines.append(f"{cand}: {n} relocation steps")
        lines.append(f"  his cost within 1e-4 of the candidate's median: {np.sum(np.abs(his - med) < 1e-4)}"
                     f" ({100 * np.mean(np.abs(his - med) < 1e-4):.0f}%)")  # fmt: skip
        lines.append(f"  within the candidate's range (±1e-4): {np.sum((his >= lo - 1e-4) & (his <= hi + 1e-4))};"
                     f" below its best: {np.sum(his < lo - 1e-4)}; above its worst: {np.sum(his > hi + 1e-4)}")  # fmt: skip
        lines.append(f"  candidate within 1e-3 rad of his joints: {np.sum(dq < 1e-3)}; median of the closest: "
                     f"{np.median(dq):.3f} rad")  # fmt: skip
    return "\n".join(lines)


def in_grasp_steps(obj: str, index: int):
    """(step, previous state, recorded state) of each in-grasp move in his run."""
    from .gait_data import load_gait_run

    run = load_gait_run(obj, index)
    prev = run.start
    for k, step in enumerate(run.steps):
        if step.kind == "in_grasp":
            yield k, prev, step.state
        prev = step.state


def _rot_deg(A, B) -> float:
    return float(np.degrees(Rotation.from_matrix(A[:3, :3].T @ B[:3, :3]).magnitude()))


def in_grasp_run(obj: str, index: int, seeds: int, recipes, servers) -> list[dict]:
    """All in-grasp steps of one run (one process: his servers keep process-global state)."""
    from . import gait2017
    from .bala import ros
    from .bala_gait import HIS_NAMES, start_contact_server

    start_contact_server(obj)  # his loop's module needs the stand-in's /obj_name
    from .bala.grasp_gaits import automated_gait_planner as agp

    services = {(srv, h): gait2017.InGraspService(srv, HIS_NAMES[obj], hulls=h,
                                                   fixes={"c_tol_size": True, "f_dof": True} if srv == "sd" else None)
                for srv in servers for h in (recipes if srv != "gait_traj" else recipes[:1])}  # fmt: skip
    rows = []
    for k, prev, rec in in_grasp_steps(obj, index):
        pose, _, _, _, js = _msgs(prev, 0)
        d_pts, c_pts = [], []
        for pts, out in ((prev.targets, d_pts), (rec.contacts, c_pts)):  # his loop read contacts just before
            for c in pts:
                m = ros.PointStamped()
                m.point.x, m.point.y, m.point.z = map(float, c)
                out.append(m)
        d_obj_pose = agp.rigid_transform(c_pts, d_pts, pose)
        req = ros.InGraspManipulationSdRequest(js, pose, d_pts, [0, 1, 2, 3], 10, [10.0, 1.0, 0.0], d_obj_pose)
        his_moved = 1000 * np.linalg.norm(rec.object_pose[:3, 3] - prev.object_pose[:3, 3])
        for (srv, h), service in services.items():
            for seed in range(seeds if srv != "sd" else 1):
                r = service.server.plan(service.request(req), seed, service.fixes)
                T = np.eye(4)
                T[:3, :3] = Rotation.from_quat(r.n_obj_pose[3:]).as_matrix()
                T[:3, 3] = r.n_obj_pose[:3]
                rows.append({"obj": obj, "index": index, "step": k, "server": srv, "hulls": h, "seed": seed,
                             "pos_err_mm": 1000 * np.linalg.norm(T[:3, 3] - rec.object_pose[:3, 3]),
                             "rot_err_deg": _rot_deg(T, rec.object_pose),
                             "dq_max": float(np.abs(np.array(r.n_js) - rec.joints).max()),
                             "his_moved_mm": his_moved, "moved_mm": 1000 * np.linalg.norm(T[:3, 3] - prev.object_pose[:3, 3]),
                             "solver_status": r.solver_status, "solve_time": r.solve_time})  # fmt: skip
    return rows


def summarize_in_grasp(rows: list[dict]) -> str:
    lines = []
    for cfg in sorted({(r["server"], r["hulls"]) for r in rows}):
        sub = [r for r in rows if (r["server"], r["hulls"]) == cfg]
        steps = sorted({(r["obj"], int(r["index"]), int(r["step"])) for r in sub})
        best = [min(float(r["pos_err_mm"]) for r in sub if (r["obj"], int(r["index"]), int(r["step"])) == s)
                for s in steps]  # fmt: skip
        pos = np.array([float(r["pos_err_mm"]) for r in sub])
        rot = np.array([float(r["rot_err_deg"]) for r in sub])
        dq = np.array([float(r["dq_max"]) for r in sub])
        moved = np.array([float(r["moved_mm"]) for r in sub])
        his = np.array([float(r["his_moved_mm"]) for r in sub])
        lines.append(f"{cfg[0]} / {cfg[1]} hulls: {len(steps)} in-grasp steps, {len(sub)} solves")
        lines.append(f"  object position vs his: median {np.median(pos):.2f} mm (best per step: median {np.median(best):.2f},"
                     f" {np.sum(np.array(best) < 0.1)} steps < 0.1 mm); rotation median {np.median(rot):.2f} deg")  # fmt: skip
        lines.append(f"  joints vs his: median max|dq| {np.median(dq):.3f} rad, {np.sum(dq < 1e-3)} solves < 1e-3 rad")
        lines.append(f"  object moved: median {np.median(moved):.2f} mm (his: {np.median(his):.2f} mm)")
    return "\n".join(lines)


def main() -> None:
    from .gait_data import available_gait_runs

    parser = argparse.ArgumentParser(prog="python -m in_grasp.bala_provenance", description=__doc__.split("\n\n")[0])
    parser.add_argument("--steps", choices=["relocation", "in_grasp"], default="relocation")
    parser.add_argument("--seeds", type=int, default=20, help="random starts per step for the C++ servers")
    parser.add_argument("--candidates", nargs="+", default=["cpp", "python"], help="relocation candidates")
    parser.add_argument("--servers", nargs="+", default=["gait_traj", "sd"], help="in-grasp servers")
    parser.add_argument("--hulls", nargs="+", default=["poisson", "voxel_0.9", "surviving"])
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    parser.add_argument("--runs", nargs="+", help="obj_index, e.g. banana_0 (default: all available)")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    runs = available_gait_runs()
    if args.runs:
        runs = [r for r in runs if f"{r[0]}_{r[1]}" in args.runs]
    if args.steps == "in_grasp":
        with ProcessPoolExecutor(args.jobs, mp_context=multiprocessing.get_context("spawn")) as pool:
            futures = [pool.submit(in_grasp_run, obj, i, args.seeds, args.hulls, args.servers) for obj, i in runs]
            rows = [r for f in futures for r in f.result()]
        columns, summary = IN_GRASP_COLUMNS, summarize_in_grasp
    else:
        rows, columns, summary = run(runs, args.seeds, args.candidates), COLUMNS, summarize
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with open(args.out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=columns)
            w.writeheader()
            w.writerows(rows)
    print(summary(rows))


if __name__ == "__main__":
    main()

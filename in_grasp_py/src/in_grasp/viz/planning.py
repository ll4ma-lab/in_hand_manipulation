"""Planning machinery shared by the viser demos (the grasp demo and the benchmark demo).

GUI callbacks never wait for a solve: they build a :class:`PlanJob` and hand it to a
:class:`LatestWins` worker, which runs the newest job and drops jobs superseded while it was busy.
A job carries a ``key`` (the selected benchmark goal, or the selected grasp); an app discards results
whose key is no longer selected.
"""

from __future__ import annotations

import dataclasses
import threading
import time
import traceback
from dataclasses import dataclass
from typing import Any, Callable

import numpy as np
import viser

from ..kinematics import THUMB, pose_error
from ..paths import snopt_library
from ..planner import PRESETS, Planner, Request, Result, SolverOptions, available_variants, plan_two_stage

WEIGHT_LABELS = (
    "wo: rigidity orientation",
    "wr: rigidity position",
    "wd: goal pose",
    "wi: smoothness",
    "velocity limit",
)
WEIGHT_STEPS = (0.001, 0.001, 0.1, 0.001, 0.05)
SUBSTEPS = 8  # animation frames per planned step (linear joint interpolation)
# The benchmark baselines ran with their own weights (generate_in_grasp.py); selecting one picks them.
VARIANT_PRESETS = {"ik_rigid": "ik", "point_contact": "pc"}
FINGER_LABELS = ("Index", "Middle", "Ring")  # the thumb is the rigid finger and always planned


class LatestWins:
    """Runs jobs on one background thread. A job submitted while another runs
    replaces any job still waiting, so only the newest request gets solved."""

    def __init__(self, run: Callable[[Any], None]):
        self._run = run
        self._cv = threading.Condition()
        self._pending: Any = None
        self._busy = False
        self._closed = False
        threading.Thread(target=self._loop, daemon=True).start()

    def submit(self, job: Any) -> None:
        with self._cv:
            self._pending = job
            self._cv.notify_all()

    def wait_idle(self, timeout: float | None = None) -> bool:
        with self._cv:
            return self._cv.wait_for(lambda: self._pending is None and not self._busy, timeout)

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._cv.notify_all()

    def _loop(self) -> None:
        while True:
            with self._cv:
                self._cv.wait_for(lambda: self._pending is not None or self._closed)
                if self._closed:
                    return
                job, self._pending, self._busy = self._pending, None, True
            try:
                self._run(job)
            except Exception:  # jobs report their own errors; keep the worker alive regardless
                traceback.print_exc()
            finally:
                with self._cv:
                    self._busy = False
                    self._cv.notify_all()


@dataclass
class PlanJob:
    key: Any  # what was selected when the job was made (a benchmark goal, a grasp)
    request: Request
    options: SolverOptions
    variant: str
    warm_start: bool
    animate: bool


@dataclass
class PlanOutcome:
    key: Any
    request: Request
    result: Result
    seed: str  # how the solve was started: "two-stage" or "warm start"
    solve_time: float  # seconds in the solver(s)
    wall_time: float  # seconds for the whole job
    q: np.ndarray  # (N, 16) animation frames
    T_obj: np.ndarray  # (N, 4, 4)
    tip_pos: np.ndarray  # (N, 4, 3)


def densify(q: np.ndarray, substeps: int) -> np.ndarray:
    """Linear joint interpolation with ``substeps`` frames per step, ending on the last point."""
    s = np.arange(substeps) / substeps
    seg = q[:-1, None, :] + s[None, :, None] * (q[1:] - q[:-1])[:, None, :]
    return np.concatenate([seg.reshape(-1, q.shape[1]), q[-1:]])


def frames(planner: Planner, q: np.ndarray, T_obj0: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Object poses (the object follows the thumb) and fingertip positions along ``q`` (planner's KDL)."""
    tips = np.array([[planner.fingertip_pose(qi, f) for f in range(4)] for qi in np.atleast_2d(q)])
    T_obj = tips[:, THUMB] @ np.linalg.inv(tips[0, THUMB]) @ T_obj0
    return T_obj, tips[:, :, :3, 3]


def solve(planner: Planner, job: PlanJob, prev: PlanOutcome | None) -> PlanOutcome:
    """Warm-start from ``prev`` (same key and T) when asked, else (or if that is infeasible) the
    benchmark's two-stage solve; returns the plan with its animation frames."""
    t0 = time.perf_counter()
    res = None
    seedable = prev is not None and prev.key is job.key and len(prev.result.joint_traj) == job.request.T + 1
    if job.warm_start and seedable:
        res = planner.plan(dataclasses.replace(job.request, initial_jtraj=prev.result.joint_traj), job.options)
        seed, solve_time = "warm start", res.solve_time
        if not res.feasible:  # a poor seed; fall back to the benchmark's solve
            res = None
    if res is None:
        first, res = plan_two_stage(planner, job.request, job.options)
        seed, solve_time = "two-stage", first.solve_time + res.solve_time
    q = densify(res.joint_traj, SUBSTEPS)
    T_obj, tip_pos = frames(planner, q, job.request.object_pose)
    return PlanOutcome(job.key, job.request, res, seed, solve_time, time.perf_counter() - t0, q, T_obj, tip_pos)


def format_result(out: PlanOutcome) -> str:
    res, req = out.result, out.request
    p0, r0 = pose_error(res.obj_traj[0], req.desired_object_pose)
    pf, rf = pose_error(res.final_object_pose, req.desired_object_pose)
    return (
        f"Object vs goal: {p0 * 1e3:.1f} mm, {np.degrees(r0):.1f}° → "
        f"**{pf * 1e3:.1f} mm, {np.degrees(rf):.1f}°**  \n"
        f"Max constraint violation: {res.max_constraint_violation:.1e} "
        f"({'feasible' if res.feasible else '**infeasible**'}, tol 1e-4)  \n"
        f"Solve time: {out.solve_time:.3f} s ({out.seed}); {out.wall_time:.3f} s in all  \n"
        f"Status: {res.status_text}  \n"
        f"`{res.variant}` · {res.solver} · T={req.T} · fingers {list(req.fingers)}"
    )


class PlannerControls:
    """The "Planner" GUI folder: variant, weight preset, fingers, T, warm start, live, Plan, the status
    line, and the Weights and Solver sub-folders. Must be built inside no other folder."""

    def __init__(
        self,
        server: viser.ViserServer,
        scene,
        get_planner: Callable[[str], Planner],
        variant: str,
        finger_hint: str | None = None,
    ):
        self._get_planner = get_planner
        with server.gui.add_folder("Planner"):
            self.variant = server.gui.add_dropdown("Variant", available_variants(), initial_value=variant)
            self.preset = server.gui.add_dropdown("Preset", [*PRESETS, "custom"], initial_value="rr")
            self.fingers = [server.gui.add_checkbox(label, True, hint=finger_hint) for label in FINGER_LABELS]
            self.T = server.gui.add_slider("T (steps)", min=1, max=30, step=1, initial_value=10)
            self.warm = server.gui.add_checkbox(
                "Warm start", True, hint="Seed with the previous plan (same goal and T); otherwise the two-stage solve"
            )
            self.live = server.gui.add_checkbox("Live", False, hint="Replan while the gizmo is dragged")
            self.plan = server.gui.add_button("Plan")
            scene.add_status()
            with server.gui.add_folder("Weights", expand_by_default=False):
                self.weights = [
                    server.gui.add_number(label, initial_value=w, min=0.0, step=step)
                    for label, w, step in zip(WEIGHT_LABELS, PRESETS["rr"], WEIGHT_STEPS)
                ]
            with server.gui.add_folder("Solver", expand_by_default=False):
                has_snopt = get_planner(variant).has_snopt
                # SNOPT (his solver) first when the build supports it and its library is found
                self.solver = server.gui.add_dropdown(
                    "Solver", ["snopt", "ipopt"] if has_snopt and snopt_library() else ["ipopt"]
                )
                self.snopt_lib = server.gui.add_text(
                    "SNOPT library", snopt_library() or "", visible=has_snopt, hint="libsnopt7_c_ppnf.so"
                )
                self.time_limit = server.gui.add_number("Time limit (s)", initial_value=2.0, min=0.0, step=0.5)

        @self.variant.on_update
        def _(_) -> None:
            snopt = get_planner(self.variant.value).has_snopt
            self.solver.options = ["snopt", "ipopt"] if snopt and snopt_library() else ["ipopt"]
            self.snopt_lib.visible = snopt
            if self.variant.value in VARIANT_PRESETS:
                self.preset.value = VARIANT_PRESETS[self.variant.value]

        syncing = {"weights": False}

        @self.preset.on_update
        def _(_) -> None:
            if self.preset.value in PRESETS:
                syncing["weights"] = True
                try:
                    for w, v in zip(self.weights, PRESETS[self.preset.value]):
                        w.value = v
                finally:
                    syncing["weights"] = False

        for w in self.weights:

            @w.on_update
            def _(_) -> None:
                if not syncing["weights"]:
                    self.preset.value = "custom"

    def selected_fingers(self) -> list[int]:
        return [f for f, cb in enumerate(self.fingers) if cb.value] + [THUMB]

    def set_fingers(self, fingers) -> None:
        for f, cb in enumerate(self.fingers):
            cb.value = f in fingers

    def make_request(self, init_joints: np.ndarray, object_pose: np.ndarray, desired: np.ndarray) -> Request:
        return Request(
            init_joints=init_joints,
            object_pose=object_pose,
            desired_object_pose=desired,
            weights=[float(w.value) for w in self.weights],
            fingers=self.selected_fingers(),
            T=int(self.T.value),
        )

    def options(self) -> SolverOptions:
        return SolverOptions(
            solver=self.solver.value,
            snopt_library=self.snopt_lib.value or None,
            time_limit=float(self.time_limit.value),
        )

    def make_job(self, key: Any, request: Request, animate: bool) -> PlanJob:
        return PlanJob(key, request, self.options(), self.variant.value, self.warm.value, animate)

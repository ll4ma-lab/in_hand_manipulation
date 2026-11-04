"""Live in-grasp planner demo (MIGRATION.md M4).

Drag the gizmo to set the desired object pose (in ``palm_link``). The planner
solves when the drag ends, or continuously in "Live" mode, and the hand and
object animate along the plan.

GUI callbacks never wait for a solve: they build a :class:`PlanJob` and hand
it to a :class:`LatestWins` worker, which runs the newest job and drops jobs
superseded while it was busy. Results for a goal that is no longer selected
are discarded.
"""

from __future__ import annotations

import dataclasses
import threading
import time
import traceback
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Any, Callable

import numpy as np
import viser

from ..data import Goal, load_goal_poses
from ..kinematics import THUMB, pose6_to_matrix, pose_error, wxyz_position_to_matrix
from ..objects import mesh_placement
from ..paths import snopt_library
from ..planner import PRESETS, Planner, Request, Result, SolverOptions, available_variants, plan_two_stage
from .common import AMBER, GREEN, RED, HandScene, Player, set_pose

FINGER_LABELS = ("Index", "Middle", "Ring")  # the thumb is the rigid finger and always planned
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
    goal: Goal
    request: Request
    options: SolverOptions
    variant: str
    warm_start: bool
    animate: bool


@dataclass
class PlanOutcome:
    goal: Goal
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


def run_live(
    host: str = "0.0.0.0",
    port: int = 8090,
    variant: str = "rr_const",
    goal_row: int = 0,
    block: bool = True,
) -> SimpleNamespace | None:
    """Start the live planner demo. With ``block=False`` return the server, GUI
    handles, worker and state instead of serving forever (used by the tests)."""
    variants = available_variants()
    planners: dict[str, Planner] = {variant: Planner(variant=variant)}  # fails early if not built
    goals = load_goal_poses("relaxed-rigidity")

    server = viser.ViserServer(host=host, port=port, verbose=False)
    control = server.scene.add_transform_controls("/goal_control", scale=0.07, line_width=2.0)
    scene = HandScene(server, goal_parent="/goal_control")

    state: dict = {"goal": None, "outcome": None, "dragging": False}
    lock = threading.Lock()

    def get_planner(name: str) -> Planner:
        if name not in planners:
            planners[name] = Planner(variant=name)
        return planners[name]

    def frames(planner: Planner, q: np.ndarray, T_obj0: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Object poses and fingertip positions along ``q`` (the planner's KDL model)."""
        tips = np.array([[planner.fingertip_pose(qi, f) for f in range(4)] for qi in q])
        T_obj = tips[:, THUMB] @ np.linalg.inv(tips[0, THUMB]) @ T_obj0
        return T_obj, tips[:, :, :3, 3]

    def show_frame(i: int) -> None:
        with lock:
            out = state["outcome"]
            if out is not None:
                scene.show(out.q[i], out.T_obj[i], out.tip_pos[i])

    # ---------------- GUI ----------------
    with server.gui.add_folder("Goal"):
        gui_goal = server.gui.add_dropdown("Goal", [g.label for g in goals], initial_value=goals[goal_row].label)
        gui_reset = server.gui.add_button("Reset goal pose", hint="Move the gizmo back to the benchmark goal")
        gui_info = server.gui.add_markdown("")
    with server.gui.add_folder("Planner"):
        gui_variant = server.gui.add_dropdown("Variant", variants, initial_value=variant)
        gui_preset = server.gui.add_dropdown("Preset", [*PRESETS, "custom"], initial_value="rr")
        gui_fingers = [server.gui.add_checkbox(label, True) for label in FINGER_LABELS]
        gui_T = server.gui.add_slider("T (steps)", min=1, max=30, step=1, initial_value=10)
        gui_warm = server.gui.add_checkbox(
            "Warm start", True, hint="Seed with the previous plan (same goal and T); otherwise the two-stage solve"
        )
        gui_live = server.gui.add_checkbox("Live", False, hint="Replan while the gizmo is dragged")
        gui_plan = server.gui.add_button("Plan")
        scene.add_status()
        with server.gui.add_folder("Weights", expand_by_default=False):
            gui_weights = [
                server.gui.add_number(label, initial_value=w, min=0.0, step=step)
                for label, w, step in zip(WEIGHT_LABELS, PRESETS["rr"], WEIGHT_STEPS)
            ]
        with server.gui.add_folder("Solver", expand_by_default=False):
            has_snopt = planners[variant].has_snopt
            # SNOPT (his solver) first when the build supports it and its library is found
            gui_solver = server.gui.add_dropdown("Solver", ["snopt", "ipopt"] if has_snopt and snopt_library() else ["ipopt"])
            gui_snopt_lib = server.gui.add_text(
                "SNOPT library", snopt_library() or "", visible=has_snopt, hint="libsnopt7_c_ppnf.so"
            )
            gui_time_limit = server.gui.add_number("Time limit (s)", initial_value=2.0, min=0.0, step=0.5)
    with server.gui.add_folder("Result"):
        gui_result = server.gui.add_markdown("")
    with server.gui.add_folder("Playback"):
        player = Player(
            server, show_frame, lambda: float(gui_duration.value) / max(1, player.n - 1), label="Frame"
        )
        gui_duration = server.gui.add_slider("Duration (s)", min=0.2, max=5.0, step=0.1, initial_value=1.5)
        gui_autoplay = server.gui.add_checkbox("Animate after plan", True)
    scene.add_display_folder()

    # ---------------- planning ----------------
    def make_job(animate: bool) -> PlanJob:
        goal = state["goal"]
        req = Request(
            init_joints=goal.grasp,
            object_pose=pose6_to_matrix(goal.initial_pose),
            desired_object_pose=wxyz_position_to_matrix(control.wxyz, control.position),
            weights=[float(w.value) for w in gui_weights],
            fingers=[f for f, cb in enumerate(gui_fingers) if cb.value] + [THUMB],
            T=int(gui_T.value),
        )
        opts = SolverOptions(
            solver=gui_solver.value,
            snopt_library=gui_snopt_lib.value or None,
            time_limit=float(gui_time_limit.value),
        )
        return PlanJob(goal, req, opts, gui_variant.value, gui_warm.value, animate)

    def request_plan(animate: bool = True) -> None:
        gui_plan.disabled = True
        scene.set_status("Planning …", AMBER)
        worker.submit(make_job(animate))

    def solve(job: PlanJob) -> PlanOutcome:
        t0 = time.perf_counter()
        planner = get_planner(job.variant)
        prev: PlanOutcome | None = state["outcome"]
        res = None
        seedable = prev is not None and prev.goal is job.goal and len(prev.result.joint_traj) == job.request.T + 1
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
        wall_time = time.perf_counter() - t0
        return PlanOutcome(job.goal, job.request, res, seed, solve_time, wall_time, q, T_obj, tip_pos)

    def run_job(job: PlanJob) -> None:
        gui_plan.disabled = True
        try:
            out = solve(job)
        except Exception as e:
            if job.goal is state["goal"]:
                scene.set_status(f"Planning failed: {e}", RED)
            return
        finally:
            gui_plan.disabled = False
        if job.goal is not state["goal"]:
            return  # the goal changed while solving; its own plan is queued
        res = out.result
        with lock:
            state["outcome"] = out
        scene.set_fingers(job.request.fingers)
        scene.set_path(res.obj_traj[:, :3, 3])
        gui_result.content = format_result(out)
        if not res.feasible:
            scene.set_status(f"Plan violates constraints (max {res.max_constraint_violation:.1e})", AMBER)
        elif not res.converged:
            scene.set_status(f"Feasible plan; solver ended with {res.status_text}", AMBER)
        else:
            scene.set_status(f"Planned in {out.wall_time:.2f} s ({out.seed})", GREEN)
        player.set_length(len(out.q))
        if job.animate and gui_autoplay.value:
            player.play(start=0)
        else:
            player.show(len(out.q) - 1)

    worker = LatestWins(run_job)

    def select_goal(goal: Goal) -> None:
        player.stop()
        with lock:
            state.update(goal=goal, outcome=None)
        player.set_length(0)
        scene.set_object(goal.name, mesh_placement(goal.name, goal.grasp))
        scene.clear_path()
        for f, cb in enumerate(gui_fingers):
            cb.value = f in goal.fingers
        T0 = pose6_to_matrix(goal.initial_pose)
        T_des = pose6_to_matrix(goal.desired_pose)
        set_pose(control, T_des)
        scene.set_fingers(goal.fingers)
        T_obj, tip_pos = frames(get_planner(gui_variant.value), goal.grasp[None], T0)
        scene.show(goal.grasp, T_obj[0], tip_pos[0])
        dp, dr = pose_error(T0, T_des)
        gui_info.content = (
            f"**{goal.name}**, grasp fingers {list(goal.fingers)}, rigid finger: thumb  \n"
            f"Benchmark goal: {dp * 1e3:.1f} mm, {np.degrees(dr):.1f}° from the initial pose"
        )
        gui_result.content = ""
        request_plan(animate=True)

    # ---------------- callbacks ----------------
    @control.on_update
    def _(event) -> None:
        # Callbacks run in a thread pool and may arrive out of order; the job reads the gizmo's
        # current pose, and late "update" events after the drag ended are ignored.
        if event.phase == "start":
            state["dragging"] = True
            player.stop()
        elif event.phase == "update":
            if gui_live.value and state["dragging"]:
                request_plan(animate=False)
        else:
            state["dragging"] = False
            request_plan(animate=True)

    @gui_goal.on_update
    def _(_) -> None:
        goal = next((g for g in goals if g.label == gui_goal.value), None)
        if goal is not None and goal is not state["goal"]:
            select_goal(goal)

    @gui_reset.on_click
    def _(_) -> None:
        set_pose(control, pose6_to_matrix(state["goal"].desired_pose))
        request_plan(animate=True)

    @gui_plan.on_click
    def _(_) -> None:
        request_plan(animate=True)

    @gui_variant.on_update
    def _(_) -> None:
        snopt = get_planner(gui_variant.value).has_snopt
        gui_solver.options = ["snopt", "ipopt"] if snopt and snopt_library() else ["ipopt"]
        gui_snopt_lib.visible = snopt
        if gui_variant.value in VARIANT_PRESETS:
            gui_preset.value = VARIANT_PRESETS[gui_variant.value]

    syncing = {"weights": False}

    @gui_preset.on_update
    def _(_) -> None:
        if gui_preset.value in PRESETS:
            syncing["weights"] = True
            try:
                for w, v in zip(gui_weights, PRESETS[gui_preset.value]):
                    w.value = v
            finally:
                syncing["weights"] = False

    for w in gui_weights:

        @w.on_update
        def _(_) -> None:
            if not syncing["weights"]:
                gui_preset.value = "custom"

    select_goal(goals[goal_row])
    app = SimpleNamespace(
        server=server,
        state=state,
        scene=scene,
        worker=worker,
        player=player,
        control=control,
        planners=planners,
        request_plan=request_plan,
        gui=SimpleNamespace(
            goal=gui_goal,
            variant=gui_variant,
            solver=gui_solver,
            preset=gui_preset,
            weights=gui_weights,
            fingers=gui_fingers,
            T=gui_T,
            time_limit=gui_time_limit,
            warm=gui_warm,
            live=gui_live,
            plan=gui_plan,
            result=gui_result,
            info=gui_info,
            autoplay=gui_autoplay,
            status=scene.gui_status,
        ),
    )
    if not block:
        return app
    print(f"in_grasp live planner on http://localhost:{server.get_port()}")
    while True:
        time.sleep(10.0)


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

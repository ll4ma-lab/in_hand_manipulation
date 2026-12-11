"""Benchmark planner demo (MIGRATION.md M4): Bala's 100 benchmark goals on his Allegro V4.

Drag the gizmo to set the desired object pose (in ``palm_link``). The planner
solves when the drag ends, or continuously in "Live" mode, and the hand and
object animate along the plan. The planning machinery is shared with the grasp
demo (:mod:`in_grasp.viz.planning`).
"""

from __future__ import annotations

import dataclasses
import threading
import time
from types import SimpleNamespace

import numpy as np
import viser

from ..config import PlannerSettings
from ..data import Goal, load_goal_poses
from ..hand import ALLEGRO_V4_BALA
from ..kinematics import HandModel, pose6_to_matrix, pose_error, wxyz_position_to_matrix
from ..objects import mesh_placement
from ..planner import Planner
from .common import AMBER, GREEN, RED, HandScene, Player, set_pose
from .planning import (  # noqa: F401  (re-exported for callers of the old module)
    SUBSTEPS,
    LatestWins,
    PlanJob,
    PlannerControls,
    PlanOutcome,
    densify,
    format_result,
    frames,
    solve,
)


def run_live(
    host: str = "0.0.0.0",
    port: int = 8090,
    variant: str | None = None,
    goal_row: int = 0,
    block: bool = True,
    settings: PlannerSettings | None = None,
) -> SimpleNamespace | None:
    """Start the live planner demo. ``settings`` defaults to Bala's (``planner_bala.yaml``); ``variant``
    overrides theirs. With ``block=False`` return the server, GUI handles, worker and state instead of
    serving forever (used by the tests)."""
    settings = settings if settings is not None else PlannerSettings.bala()
    if variant is not None:
        settings = dataclasses.replace(settings, variant=variant)
    variant = settings.variant
    planners: dict[str, Planner] = {variant: Planner(variant=variant, hand=ALLEGRO_V4_BALA)}  # fails early if not built
    goals = load_goal_poses("relaxed-rigidity")

    server = viser.ViserServer(host=host, port=port, verbose=False)
    control = server.scene.add_transform_controls("/goal_control", scale=0.07, line_width=2.0)
    scene = HandScene(server, HandModel(ALLEGRO_V4_BALA), goal_parent="/goal_control")  # benchmark: V4

    state: dict = {"goal": None, "outcome": None, "dragging": False}
    lock = threading.Lock()

    def get_planner(name: str) -> Planner:
        if name not in planners:
            planners[name] = Planner(variant=name, hand=ALLEGRO_V4_BALA)
        return planners[name]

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
    controls = PlannerControls(server, scene, get_planner, settings)
    gui_plan, gui_live = controls.plan, controls.live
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
        req = controls.make_request(
            goal.grasp,
            pose6_to_matrix(goal.initial_pose),
            wxyz_position_to_matrix(control.wxyz, control.position),
        )
        return controls.make_job(goal, req, animate)

    def request_plan(animate: bool = True) -> None:
        gui_plan.disabled = True
        scene.set_status("Planning …", AMBER)
        worker.submit(make_job(animate))

    def run_job(job: PlanJob) -> None:
        gui_plan.disabled = True
        try:
            out = solve(get_planner(job.variant), job, state["outcome"])
        except Exception as e:
            if job.key is state["goal"]:
                scene.set_status(f"Planning failed: {e}", RED)
            return
        finally:
            gui_plan.disabled = False
        if job.key is not state["goal"]:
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
        controls.set_fingers(goal.fingers)
        T0 = pose6_to_matrix(goal.initial_pose)
        T_des = pose6_to_matrix(goal.desired_pose)
        set_pose(control, T_des)
        scene.set_fingers(goal.fingers)
        T_obj, tip_pos = frames(get_planner(controls.variant.value), goal.grasp[None], T0)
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
            variant=controls.variant,
            solver=controls.solver,
            preset=controls.preset,
            weights=controls.weights,
            fingers=controls.fingers,
            T=controls.T,
            time_limit=controls.time_limit,
            warm=controls.warm,
            live=controls.live,
            plan=gui_plan,
            result=gui_result,
            info=gui_info,
            autoplay=gui_autoplay,
            status=scene.gui_status,
        ),
    )
    if not block:
        return app
    print(f"in_grasp benchmark planner (Allegro V4) on http://localhost:{server.get_port()}")
    while True:
        time.sleep(10.0)


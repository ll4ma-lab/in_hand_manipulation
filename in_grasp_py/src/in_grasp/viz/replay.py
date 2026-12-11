"""Replay viewer for stored in-grasp trajectories (MIGRATION.md M1).

The scene's world frame is the planner's ``palm_link``. For the selected goal
it shows the Allegro hand stepping through the stored joint trajectory, the
object following the thumb (the planner's rule), a ghost at the desired pose
and the object's path.
"""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace

import numpy as np
import viser

from ..data import REPLAY_METHODS, Goal, load_joint_trajectory, load_replay_goals
from ..hand import ALLEGRO_V4_BALA
from ..kinematics import HandModel, matrix_to_pose6, pose6_to_matrix, pose_error
from ..objects import mesh_placement
from .common import AMBER, GREEN, RED, HandScene, Player, set_pose


def run_replay(
    host: str = "0.0.0.0", port: int = 8090, method: str = "relaxed-rigidity", block: bool = True
) -> SimpleNamespace | None:
    """Start the replay viewer. With ``block=False`` return the server, GUI
    handles and state instead of serving forever (used by the smoke test)."""
    server = viser.ViserServer(host=host, port=port, verbose=False)
    scene = HandScene(server, HandModel(ALLEGRO_V4_BALA))  # Bala's stored trajectories: V4
    hand = scene.hand

    state: dict = {"goals": [], "goal": None, "q": None, "T_obj": None, "tip_pos": None}
    lock = threading.Lock()

    def show_frame(i: int) -> None:
        with lock:
            if state["q"] is not None:
                scene.show(state["q"][i], state["T_obj"][i], state["tip_pos"][i])

    # ---------------- GUI ----------------
    with server.gui.add_folder("Replay"):
        gui_method = server.gui.add_dropdown("Method", REPLAY_METHODS, initial_value=method)
        gui_goal = server.gui.add_dropdown("Goal", ["-"])
        gui_info = server.gui.add_markdown("")
        player = Player(server, show_frame, lambda: 1.0 / float(gui_fps.value))
        gui_fps = server.gui.add_slider("Playback FPS", min=5, max=60, step=1, initial_value=30)
    scene.add_display_folder()
    with server.gui.add_folder("Object alignment", expand_by_default=False):
        gui_corr = [
            server.gui.add_slider(label, min=-250.0, max=250.0, step=0.5, initial_value=0.0)
            for label in ("x (mm)", "y (mm)", "z (mm)")
        ] + [
            server.gui.add_slider(label, min=-180.0, max=180.0, step=1.0, initial_value=0.0)
            for label in ("roll (deg)", "pitch (deg)", "yaw (deg)")
        ]
        gui_corr_text = server.gui.add_markdown("")
        gui_corr_reset = server.gui.add_button("Reset to fitted placement")
    scene.add_status()

    # ---------------- object alignment ----------------
    # The sliders show the mesh's pose in the object frame, starting from the fitted placement
    # (objects.mesh_placement); adjusted values print as an object_placements.json entry.
    def placement_from_gui() -> np.ndarray:
        v = np.array([s.value for s in gui_corr], dtype=float)
        return np.concatenate([v[:3] * 1e-3, np.radians(v[3:])])

    def apply_placement() -> None:
        c = placement_from_gui()
        scene.set_mesh_offset(pose6_to_matrix(c))
        gui_corr_text.content = (
            "`mesh_pose` for `object_placements.json`:\n\n"
            f"`[{', '.join(f'{x:.6f}' for x in c)}]`"
        )

    def load_placement_into_gui(goal: Goal) -> None:
        c = matrix_to_pose6(mesh_placement(goal.name, goal.grasp))
        for s, v in zip(gui_corr, np.concatenate([c[:3] * 1e3, np.degrees(c[3:])])):
            s.value = float(v)
        apply_placement()

    for s in gui_corr:
        s.on_update(lambda _: apply_placement())

    @gui_corr_reset.on_click
    def _(_) -> None:
        if state["goal"] is not None:
            load_placement_into_gui(state["goal"])

    # ---------------- scene updates ----------------
    def select_goal(goal: Goal) -> None:
        player.stop()
        method_name = gui_method.value
        scene.set_status(f"Loading {goal.label} …", AMBER)
        try:
            q = load_joint_trajectory(method_name, goal.traj_file)
        except OSError as e:
            scene.set_status(f"Could not read trajectory: {e}", RED)
            return
        T0 = pose6_to_matrix(goal.initial_pose)
        T_obj = hand.object_trajectory(q, T0)
        tip_pos = np.stack([hand.tip_transforms(qi)[:, :3, 3] for qi in q])
        with lock:
            state.update(goal=goal, q=q, T_obj=T_obj, tip_pos=tip_pos)

        scene.set_object(goal.name, mesh_placement(goal.name, goal.grasp))
        load_placement_into_gui(goal)
        T_des = pose6_to_matrix(goal.desired_pose)
        set_pose(scene.goal_frame, T_des)
        scene.set_fingers(goal.fingers)
        scene.set_path(T_obj[:, :3, 3])

        dp, dr = pose_error(T_obj[-1], T_des)
        start_note = ""
        if np.abs(q[0] - goal.grasp).max() > 1e-6:
            start_note = "\n\n*Note: this trajectory's first row differs from the recorded grasp.*"
        gui_info.content = (
            f"**{goal.name}**, fingers {list(goal.fingers)}, rigid finger: thumb  \n"
            f"{len(q)} steps from `{method_name}/{goal.traj_file}`  \n"
            f"Final object pose vs goal: **{dp * 1e3:.1f} mm**, **{np.degrees(dr):.1f}°**"
            + start_note
        )
        player.set_length(len(q))
        player.show(0)
        scene.set_status(f"Loaded {goal.label}", GREEN)

    def load_method(method_name: str) -> None:
        goals = load_replay_goals(method_name)
        state["goals"] = goals
        labels = [g.label for g in goals]
        gui_goal.options = labels
        # Assigning a changed value runs the goal callback synchronously, which
        # loads goals[0]; only load explicitly when that didn't happen.
        gui_goal.value = labels[0]
        if state["goal"] is not goals[0]:
            select_goal(goals[0])

    # ---------------- callbacks ----------------
    @gui_method.on_update
    def _(_) -> None:
        load_method(gui_method.value)

    @gui_goal.on_update
    def _(_) -> None:
        by_label = {g.label: g for g in state["goals"]}
        goal = by_label.get(gui_goal.value)
        if goal is not None and goal is not state["goal"]:
            select_goal(goal)

    load_method(method)
    if not block:
        return SimpleNamespace(
            server=server,
            scene=scene,
            state=state,
            gui=SimpleNamespace(
                method=gui_method, goal=gui_goal, step=player.gui_step, info=gui_info, status=scene.gui_status
            ),
        )
    print(f"in_grasp replay viewer on http://localhost:{server.get_port()}")
    while True:
        time.sleep(10.0)

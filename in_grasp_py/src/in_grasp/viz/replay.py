"""Replay viewer for stored in-grasp trajectories (MIGRATION.md M1).

The scene's world frame is the planner's ``palm_link``. For the selected goal
it shows the Allegro hand stepping through the stored joint trajectory, the
object following the thumb (the planner's rule), a ghost at the desired pose
and the object's path.

Playback, slider syncing and the status line follow fpte/web_vis/main.py.
"""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace

import numpy as np
import viser
from viser.extras import ViserUrdf

from ..assets import load_hand_urdf
from ..data import REPLAY_METHODS, Goal, load_joint_trajectory, load_replay_goals
from ..kinematics import JOINT_NAMES, HandModel, matrix_to_wxyz_position, pose6_to_matrix, pose_error
from ..objects import correction, load_object_mesh

GREY, AMBER, GREEN, RED = "#6b7280", "#ca8a04", "#16a34a", "#dc2626"
TIP_COLOR = (255, 140, 0)
GOAL_COLOR = (80, 160, 255)
PATH_COLOR = (220, 60, 60)


def _set_pose(handle, T: np.ndarray) -> None:
    handle.wxyz, handle.position = matrix_to_wxyz_position(T)


def run_replay(
    host: str = "0.0.0.0", port: int = 8080, method: str = "relaxed-rigidity", block: bool = True
) -> SimpleNamespace | None:
    """Start the replay viewer. With ``block=False`` return the server, GUI
    handles and state instead of serving forever (used by the smoke test)."""
    server = viser.ViserServer(host=host, port=port, verbose=False)
    server.initial_camera.position = (0.28, -0.28, 0.22)
    server.initial_camera.look_at = (0.07, 0.0, 0.03)

    hand = HandModel()

    # Hand: URDF root (allegro_mount) placed so that palm_link is the world frame.
    hand_root = server.scene.add_frame("/hand", show_axes=False)
    _set_pose(hand_root, hand.palm_T_root())
    viser_urdf = ViserUrdf(server, urdf_or_path=load_hand_urdf(load_meshes=True), root_node_name="/hand")
    vis_names = list(viser_urdf.get_actuated_joint_names())
    to_vis = np.array([JOINT_NAMES.index(n) for n in vis_names])
    server.scene.add_frame("/palm", axes_length=0.03, axes_radius=0.0012)

    obj_frame = server.scene.add_frame("/object", axes_length=0.04, axes_radius=0.0015)
    obj_mesh_frame = server.scene.add_frame("/object/mesh", show_axes=False)
    goal_frame = server.scene.add_frame("/goal", axes_length=0.04, axes_radius=0.0015)
    goal_mesh_frame = server.scene.add_frame("/goal/mesh", show_axes=False)
    tips = {}

    state: dict = {
        "goals": [],
        "goal": None,
        "q": None,
        "T_obj": None,
        "tip_pos": None,
        "mesh_name": None,
        "handles": [],
        "path": None,
        "play_thread": None,
        "stop_playback": False,
        "syncing_step_slider": False,
    }
    lock = threading.Lock()

    # ---------------- GUI ----------------
    with server.gui.add_folder("Replay"):
        gui_method = server.gui.add_dropdown("Method", REPLAY_METHODS, initial_value=method)
        gui_goal = server.gui.add_dropdown("Goal", ["-"])
        gui_info = server.gui.add_markdown("")
        gui_step = server.gui.add_slider("Step", min=0, max=1, step=1, initial_value=0)
        gui_play = server.gui.add_button("Play")
        gui_stop = server.gui.add_button("Stop", disabled=True)
        gui_fps = server.gui.add_slider("Playback FPS", min=5, max=60, step=1, initial_value=30)
    with server.gui.add_folder("Display"):
        gui_show_goal = server.gui.add_checkbox("Goal ghost", True)
        gui_show_axes = server.gui.add_checkbox("Object / goal axes", True)
        gui_show_path = server.gui.add_checkbox("Object path", True)
        gui_show_tips = server.gui.add_checkbox("Contact fingertips", True)
    with server.gui.add_folder("Object alignment", expand_by_default=False):
        gui_corr = [
            server.gui.add_slider(label, min=-60.0, max=60.0, step=0.5, initial_value=0.0)
            for label in ("x (mm)", "y (mm)", "z (mm)")
        ] + [
            server.gui.add_slider(label, min=-180.0, max=180.0, step=1.0, initial_value=0.0)
            for label in ("roll (deg)", "pitch (deg)", "yaw (deg)")
        ]
        gui_corr_text = server.gui.add_markdown("")
        gui_corr_reset = server.gui.add_button("Reset to stored correction")
    gui_status = server.gui.add_html("")

    def set_status(message: str, color: str = GREY) -> None:
        gui_status.content = (
            f"<div style='margin:0; padding:0 0 0 10px; font-weight:600; color:{color};'>{message}</div>"
        )

    # ---------------- object alignment ----------------
    def correction_from_gui() -> np.ndarray:
        v = np.array([s.value for s in gui_corr], dtype=float)
        return np.concatenate([v[:3] * 1e-3, np.radians(v[3:])])

    def apply_correction() -> None:
        c = correction_from_gui()
        T = pose6_to_matrix(c)
        _set_pose(obj_mesh_frame, T)
        _set_pose(goal_mesh_frame, T)
        name = state["mesh_name"] or "?"
        gui_corr_text.content = (
            "Paste into `OBJECT_CORRECTIONS` (objects.py):\n\n"
            f"`\"{name}\": np.array([{', '.join(f'{x:.4f}' for x in c)}]),`"
        )

    def load_correction_into_gui(name: str) -> None:
        c = correction(name)
        vals = np.concatenate([c[:3] * 1e3, np.degrees(c[3:])])
        for s, v in zip(gui_corr, vals):
            s.value = float(v)
        apply_correction()

    for s in gui_corr:
        s.on_update(lambda _: apply_correction())

    @gui_corr_reset.on_click
    def _(_) -> None:
        load_correction_into_gui(state["mesh_name"] or "")

    # ---------------- scene updates ----------------
    def set_object_mesh(name: str) -> None:
        if state["mesh_name"] == name:
            return
        for h in state["handles"]:
            h.remove()
        state["handles"] = []
        mesh = load_object_mesh(name)
        if mesh is None:
            set_status(f"No YCB mesh for '{name}' (check IN_GRASP_YCB_ROOT); showing axes only", AMBER)
        else:
            state["handles"].append(server.scene.add_mesh_trimesh("/object/mesh/geom", mesh))
            state["handles"].append(
                server.scene.add_mesh_simple(
                    "/goal/mesh/geom",
                    vertices=np.asarray(mesh.vertices, dtype=np.float32),
                    faces=np.asarray(mesh.faces, dtype=np.uint32),
                    color=GOAL_COLOR,
                    opacity=0.35,
                    visible=gui_show_goal.value,
                )
            )
        state["mesh_name"] = name
        load_correction_into_gui(name)

    def show_step(index: int) -> None:
        with lock:
            q, T_obj = state["q"], state["T_obj"]
            if q is None:
                return
            i = int(np.clip(index, 0, len(q) - 1))
            viser_urdf.update_cfg(q[i][to_vis])
            _set_pose(obj_frame, T_obj[i])
            for f, h in tips.items():
                h.position = state["tip_pos"][i, f]
            state["syncing_step_slider"] = True
            try:
                gui_step.value = i
            finally:
                state["syncing_step_slider"] = False

    def stop_playback() -> None:
        state["stop_playback"] = True
        t = state["play_thread"]
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=1.0)

    def select_goal(goal: Goal) -> None:
        stop_playback()
        method_name = gui_method.value
        set_status(f"Loading {goal.label} …", AMBER)
        try:
            q = load_joint_trajectory(method_name, goal.traj_file)
        except OSError as e:
            set_status(f"Could not read trajectory: {e}", RED)
            return
        T0 = pose6_to_matrix(goal.initial_pose)
        T_obj = hand.object_trajectory(q, T0)
        tip_pos = np.stack([hand.tip_transforms(qi)[:, :3, 3] for qi in q])
        with lock:
            state.update(goal=goal, q=q, T_obj=T_obj, tip_pos=tip_pos)

        set_object_mesh(goal.name)
        T_des = pose6_to_matrix(goal.desired_pose)
        _set_pose(goal_frame, T_des)

        for h in tips.values():
            h.remove()
        tips.clear()
        for f in goal.fingers:
            tips[f] = server.scene.add_icosphere(
                f"/tips/{f}", radius=0.005, color=TIP_COLOR, visible=gui_show_tips.value
            )
        if state["path"] is not None:
            state["path"].remove()
        state["path"] = server.scene.add_spline_catmull_rom(
            "/path", points=T_obj[:, :3, 3], color=PATH_COLOR, visible=gui_show_path.value
        )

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
        gui_step.max = max(1, len(q) - 1)
        gui_play.disabled = False
        gui_stop.disabled = True
        show_step(0)
        set_status(f"Loaded {goal.label}", GREEN)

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

    @gui_step.on_update
    def _(_) -> None:
        if not state["syncing_step_slider"]:
            show_step(int(gui_step.value))

    @gui_play.on_click
    def _(_) -> None:
        q = state["q"]
        if q is None:
            return
        t = state["play_thread"]
        if t is not None and t.is_alive():
            return
        state["stop_playback"] = False
        gui_play.disabled = True
        gui_stop.disabled = False

        def worker() -> None:
            start = int(gui_step.value)
            if start >= len(q) - 1:
                start = 0
            for i in range(start, len(q)):
                if state["stop_playback"]:
                    break
                show_step(i)
                time.sleep(1.0 / float(gui_fps.value))
            gui_play.disabled = False
            gui_stop.disabled = True

        state["play_thread"] = threading.Thread(target=worker, daemon=True)
        state["play_thread"].start()

    @gui_stop.on_click
    def _(_) -> None:
        stop_playback()

    @gui_show_goal.on_update
    def _(_) -> None:
        goal_frame.visible = gui_show_goal.value

    @gui_show_axes.on_update
    def _(_) -> None:
        obj_frame.show_axes = gui_show_axes.value
        goal_frame.show_axes = gui_show_axes.value

    @gui_show_path.on_update
    def _(_) -> None:
        if state["path"] is not None:
            state["path"].visible = gui_show_path.value

    @gui_show_tips.on_update
    def _(_) -> None:
        for h in tips.values():
            h.visible = gui_show_tips.value

    load_method(method)
    if not block:
        return SimpleNamespace(
            server=server,
            state=state,
            gui=SimpleNamespace(method=gui_method, goal=gui_goal, step=gui_step, info=gui_info, status=gui_status),
        )
    print(f"in_grasp replay viewer on http://localhost:{server.get_port()}")
    while True:
        time.sleep(10.0)

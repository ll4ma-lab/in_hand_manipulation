"""Scene pieces shared by the viser apps.

The scene's world frame is the planner's ``palm_link``. :class:`HandScene` holds
the Allegro hand, the object (following the rigid finger), a ghost at the
desired pose, fingertip markers, the object's path and a status line;
:class:`Player` steps or plays a sequence of frames.

Playback, slider syncing and the status line follow fpte/web_vis/main.py.
"""

from __future__ import annotations

import threading
import time
from typing import Callable, Iterable

import numpy as np
import trimesh
import viser
from viser.extras import ViserUrdf

from ..assets import load_hand_urdf
from ..kinematics import HandModel, matrix_to_wxyz_position
from ..objects import load_object_mesh

GREY, AMBER, GREEN, RED = "#6b7280", "#ca8a04", "#16a34a", "#dc2626"
TIP_COLOR = (255, 140, 0)
GOAL_COLOR = (80, 160, 255)
PATH_COLOR = (220, 60, 60)


def set_pose(handle, T: np.ndarray) -> None:
    handle.wxyz, handle.position = matrix_to_wxyz_position(T)


class HandScene:
    """The hand in ``palm_link`` plus the object, goal ghost, fingertips and path.

    ``goal_parent`` names the scene node the goal ghost hangs from; the live
    app puts it under its transform gizmo so the ghost follows a drag without
    a server round trip.
    """

    def __init__(self, server: viser.ViserServer, hand: HandModel | None = None, goal_parent: str = ""):
        self.server = server
        self.hand = hand if hand is not None else HandModel()
        server.initial_camera.position = (0.28, -0.28, 0.22)
        server.initial_camera.look_at = (0.07, 0.0, 0.03)

        # Hand: URDF root (V4: allegro_mount; V5: palm_link) placed so that palm_link is the world frame.
        hand_root = server.scene.add_frame("/hand", show_axes=False)
        set_pose(hand_root, self.hand.palm_T_root())
        self.urdf = ViserUrdf(
            server, urdf_or_path=load_hand_urdf(self.hand.spec.urdf, load_meshes=True), root_node_name="/hand"
        )
        names = self.hand.spec.joint_names
        self._to_vis = np.array([names.index(n) for n in self.urdf.get_actuated_joint_names()])
        server.scene.add_frame("/palm", axes_length=0.03, axes_radius=0.0012)

        self.obj_frame = server.scene.add_frame("/object", axes_length=0.04, axes_radius=0.0015)
        self.obj_mesh_frame = server.scene.add_frame("/object/mesh", show_axes=False)
        self.goal_frame = server.scene.add_frame(f"{goal_parent}/goal", axes_length=0.04, axes_radius=0.0015)
        self.goal_mesh_frame = server.scene.add_frame(f"{goal_parent}/goal/mesh", show_axes=False)

        self.mesh_name: str | None = None
        self.tips: dict[int, viser.SceneNodeHandle] = {}
        self.path: viser.SceneNodeHandle | None = None
        self._mesh_handles: list = []
        self._show_tips = True
        self._show_path = True
        self.gui_status: viser.GuiHtmlHandle | None = None

    # ---------------- GUI ----------------
    def add_display_folder(self) -> None:
        with self.server.gui.add_folder("Display"):
            show_goal = self.server.gui.add_checkbox("Goal ghost", True)
            show_axes = self.server.gui.add_checkbox("Object / goal axes", True)
            show_path = self.server.gui.add_checkbox("Object path", True)
            show_tips = self.server.gui.add_checkbox("Contact fingertips", True)

        @show_goal.on_update
        def _(_) -> None:
            self.goal_frame.visible = show_goal.value

        @show_axes.on_update
        def _(_) -> None:
            self.obj_frame.show_axes = show_axes.value
            self.goal_frame.show_axes = show_axes.value

        @show_path.on_update
        def _(_) -> None:
            self._show_path = show_path.value
            if self.path is not None:
                self.path.visible = show_path.value

        @show_tips.on_update
        def _(_) -> None:
            self._show_tips = show_tips.value
            for h in self.tips.values():
                h.visible = show_tips.value

    def add_status(self) -> None:
        self.gui_status = self.server.gui.add_html("")

    def set_status(self, message: str, color: str = GREY) -> None:
        if self.gui_status is not None:
            self.gui_status.content = (
                f"<div style='margin:0; padding:0 0 0 10px; font-weight:600; color:{color};'>{message}</div>"
            )

    # ---------------- scene ----------------
    def set_object(self, name: str, placement: np.ndarray, mesh: Callable[[], trimesh.Trimesh | None] | None = None) -> None:
        """Object and goal-ghost meshes for benchmark object ``name`` (or from ``mesh()``, keyed by
        ``name``); ``placement`` is the mesh's pose in the object frame (``objects.mesh_placement``)."""
        self.set_mesh_offset(placement)
        if self.mesh_name == name:
            return
        for h in self._mesh_handles:
            h.remove()
        self._mesh_handles = []
        mesh = mesh() if mesh is not None else load_object_mesh(name)
        if mesh is None:
            self.set_status(f"No YCB mesh for '{name}' (uv run in-grasp-fetch-ycb); showing axes only", AMBER)
        else:
            self._mesh_handles.append(self.server.scene.add_mesh_trimesh("/object/mesh/geom", mesh))
            self._mesh_handles.append(
                self.server.scene.add_mesh_simple(
                    f"{self.goal_mesh_frame.name}/geom",
                    vertices=np.asarray(mesh.vertices, dtype=np.float32),
                    faces=np.asarray(mesh.faces, dtype=np.uint32),
                    color=GOAL_COLOR,
                    opacity=0.35,
                )
            )
        self.mesh_name = name

    def set_mesh_offset(self, T: np.ndarray) -> None:
        """Mesh pose in the object frame."""
        set_pose(self.obj_mesh_frame, T)
        set_pose(self.goal_mesh_frame, T)

    def set_fingers(self, fingers: Iterable[int]) -> None:
        for h in self.tips.values():
            h.remove()
        self.tips = {
            f: self.server.scene.add_icosphere(
                f"/tips/{f}", radius=0.005, color=TIP_COLOR, visible=self._show_tips
            )
            for f in fingers
        }

    def set_path(self, points: np.ndarray) -> None:
        self.clear_path()
        self.path = self.server.scene.add_spline_catmull_rom(
            "/path", points=points, color=PATH_COLOR, visible=self._show_path
        )

    def clear_path(self) -> None:
        if self.path is not None:
            self.path.remove()
            self.path = None

    def show(self, q: np.ndarray, T_obj: np.ndarray, tip_pos: np.ndarray) -> None:
        """Hand at joints ``q`` (16), object at ``T_obj``, markers at ``tip_pos`` (4, 3)."""
        self.urdf.update_cfg(np.asarray(q)[self._to_vis])
        set_pose(self.obj_frame, T_obj)
        for f, h in self.tips.items():
            h.position = tip_pos[f]


class Player:
    """A frame slider with Play / Stop; playback runs on a background thread.

    ``show_frame(i)`` draws frame ``i``; ``frame_period()`` is the time per frame.
    """

    def __init__(
        self,
        server: viser.ViserServer,
        show_frame: Callable[[int], None],
        frame_period: Callable[[], float],
        label: str = "Step",
    ):
        self._show_frame = show_frame
        self._frame_period = frame_period
        self.n = 0
        self.gui_step = server.gui.add_slider(label, min=0, max=1, step=1, initial_value=0)
        self.gui_play = server.gui.add_button("Play", disabled=True)
        self.gui_stop = server.gui.add_button("Stop", disabled=True)
        self._thread: threading.Thread | None = None
        self._stop = False
        self._syncing = False

        @self.gui_step.on_update
        def _(_) -> None:
            if not self._syncing:
                self.show(int(self.gui_step.value))

        @self.gui_play.on_click
        def _(_) -> None:
            self.play()

        @self.gui_stop.on_click
        def _(_) -> None:
            self.stop()

    @property
    def playing(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def set_length(self, n: int) -> None:
        self.stop()
        self.n = n
        self.gui_step.max = max(1, n - 1)
        self.gui_play.disabled = n == 0
        self.gui_stop.disabled = True

    def show(self, index: int) -> None:
        if self.n == 0:
            return
        i = int(np.clip(index, 0, self.n - 1))
        self._show_frame(i)
        self._syncing = True
        try:
            self.gui_step.value = i
        finally:
            self._syncing = False

    def play(self, start: int | None = None) -> None:
        """Play from ``start`` (default: the slider position, or 0 at the end)."""
        if self.n == 0 or self.playing:
            return
        if start is None:
            start = int(self.gui_step.value)
            if start >= self.n - 1:
                start = 0
        self._stop = False
        self.gui_play.disabled = True
        self.gui_stop.disabled = False

        def worker() -> None:
            deadline = time.perf_counter()
            for i in range(start, self.n):
                if self._stop:
                    break
                self.show(i)
                # Sleep to the frame's deadline, so drawing time doesn't stretch the playback.
                deadline += self._frame_period()
                time.sleep(max(0.0, deadline - time.perf_counter()))
            self.gui_play.disabled = False
            self.gui_stop.disabled = True

        self._thread = threading.Thread(target=worker, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop = True
        t = self._thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=1.0)

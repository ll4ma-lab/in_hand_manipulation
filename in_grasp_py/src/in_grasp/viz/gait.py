"""Finger-gaiting viewer (MIGRATION.md M8 G5, M9 P4).

Plays one of Bala's recorded regrasp runs (``grasp_gaits/python/svd_r_*.p``): each finger
relocating in turn, then the in-grasp move of the object, until every contact is within 1 cm of
its target. The scene's world frame is ``palm_link``; the target contacts (fixed on the object)
are green markers, the fingertips orange ones.

"Plan this run" runs his gait loop (``in_grasp.bala_gait``) from the same start with the chosen
servers: by default his final committed C++ relocation and gait_traj servers. As committed, his
Python servers and his C++ sd/dpt servers fail; "Shell fixes" turns on the documented toggles that
get them further. The plan runs in a separate process (his servers keep process-global state) and
plays like a recorded run; "Show" switches between the two.
"""

from __future__ import annotations

import multiprocessing
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from types import SimpleNamespace

import numpy as np
import trimesh
import viser
from scipy.spatial.transform import Rotation, Slerp

from ..hand import ALLEGRO_V4_BALA
from ..kinematics import HandModel
from ..gait_data import GaitRun, available_gait_runs, load_gait_run
from ..paths import ycb_root
from .common import AMBER, GREEN, RED, HandScene, Player

FINGER_NAMES = ("index", "middle", "ring", "thumb")
TARGET_COLOR = (40, 180, 90)
FRAMES_PER_SEGMENT = 20
RELOCATION_CHOICES = ("cpp", "python")
IN_GRASP_CHOICES = ("cpp_gait_traj", "cpp_sd", "cpp_dpt", "python")
HULL_CHOICES = ("poisson", "voxel_0.9", "surviving")  # in_grasp.gait2017.HULL_RECIPES (sd and dpt only)


@dataclass
class GaitFrames:
    """A gait as frames to play."""

    joints: np.ndarray  # (N, 16)
    object_poses: np.ndarray  # (N, 4, 4) palm_link
    targets: np.ndarray  # (N, 4, 3) palm_link
    captions: list[str]


@dataclass
class _Segment:
    joints: np.ndarray  # (n, 16) keyframes
    poses: np.ndarray  # (n, 4, 4)
    targets: np.ndarray  # (n, 4, 3)
    caption: str


def _interp_poses(A: np.ndarray, B: np.ndarray, w: np.ndarray) -> np.ndarray:
    out = np.repeat(np.eye(4)[None], len(w), axis=0)
    out[:, :3, :3] = Slerp([0.0, 1.0], Rotation.from_matrix(np.stack([A[:3, :3], B[:3, :3]])))(w).as_matrix()
    out[:, :3, 3] = A[:3, 3] + w[:, None] * (B[:3, 3] - A[:3, 3])
    return out


def _frames(segments: list[_Segment], frames_per_segment: int = FRAMES_PER_SEGMENT) -> GaitFrames:
    """Keyframes interpolated so every segment plays in about ``frames_per_segment`` frames."""
    s0 = segments[0]
    joints, poses, targets, captions = [s0.joints[0]], [s0.poses[0]], [s0.targets[0]], ["Start"]
    for seg in segments:
        n = len(seg.joints) - 1
        sub = max(1, int(np.ceil(frames_per_segment / max(n, 1))))
        w = np.arange(1, sub + 1) / sub
        for i in range(n):
            joints.extend(seg.joints[i] + w[:, None] * (seg.joints[i + 1] - seg.joints[i]))
            poses.extend(_interp_poses(seg.poses[i], seg.poses[i + 1], w))
            targets.extend(seg.targets[i] + w[:, None, None] * (seg.targets[i + 1] - seg.targets[i]))
            captions.extend([seg.caption] * sub)
    return GaitFrames(np.array(joints), np.array(poses), np.array(targets), captions)


def _relocate_caption(it: int, finger: int | None) -> str:
    name = f"relocate {FINGER_NAMES[finger]}" if finger is not None else "relocation (no finger moved)"
    return f"Iteration {it}: {name}"


def recorded_frames(run: GaitRun) -> GaitFrames:
    """His run; each recorded step is a single configuration, interpolated from the previous one."""
    segments, prev, it = [], run.start, 1
    for step in run.steps:
        s = step.state
        caption = f"Iteration {it}: in-grasp move" if step.kind == "in_grasp" else _relocate_caption(it, step.finger)
        segments.append(_Segment(np.stack([prev.joints, s.joints]), np.stack([prev.object_pose, s.object_pose]),
                                 np.stack([prev.targets, s.targets]), caption))  # fmt: skip
        it += step.kind == "in_grasp"
        prev = s
    return _frames(segments)


def recorded_errors(run: GaitRun) -> list[np.ndarray]:
    """His per-iteration errors |target - contact| (4,): before each in-grasp move (the contacts he
    read then are stored with the in-grasp state), then his final errors."""
    states = [run.start] + [s.state for s in run.steps]
    errors = [
        np.linalg.norm(states[k].targets - states[k + 1].contacts, axis=1)
        for k, s in enumerate(run.steps)
        if s.kind == "in_grasp"
    ]
    return errors + [run.final_errors]


def error_table(errors: list[np.ndarray]) -> str:
    rows = ["| it | " + " | ".join(FINGER_NAMES) + " |", "|---|---|---|---|---|"]
    for k, e in enumerate(errors, start=1):
        rows.append(f"| {k} | " + " | ".join(f"{x * 1e3:.1f}" for x in e) + " |")
    return "\n".join(rows) + "\n\nErrors in mm (contact to target), after each iteration's relocations."


def plan_options(relocation: str, in_grasp: str, hulls: str, seed: int | None, shell_fixes: bool) -> dict:
    """``plan_his_run`` keyword arguments for the viewer's choices."""
    kwargs: dict = {}
    if relocation == "cpp":
        kwargs["relocation_options"] = {"seed": seed}
    if in_grasp.startswith("cpp"):
        fixes = {"c_tol_size": True, "f_dof": True} if shell_fixes and in_grasp != "cpp_gait_traj" else {}
        kwargs["in_grasp_options"] = {"seed": seed, "hulls": hulls, "fixes": fixes}
    if shell_fixes and "python" in (relocation, in_grasp):
        kwargs["shell_fixes"] = {"fill_missing_response_fields": True, "f_index_as_int64": True}
    return kwargs


def run_summary(who: str, run: GaitRun) -> str:
    return (f"{who}: **{'converged' if run.converged else 'not converged'}** after {run.iterations} iteration(s), "
            f"{run.total_time:.0f} s, final errors {', '.join(f'{e * 1e3:.1f}' for e in run.final_errors)} mm")  # fmt: skip


def gait_mesh_path(run: GaitRun, textured: bool = False):
    folder = ycb_root() / run.ycb_id / "google_16k"
    return folder / ("textured.obj" if textured and (folder / "textured.obj").exists() else "nontextured.stl")


@lru_cache(maxsize=None)
def _load_mesh(path: str) -> trimesh.Trimesh:
    return trimesh.load(path, force="mesh")


def run_gait(host: str = "0.0.0.0", port: int = 8090, run: str | None = None, block: bool = True) -> SimpleNamespace | None:
    """Start the gait viewer on recorded run ``run`` ("banana_0"; default: the first available).
    With ``block=False`` return the server, GUI handles and state instead of serving forever."""
    runs = {f"{obj}_{i}": (obj, i) for obj, i in available_gait_runs()}
    if not runs:
        raise RuntimeError("No gait runs available: the YCB meshes of the gait objects are missing (uv run in-grasp-fetch-ycb)")
    server = viser.ViserServer(host=host, port=port, verbose=False)
    scene = HandScene(server, HandModel(ALLEGRO_V4_BALA))  # Bala's gait runs: V4
    scene.goal_frame.visible = False
    hand = scene.hand

    state: dict = {"run": None, "frames": None, "caption": None, "planned": {}, "planning": None, "pool": None}
    lock = threading.Lock()
    target_markers = [
        server.scene.add_icosphere(f"/targets/{f}", radius=0.005, color=TARGET_COLOR) for f in range(4)
    ]

    def show_frame(i: int) -> None:
        with lock:
            frames = state["frames"]
        if frames is None:
            return
        q = frames.joints[i]
        scene.show(q, frames.object_poses[i], hand.tip_transforms(q)[:, :3, 3])
        for f, m in enumerate(target_markers):
            m.position = frames.targets[i][f]
        if frames.captions[i] != state["caption"]:
            state["caption"] = frames.captions[i]
            gui_caption.content = f"**{frames.captions[i]}**"

    # ---------------- GUI ----------------
    with server.gui.add_folder("Gait"):
        gui_run = server.gui.add_dropdown("Run", list(runs), initial_value=run if run in runs else next(iter(runs)))
        gui_caption = server.gui.add_markdown("")
        player = Player(server, show_frame, lambda: 1.0 / float(gui_fps.value), label="Frame")
        gui_fps = server.gui.add_slider("Playback FPS", min=5, max=60, step=1, initial_value=30)
    with server.gui.add_folder("Plan"):
        gui_relocation = server.gui.add_dropdown("Relocation", RELOCATION_CHOICES, initial_value="cpp")
        gui_in_grasp = server.gui.add_dropdown("In-grasp", IN_GRASP_CHOICES, initial_value="cpp_gait_traj")
        gui_hulls = server.gui.add_dropdown("Reachable hulls", HULL_CHOICES, initial_value="poisson")
        gui_seed = server.gui.add_number("Seed (< 0: unseeded)", initial_value=0, step=1)
        gui_fixes = server.gui.add_checkbox("Shell fixes", False)
        gui_plan = server.gui.add_button("Plan this run")
        gui_show = server.gui.add_dropdown("Show", ("Recorded", "Planned"), initial_value="Recorded")
    with server.gui.add_folder("Result"):
        gui_info = server.gui.add_markdown("")
    with server.gui.add_folder("Display"):
        show_tips = server.gui.add_checkbox("Fingertips", True)
        show_targets = server.gui.add_checkbox("Targets", True)
    scene.add_status()
    scene.set_fingers(range(4))

    @show_tips.on_update
    def _(_) -> None:
        for h in scene.tips.values():
            h.visible = show_tips.value

    @show_targets.on_update
    def _(_) -> None:
        for m in target_markers:
            m.visible = show_targets.value

    # ---------------- scene updates ----------------
    def load_frames(frames: GaitFrames, info: str) -> None:
        player.stop()
        with lock:
            state["frames"] = frames
            state["caption"] = None
        gui_info.content = info
        player.set_length(len(frames.joints))
        player.show(0)

    def show_selection() -> None:
        label = gui_run.value
        gait_run = load_gait_run(*runs[label])
        if state["run"] is None or state["run"].ycb_id != gait_run.ycb_id:
            mesh = gait_mesh_path(gait_run, textured=True)
            scene.set_object(f"gait:{gait_run.ycb_id}", np.eye(4), lambda: _load_mesh(str(mesh)))
        state["run"] = gait_run
        bala = run_summary("Bala's run", gait_run)
        header = f"**{label}**, finger order {gait_run.finger_order}  \n{bala}"
        planned = state["planned"].get(label)
        if gui_show.value == "Planned" and planned is not None:
            how, run = planned
            load_frames(recorded_frames(run), f"{header}  \n{run_summary(f'His loop with {how}', run)}\n\n"
                        + error_table(recorded_errors(run)))  # fmt: skip
            scene.set_status(f"Showing {label} planned with {how}", GREEN)
        else:
            load_frames(recorded_frames(gait_run), f"{header}\n\n" + error_table(recorded_errors(gait_run)))
            if gui_show.value == "Planned":
                scene.set_status(f"{label} hasn't been planned yet: Plan this run", AMBER)
            else:
                scene.set_status(f"Showing Bala's recorded {label}", GREEN)

    def plan() -> None:
        label = gui_run.value
        obj, index = runs[label]
        seed = int(gui_seed.value)
        how = f"{gui_relocation.value} + {gui_in_grasp.value}" + (
            f" ({gui_hulls.value} hulls)" if gui_in_grasp.value in ("cpp_sd", "cpp_dpt") else "") + (
            ", shell fixes" if gui_fixes.value else "") + (f", seed {seed}" if seed >= 0 else ", unseeded")  # fmt: skip
        kwargs = plan_options(gui_relocation.value, gui_in_grasp.value, gui_hulls.value, seed if seed >= 0 else None,
                              gui_fixes.value)  # fmt: skip
        if state["pool"] is None:
            state["pool"] = ProcessPoolExecutor(1, mp_context=multiprocessing.get_context("spawn"))
        from ..bala_gait import plan_his_run

        gui_plan.disabled = True
        scene.set_status(f"Planning {label} with his loop ({how})…", AMBER)
        future = state["pool"].submit(plan_his_run, obj, index, gui_relocation.value, gui_in_grasp.value, **kwargs)
        state["planning"] = future

        def done(f) -> None:
            gui_plan.disabled = False
            try:
                run = f.result()
            except Exception as e:  # his servers fail as committed; show where
                msg = f"{type(e).__name__}: {e}".strip().splitlines()
                scene.set_status(f"His loop stopped on {label} ({how}): {' '.join(msg)[:300]}", RED)
                return
            state["planned"][label] = (how, run)
            if gui_run.value == label:
                if gui_show.value == "Planned":
                    show_selection()
                else:
                    gui_show.value = "Planned"  # its callback shows it

        future.add_done_callback(done)

    # ---------------- callbacks ----------------
    @gui_run.on_update
    def _(_) -> None:
        show_selection()

    @gui_show.on_update
    def _(_) -> None:
        show_selection()

    @gui_plan.on_click
    def _(_) -> None:
        plan()

    show_selection()
    if not block:
        return SimpleNamespace(
            server=server,
            scene=scene,
            state=state,
            player=player,
            plan=plan,
            gui=SimpleNamespace(run=gui_run, caption=gui_caption, info=gui_info, step=player.gui_step,
                                status=scene.gui_status, relocation=gui_relocation, in_grasp=gui_in_grasp,
                                hulls=gui_hulls, seed=gui_seed, fixes=gui_fixes, plan=gui_plan, show=gui_show),
        )  # fmt: skip
    print(f"in_grasp gait viewer on http://localhost:{server.get_port()}")
    while True:
        time.sleep(10.0)

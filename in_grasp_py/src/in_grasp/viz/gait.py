"""Finger-gaiting viewer (MIGRATION.md M8, G5).

Plays one of Bala's recorded regrasp runs (``grasp_gaits/python/svd_r_*.p``), or plans the same
regrasp with the ported gait loop (``in_grasp.gait``) on a worker thread and plays that: each
finger relocating in turn, then the in-grasp move of the object, until every contact is within
1 cm of its target. The scene's world frame is ``palm_link``; the target contacts (fixed on the
object) are green markers, the fingertips orange ones.
"""

from __future__ import annotations

import threading
import time
import traceback
from dataclasses import dataclass
from functools import lru_cache
from types import SimpleNamespace

import numpy as np
import trimesh
import viser
from scipy.spatial.transform import Rotation, Slerp

from ..gait_data import GaitRun, available_gait_runs, load_gait_run
from ..paths import ycb_root
from .common import AMBER, GREEN, RED, HandScene, Player

FINGER_NAMES = ("index", "middle", "ring", "thumb")
TARGET_COLOR = (40, 180, 90)
RECORDED, PLANNED = "Bala's recorded run", "Planned (ported loop)"
# Relocation in the planned gait: his trajectory problem seeded by a single-configuration solve
# (the loop's default), or the single configuration alone (fast, like his recorded runs).
RELOCATION_T = {"Trajectory (T=10)": 10, "Single configuration (T=1)": 1}
FRAMES_PER_SEGMENT = 20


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


def _relocate_caption(it: int, finger: int | None, note: str = "") -> str:
    name = f"relocate {FINGER_NAMES[finger]}" if finger is not None else "relocation (no finger moved)"
    return f"Iteration {it}: {name}{note}"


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


def plan_frames(plan) -> GaitFrames:
    """A ``gait.GaitPlan``; targets ride with the object during in-grasp moves."""
    segments, it = [], 1
    for seg in plan.segments:
        motion = seg.object_poses @ np.linalg.inv(seg.object_poses[0])
        targets = np.einsum("nij,kj->nki", motion[:, :3, :3], seg.targets) + motion[:, None, :3, 3]
        note = "" if seg.feasible else f" (infeasible: {seg.status})"
        if seg.kind == "in_grasp":
            caption = f"Iteration {it}: in-grasp move{note}"
        else:
            caption = _relocate_caption(it, seg.finger, note)
        segments.append(_Segment(seg.joint_traj, seg.object_poses, targets, caption))
        it += seg.kind == "in_grasp"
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
        raise RuntimeError("No gait runs available: the YCB meshes of the gait objects are missing (IN_GRASP_YCB_ROOT)")
    server = viser.ViserServer(host=host, port=port, verbose=False)
    scene = HandScene(server)
    scene.goal_frame.visible = False
    hand = scene.hand

    state: dict = {"run": None, "frames": None, "caption": None, "plans": {}, "planners": {}, "planning": None}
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
        gui_source = server.gui.add_dropdown("Show", [RECORDED, PLANNED], initial_value=RECORDED)
        gui_caption = server.gui.add_markdown("")
        player = Player(server, show_frame, lambda: 1.0 / float(gui_fps.value), label="Frame")
        gui_fps = server.gui.add_slider("Playback FPS", min=5, max=60, step=1, initial_value=30)
    with server.gui.add_folder("Plan"):
        gui_reloc = server.gui.add_dropdown("Relocation", list(RELOCATION_T), initial_value=next(iter(RELOCATION_T)))
        gui_iters = server.gui.add_slider("Max iterations", min=1, max=10, step=1, initial_value=10)
        gui_plan = server.gui.add_button("Plan this run")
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
    def plan_key(label: str) -> tuple[str, int, int]:
        return label, RELOCATION_T[gui_reloc.value], int(gui_iters.value)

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
        bala = (
            f"Bala's run: **{'converged' if gait_run.converged else 'not converged'}** after {gait_run.iterations} "
            f"iteration(s), {gait_run.total_time:.0f} s, final errors "
            f"{', '.join(f'{e * 1e3:.1f}' for e in gait_run.final_errors)} mm"
        )
        if gui_source.value == RECORDED:
            load_frames(recorded_frames(gait_run), f"**{label}**, finger order {gait_run.finger_order}  \n{bala}\n\n"
                        + error_table(recorded_errors(gait_run)))  # fmt: skip
            scene.set_status(f"Showing Bala's recorded {label}", GREEN)
            return
        plan = state["plans"].get(plan_key(label))
        if plan is None:
            s = gait_run.start
            frames = GaitFrames(s.joints[None], s.object_pose[None], s.targets[None], ["Start"])
            load_frames(frames, f"**{label}**: not planned with these settings yet.  \n{bala}")
            if state["planning"] != plan_key(label):
                scene.set_status("Press 'Plan this run' to plan it with the ported loop", AMBER)
            return
        verdict = "converged" if plan.converged else "not converged"
        load_frames(plan_frames(plan), f"**{label}**, planned: **{verdict}** after {plan.iterations} in-grasp "
                    f"move(s), {plan.total_time:.0f} s solving  \n{bala}\n\n" + error_table(plan.errors))  # fmt: skip
        scene.set_status(f"Showing the planned {label} ({verdict})", GREEN if plan.converged else AMBER)

    def planner_for(gait_run: GaitRun):
        from ..gait import GaitPlanner

        if gait_run.ycb_id not in state["planners"]:
            state["planners"][gait_run.ycb_id] = GaitPlanner(gait_mesh_path(gait_run))
        return state["planners"][gait_run.ycb_id]

    def plan_worker(key: tuple[str, int, int]) -> None:
        label, T, iters = key
        t0 = time.perf_counter()
        try:
            scene.set_status(f"Planning {label}: setting up the object …", AMBER)
            gait_run = load_gait_run(*runs[label])
            gp = planner_for(gait_run)
            gp.relocation_T = T

            def progress(plan, seg) -> None:
                what = "in-grasp move" if seg.kind == "in_grasp" else f"relocated {FINGER_NAMES[seg.finger]}"
                scene.set_status(f"Planning {label}: iteration {plan.iterations + (seg.kind != 'in_grasp')}, "
                                 f"{what} ({time.perf_counter() - t0:.0f} s)", AMBER)  # fmt: skip

            s = gait_run.start
            plan = gp.plan(s.joints, s.object_pose, s.targets, finger_order=gait_run.finger_order,
                           max_iterations=iters, progress=progress)  # fmt: skip
            state["plans"][key] = plan
            state["planning"] = None
            if gui_run.value == label:
                if gui_source.value == PLANNED:
                    show_selection()
                else:
                    gui_source.value = PLANNED  # runs show_selection()
            else:
                scene.set_status(f"Planned {label}; select it to watch", GREEN)
        except Exception as e:  # noqa: BLE001 - report it in the GUI
            traceback.print_exc()
            state["planning"] = None
            scene.set_status(f"Planning {label} failed: {e}", RED)
        finally:
            gui_plan.disabled = False

    def start_plan() -> threading.Thread | None:
        if state["planning"] is not None:
            return None
        key = plan_key(gui_run.value)
        state["planning"] = key
        gui_plan.disabled = True
        t = threading.Thread(target=plan_worker, args=(key,), daemon=True)
        state["plan_thread"] = t
        t.start()
        return t

    # ---------------- callbacks ----------------
    @gui_run.on_update
    def _(_) -> None:
        show_selection()

    @gui_source.on_update
    def _(_) -> None:
        show_selection()

    @gui_reloc.on_update
    def _(_) -> None:
        if gui_source.value == PLANNED:
            show_selection()

    @gui_iters.on_update
    def _(_) -> None:
        if gui_source.value == PLANNED:
            show_selection()

    @gui_plan.on_click
    def _(_) -> None:
        start_plan()

    show_selection()
    if not block:
        return SimpleNamespace(
            server=server,
            scene=scene,
            state=state,
            player=player,
            start_plan=start_plan,
            gui=SimpleNamespace(run=gui_run, source=gui_source, reloc=gui_reloc, iters=gui_iters, plan=gui_plan,
                                caption=gui_caption, info=gui_info, step=player.gui_step, status=scene.gui_status),
        )  # fmt: skip
    print(f"in_grasp gait viewer on http://localhost:{server.get_port()}")
    while True:
        time.sleep(10.0)

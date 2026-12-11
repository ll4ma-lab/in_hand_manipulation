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
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
import viser

from ..config import SEEDS, WEIGHT_NAMES, PlannerSettings, WeightOverrides
from ..kinematics import THUMB, pose_error
from ..paths import cache_root, snopt_library
from ..planner import (
    DRIFT_LIMITED_VARIANTS,
    PRESETS,
    Planner,
    Request,
    Result,
    SolverOptions,
    available_variants,
    drift_limit,
    plan_two_stage,
    wr_for_drift,
)
from ..rigid import finger_drift

WEIGHT_LABELS = (
    "wo: rigidity orientation",
    "wr: rigidity position",
    "wd: goal pose",
    "wi: smoothness",
    "velocity limit",
)
WEIGHT_STEPS = (0.001, 0.001, 0.1, 0.001, 0.05)
SUBSTEPS = 8  # animation frames per planned step (linear joint interpolation)
DRIFT_SLIDER_MM = (0.5, 45.0, 0.5)  # min, max, step; Bala's rr preset is 44.7 mm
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
    # seeds the solve: a (T+1, 16) trajectory (Bala's initial_jtraj) or (16,) final joints (his final_joints),
    # e.g. in_grasp.rigid.rigid_path to the pose nearest the goal that holds the contacts
    rigid_seed: np.ndarray | None = None
    rigid: Any = None  # the RigidPose behind rigid_seed, for display


@dataclass
class PlanOutcome:
    key: Any
    request: Request
    result: Result
    seed: str  # how the solve was started: "warm start", "rigid IK seed" or "two-stage"
    solve_time: float  # seconds in the solver(s)
    wall_time: float  # seconds for the whole job
    q: np.ndarray  # (N, 16) animation frames
    T_obj: np.ndarray  # (N, 4, 4)
    tip_pos: np.ndarray  # (N, 4, 3)
    drift: dict[int, float] = field(default_factory=dict)  # finger -> largest drift from its place (m)
    rigid: Any = None  # PlanJob.rigid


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
    """The first feasible of: Bala's seeded solve from ``job.rigid_seed`` (when given: a trajectory, his
    initial_jtraj, or final joints, his final_joints); a warm start from ``prev`` (same key and T, when
    asked); the benchmark's two-stage solve. Returns the plan with its animation frames and each contact
    finger's drift."""
    t0 = time.perf_counter()
    res, spent = None, 0.0
    if job.rigid_seed is not None:
        seed_q = np.asarray(job.rigid_seed, dtype=float)
        seeded = (dict(initial_jtraj=seed_q, final_joints=None) if seed_q.ndim == 2
                  else dict(final_joints=seed_q, initial_jtraj=None))
        res = planner.plan(dataclasses.replace(job.request, **seeded), job.options)
        seed, spent = "rigid IK seed", spent + res.solve_time
        if not res.feasible:  # try the next
            res = None
    seedable = prev is not None and prev.key is job.key and len(prev.result.joint_traj) == job.request.T + 1
    if res is None and job.warm_start and seedable:
        res = planner.plan(dataclasses.replace(job.request, initial_jtraj=prev.result.joint_traj), job.options)
        seed, spent = "warm start", spent + res.solve_time
        if not res.feasible:
            res = None
    if res is None:
        first, res = plan_two_stage(planner, job.request, job.options)
        seed, spent = "two-stage", spent + first.solve_time + res.solve_time
    q = densify(res.joint_traj, SUBSTEPS)
    T_obj, tip_pos = frames(planner, q, job.request.object_pose)
    drift = finger_drift(planner, res.joint_traj, job.request.fingers)
    return PlanOutcome(job.key, job.request, res, seed, spent, time.perf_counter() - t0, q, T_obj, tip_pos,
                       drift, job.rigid)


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
    """The "Planner" GUI folder, started from :class:`~in_grasp.config.PlannerSettings`: variant, weight
    preset, fingers, T, warm start, live, Plan, the status line, and the Weights and Solver sub-folders.
    With ``rigidity=True`` (the grasp demo) also the finger drift limit, the seed choice and Save settings.
    Must be built inside no other folder."""

    def __init__(
        self,
        server: viser.ViserServer,
        scene,
        get_planner: Callable[[str], Planner],
        settings: PlannerSettings,
        finger_hint: str | None = None,
        rigidity: bool = False,
    ):
        self._get_planner = get_planner
        self.settings = settings
        self.rigidity = rigidity
        weights = settings.weights_list()
        same = [k for k in range(5) if not (k == 1 and settings.limits_drift)]  # wr follows the drift limit
        preset = settings.preset if all(PRESETS[settings.preset][k] == weights[k] for k in same) else "custom"
        self._last_preset = settings.preset
        lo, hi, step = DRIFT_SLIDER_MM
        with server.gui.add_folder("Planner"):
            self.variant = server.gui.add_dropdown("Variant", available_variants(), initial_value=settings.variant)
            self.preset = server.gui.add_dropdown("Preset", [*PRESETS, "custom"], initial_value=preset)
            self.drift = None
            if rigidity:
                limit = settings.finger_drift_limit_mm or drift_limit(weights[1]) * 1e3
                self.drift = server.gui.add_slider(
                    "Finger drift limit (mm)", min=lo, max=hi, step=step, initial_value=float(np.clip(limit, lo, hi)),
                    hint="How far each contact fingertip may move from its place on the object (rr_const only; "
                         "sets wr = 1e-4 / limit²). Bala's rr preset: 44.7 mm",
                )
            self.fingers = [server.gui.add_checkbox(label, True, hint=finger_hint) for label in FINGER_LABELS]
            self.T = server.gui.add_slider("T (steps)", min=1, max=30, step=1, initial_value=settings.T)
            self.seed = None
            if rigidity:
                self.seed = server.gui.add_dropdown(
                    "Seed", list(SEEDS), initial_value=settings.seed,
                    hint="rigid_ik: start from the joints that carry the object nearest the goal with every "
                         "contact held; two_stage: Bala's benchmark solve",
                )
            self.warm = server.gui.add_checkbox(
                "Warm start", settings.warm_start,
                hint="Seed with the previous plan (same grasp or goal, same T)",
            )
            self.live = server.gui.add_checkbox("Live", False, hint="Replan while the gizmo is dragged")
            self.plan = server.gui.add_button("Plan")
            scene.add_status()
            with server.gui.add_folder("Weights", expand_by_default=False):
                self.weights = [
                    server.gui.add_number(label, initial_value=w, min=0.0, step=step)
                    for label, w, step in zip(WEIGHT_LABELS, weights, WEIGHT_STEPS)
                ]
            with server.gui.add_folder("Solver", expand_by_default=False):
                has_snopt = get_planner(settings.variant).has_snopt
                # SNOPT (his solver) first when the build supports it and its library is found
                options = ["snopt", "ipopt"] if has_snopt and snopt_library() else ["ipopt"]
                name = settings.solver_name(has_snopt)
                self.solver = server.gui.add_dropdown(
                    "Solver", options, initial_value=name if name in options else options[0]
                )
                self.snopt_lib = server.gui.add_text(
                    "SNOPT library", snopt_library() or "", visible=has_snopt, hint="libsnopt7_c_ppnf.so"
                )
                self.time_limit = server.gui.add_number(
                    "Time limit (s)", initial_value=settings.solver.time_limit_s, min=0.0, step=0.5
                )
            self.save = self.saved = None
            if rigidity:
                self.save = server.gui.add_button(
                    "Save settings", hint="Write these planner settings to a YAML file (--planner-config)"
                )
                self.saved = server.gui.add_markdown("")

        syncing = {"weights": False}

        def set_weights(values) -> None:
            syncing["weights"] = True
            try:
                for w, v in zip(self.weights, values):
                    w.value = float(v)
            finally:
                syncing["weights"] = False

        def sync_wr() -> None:
            """wr follows the drift slider under rr_const; it's an editable cost weight otherwise."""
            limited = self.drift_limited
            self.weights[1].disabled = limited
            if self.drift is not None:
                self.drift.disabled = self.variant.value not in DRIFT_LIMITED_VARIANTS
            if limited:
                set_weights([w.value for w in self.weights[:1]] + [wr_for_drift(self.drift.value * 1e-3)]
                            + [w.value for w in self.weights[2:]])

        @self.variant.on_update
        def _(_) -> None:
            snopt = get_planner(self.variant.value).has_snopt
            self.solver.options = ["snopt", "ipopt"] if snopt and snopt_library() else ["ipopt"]
            self.snopt_lib.visible = snopt
            if self.variant.value in VARIANT_PRESETS:
                self.preset.value = VARIANT_PRESETS[self.variant.value]
            elif self.preset.value in PRESETS:  # restore the preset's wr when leaving rr_const
                set_weights(PRESETS[self.preset.value])
            sync_wr()

        @self.preset.on_update
        def _(_) -> None:
            if self.preset.value in PRESETS:
                self._last_preset = self.preset.value
                set_weights(PRESETS[self.preset.value])
                sync_wr()

        if self.drift is not None:

            @self.drift.on_update
            def _(_) -> None:
                sync_wr()

        for w in self.weights:

            @w.on_update
            def _(_) -> None:
                if not syncing["weights"]:
                    self.preset.value = "custom"

        if self.save is not None:

            @self.save.on_click
            def _(_) -> None:
                try:
                    self.save_settings()
                except Exception as e:  # keep the UI alive
                    self.saved.content = f"Couldn't save: {e}"

        sync_wr()

    @property
    def drift_limited(self) -> bool:
        """Whether the drift slider sets wr (rr_const with the slider shown)."""
        return self.drift is not None and self.variant.value in DRIFT_LIMITED_VARIANTS

    def drift_limit_mm(self) -> float | None:
        """The drift limit the next plan obeys (mm), or None when the variant doesn't limit drift."""
        if self.variant.value not in DRIFT_LIMITED_VARIANTS:
            return None
        return drift_limit(float(self.weights[1].value)) * 1e3

    def seed_mode(self) -> str:
        return self.seed.value if self.seed is not None else self.settings.seed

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
            max_iterations=self.settings.solver.max_iterations,
            shift_inequalities=self.settings.solver.shift_inequalities,
        )

    def make_job(self, key: Any, request: Request, animate: bool) -> PlanJob:
        return PlanJob(key, request, self.options(), self.variant.value, self.warm.value, animate)

    def save_settings(self, path=None):
        """Write :meth:`current_settings` to ``path`` (default ``<cache_root()>/planner-<time>.yaml``); returns it."""
        path = path if path is not None else cache_root() / f"planner-{time.strftime('%Y%m%d-%H%M%S')}.yaml"
        path = self.current_settings().save(path, "# planner settings saved from the grasp demo; pass with "
                                                  "--planner-config")
        if self.saved is not None:
            self.saved.content = f"Saved to `{path}`"
        return path

    def current_settings(self) -> PlannerSettings:
        """The GUI's values as settings (unchanged ones, such as contact_check, from the loaded file)."""
        s = self.settings
        values = dict(zip(WEIGHT_NAMES, (float(w.value) for w in self.weights)))
        preset = self.preset.value if self.preset.value in PRESETS else self._last_preset
        base = dict(zip(WEIGHT_NAMES, PRESETS[preset]))
        over = {k: (None if abs(values[k] - base[k]) <= 1e-12 else values[k]) for k in WEIGHT_NAMES}
        if self.drift_limited:
            drift, over["wr"] = float(self.drift.value), None
        elif over["wr"] is None:
            drift = float(self.drift.value) if self.drift is not None else s.finger_drift_limit_mm
        else:
            drift = None
        out = dataclasses.replace(
            s,
            variant=self.variant.value,
            preset=preset,
            finger_drift_limit_mm=drift,
            weights=WeightOverrides(**over),
            T=int(self.T.value),
            seed=self.seed_mode(),
            warm_start=bool(self.warm.value),
            solver=dataclasses.replace(s.solver, name=self.solver.value, time_limit_s=float(self.time_limit.value)),
        )
        out.check("GUI")
        return out

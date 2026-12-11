"""Python API for the C++ in-grasp planner (MIGRATION.md M3).

Each method variant is compiled into its own extension module
(``in_grasp._rr_const``, ``in_grasp._rr_cost``), because every method source
defines the same C++ class. :class:`Planner` loads one by name::

    from in_grasp import Planner, Request, plan_two_stage
    from in_grasp.data import load_goal_poses

    planner = Planner()                                   # rr_const, the server's default
    req = Request.from_goal(load_goal_poses()[0], weights=PRESETS["rr"])
    first, result = plan_two_stage(planner, req)          # what the benchmark ran

Conventions are those of :mod:`in_grasp.kinematics`: 4x4 poses in
``palm_link``, 16 joints ordered index, middle, ring, thumb.
"""

from __future__ import annotations

import dataclasses
import importlib
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence

import numpy as np

from .hand import DEFAULT_HAND, HANDS, HandSpec
from .paths import PLANNER_URDF, snopt_library

VARIANTS = ("rr_const", "rr_cost", "ik_rigid", "point_contact")
DEFAULT_VARIANT = "rr_const"
NUM_JOINTS = 16
THUMB = 3

# generate_in_grasp.py:182-186. Order [wo, wr, wd, wi, vel_limit]: relaxed-rigidity orientation
# and position weights, desired-pose weight, smoothness weight (waypoint tracking on rr_cost),
# joint velocity limit.
PRESETS: dict[str, tuple[float, ...]] = {
    "rr": (0.001, 0.05, 1.0, 0.01, 0.4),   # relaxed rigidity
    "rpo": (0.001, 0.05, 1.0, 0.0, 0.4),   # relaxed position-orientation
    "rp": (0.0, 0.05, 1.0, 0.0, 0.4),      # relaxed position
    "pc": (0.0, 0.05, 1.0, 0.0, 0.4),      # point contact
    "ik": (0.1, 0.1, 1.0, 0.0, 0.4),       # rigid IK
}

# A plan is feasible when every inequality g(x) <= CONSTRAINT_TOL (planner.cpp kConstraintTol)
CONSTRAINT_TOL = 1e-4
# The variant whose relaxed-rigidity position term is a constraint; in the others wr weighs a cost
DRIFT_LIMITED_VARIANTS = ("rr_const",)


def drift_limit(wr: float, c_tol: float = CONSTRAINT_TOL) -> float:
    """How far (m) rr_const lets each non-thumb contact fingertip drift from its starting position
    relative to the thumb tip, for position weight ``wr``.

    Bala's rr_const (in_grasp_rr_const.cpp:357-393) constrains, for each such finger at every step,
    ``wr * |p_f - (T_thumb T_thumb0^-1 T_f0).p|^2 <= c_tol``, so the bound is ``sqrt(c_tol / wr)``:
    44.7 mm for his ``PRESETS["rr"]`` (wr = 0.05), where his benchmark plans sit (median 43 mm).
    The orientation term constrains one axis only (wo, the rolling axis), within ``sqrt(c_tol / wo)``.
    """
    return float(np.sqrt(c_tol / wr)) if wr > 0 else float("inf")


def wr_for_drift(limit: float, c_tol: float = CONSTRAINT_TOL) -> float:
    """The rr_const position weight that limits fingertip drift to ``limit`` (m); see :func:`drift_limit`."""
    if limit <= 0:
        raise ValueError("the drift limit must be positive")
    return float(c_tol / limit**2)


# Ipopt::ApplicationReturnStatus (IpReturnCodes_inc.h)
IPOPT_STATUS = {
    0: "Solve_Succeeded",
    1: "Solved_To_Acceptable_Level",
    2: "Infeasible_Problem_Detected",
    3: "Search_Direction_Becomes_Too_Small",
    4: "Diverging_Iterates",
    5: "User_Requested_Stop",
    6: "Feasible_Point_Found",
    -1: "Maximum_Iterations_Exceeded",
    -2: "Restoration_Failed",
    -3: "Error_In_Step_Computation",
    -4: "Maximum_CpuTime_Exceeded",
    -5: "Maximum_WallTime_Exceeded",
    -10: "Not_Enough_Degrees_Of_Freedom",
    -11: "Invalid_Problem_Definition",
    -12: "Invalid_Option",
    -13: "Invalid_Number_Detected",
    -100: "Unrecoverable_Exception",
    -101: "NonIpopt_Exception_Thrown",
    -102: "Insufficient_Memory",
    -199: "Internal_Error",
}
# SNOPT 7 INFO codes a solve can end with (SNOPT 7.5 src/sn04wrap.f)
SNOPT_STATUS = {
    1: "optimality conditions satisfied",
    2: "feasible point found",
    3: "requested accuracy could not be achieved",
    11: "infeasible linear constraints",
    12: "infeasible linear equality constraints",
    13: "nonlinear infeasibilities minimized",
    14: "linear infeasibilities minimized",
    21: "unbounded objective",
    22: "constraint violation limit reached",
    31: "iteration limit reached",
    32: "major iteration limit reached",
    33: "the superbasics limit is too small",
    34: "time limit reached",
    41: "current point cannot be improved",
    42: "singular basis",
    43: "cannot satisfy the general constraints",
    44: "ill-conditioned null-space basis",
    45: "unable to compute acceptable LU factors",
    56: "irregular or badly scaled problem functions",
    61: "undefined function at the first feasible point",
    62: "undefined function at the initial point",
    63: "unable to proceed into undefined region",
}

# The solvers keep global state (SNOPT, MUMPS inside IPOPT), so every planner in the process
# solves one at a time. The C++ solve releases the GIL, so other Python threads keep running.
_SOLVE_LOCK = threading.Lock()


def load_variant(variant: str):
    """The extension module compiled with ``variant``'s method source."""
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant {variant!r}; expected one of {VARIANTS}")
    try:
        return importlib.import_module(f"in_grasp._{variant}")
    except ImportError as e:
        raise ImportError(
            f"in_grasp._{variant} is not built; run `uv sync` in the in_hand_manipulation checkout"
        ) from e


def available_variants() -> list[str]:
    out = []
    for v in VARIANTS:
        try:
            load_variant(v)
        except ImportError:
            continue
        out.append(v)
    return out


@dataclass
class Config:
    """Robot model for the C++ planner. The defaults are Bala's V4 (``allegro.yaml``); use
    :meth:`for_hand`, as :class:`Planner` does, to get a :class:`~in_grasp.hand.HandSpec`'s."""

    urdf_path: str | Path = PLANNER_URDF
    base_frames: tuple[str, ...] = ("palm_link",) * 4
    ee_frames: tuple[str, ...] = ("index_tip", "middle_tip", "ring_tip", "thumb_tip")
    joint_names: tuple[str, ...] = tuple(
        f"{f}_joint_{j}" for f in ("index", "middle", "ring", "thumb") for j in range(4)
    )
    # hand_coll_links; the server builds chains for them, the in-grasp methods don't use them
    link_names: tuple[str, ...] = tuple(
        f"{f}_{link}"
        for f in ("index", "middle", "ring", "thumb")
        for link in ("link_0", "link_1", "link_2", "tip")
    )

    @classmethod
    def for_hand(cls, hand: HandSpec) -> Config:
        return cls(
            urdf_path=hand.urdf,
            base_frames=(hand.palm_frame,) * 4,
            ee_frames=hand.contact_frames,
            joint_names=hand.joint_names,
            link_names=hand.collision_links,
        )


@dataclass
class Request:
    """One planning request (``InGraspManipulation.srv``), poses in ``palm_link``."""

    init_joints: np.ndarray
    object_pose: np.ndarray
    desired_object_pose: np.ndarray
    weights: Sequence[float] = PRESETS["rr"]
    fingers: Sequence[int] = (0, 1, 2, 3)  # fingers in contact; must include the thumb
    rigid_finger: int = THUMB  # the methods only support the thumb
    T: int = 10
    initialize_opt: bool = True  # seed the solver (otherwise pagmo draws a random start)
    final_joints: np.ndarray | None = None  # seed: linear interpolation to these joints
    initial_jtraj: np.ndarray | None = None  # seed: a (T+1, 16) trajectory; ignored if T differs
    legacy_finger_offsets: bool = False  # the original server's offset layout (regression checks)

    @classmethod
    def from_goal(cls, goal, **kwargs) -> Request:
        """A request for a benchmark goal (:class:`in_grasp.data.Goal`)."""
        from .kinematics import pose6_to_matrix

        return cls(
            init_joints=goal.grasp,
            object_pose=pose6_to_matrix(goal.initial_pose),
            desired_object_pose=pose6_to_matrix(goal.desired_pose),
            fingers=goal.fingers,
            **kwargs,
        )


@dataclass
class SolverOptions:
    # "snopt" | "ipopt"; SNOPT (his solver) when its library is found, else IPOPT
    solver: str = field(default_factory=lambda: "snopt" if snopt_library() else "ipopt")
    # SNOPT C library for pagmo_plugins_nonfree; defaults to $IN_GRASP_SNOPT_LIB, else the
    # libsnopt7_c_ppnf.so that scripts/build_snopt.sh installs
    snopt_library: str | None = field(default_factory=snopt_library)
    snopt_minor_version: int = 5  # SNOPT 7.x; 2..6 share one C API (7.5-1.4 is in hand)
    time_limit: float = 0.0  # seconds, <= 0 means none
    max_iterations: int = 500  # SNOPT major iterations / IPOPT max_iter
    seed: int = 0  # population seed (his server's was random); matters only with initialize_opt=False
    verbosity: int = 0
    # solve g(x) <= c_tol instead of g(x) <= 0 for the methods' squared-error inequalities; None =
    # always with IPOPT, with SNOPT only for rr_const (which stalls without it, even with his
    # rr_const options; MIGRATION.md M5, M9 F2). Under SNOPT this also tightens "Major feasibility
    # tolerance" from his 1e-4 to 1e-6 (ppnf takes it from the problem's c_tol).
    shift_inequalities: bool | None = None
    # extra options for the chosen solver (SNOPT or IPOPT names), applied after the defaults
    integer_options: dict[str, int] = field(default_factory=dict)
    numeric_options: dict[str, float] = field(default_factory=dict)


class SolverOutcome:
    """Status helpers for results that carry ``solver`` and ``solver_status``."""

    solver: str
    solver_status: int

    @property
    def converged(self) -> bool:
        """The solver reports success (IPOPT: succeeded or acceptable; SNOPT: INFO 1)."""
        return self.solver_status in ((0, 1) if self.solver == "ipopt" else (1,))

    @property
    def status_text(self) -> str:
        names = IPOPT_STATUS if self.solver == "ipopt" else SNOPT_STATUS
        return f"{names.get(self.solver_status, 'unknown')} ({self.solver_status})"


@dataclass(frozen=True)
class Result(SolverOutcome):
    joint_traj: np.ndarray  # (T+1, 16); row 0 = init_joints, fingers not in the request stay put
    obj_traj: np.ndarray  # (T+1, 4, 4); the object follows the thumb tip
    final_object_pose: np.ndarray  # (4, 4)
    solve_time: float  # seconds in the solver
    initial_cost: float
    final_cost: float
    max_constraint_violation: float
    feasible: bool  # every constraint within CONSTRAINT_TOL = 1e-4
    solver_status: int  # Ipopt::ApplicationReturnStatus or SNOPT INFO
    solver: str
    variant: str


def solver_options_to_ext(ext, options: SolverOptions | None):
    """The extension module's SolverOptions for ``options`` (defaults when None)."""
    options = options if options is not None else SolverOptions()
    opts = ext.SolverOptions()
    opts.solver = options.solver
    opts.snopt_library = str(options.snopt_library or "")
    opts.snopt_minor_version = int(options.snopt_minor_version)
    opts.time_limit = float(options.time_limit)
    opts.max_iterations = int(options.max_iterations)
    opts.seed = int(options.seed)
    opts.verbosity = int(options.verbosity)
    opts.shift_inequalities = -1 if options.shift_inequalities is None else int(options.shift_inequalities)
    opts.integer_options = {str(k): int(v) for k, v in options.integer_options.items()}
    opts.numeric_options = {str(k): float(v) for k, v in options.numeric_options.items()}
    return opts


def _array(name: str, value, shape: tuple[int, ...]) -> np.ndarray:
    a = np.asarray(value, dtype=float)
    if a.shape != shape:
        raise ValueError(f"{name} must have shape {shape}, got {a.shape}")
    return a


class Planner:
    """The relaxed-rigidity planner compiled with one method variant."""

    def __init__(
        self, config: Config | None = None, variant: str = DEFAULT_VARIANT, hand: HandSpec | None = None
    ):
        """``hand`` (default :data:`~in_grasp.hand.DEFAULT_HAND`, the Allegro V5) sets the robot model
        unless ``config`` is given."""
        if config is None:
            self.hand = hand if hand is not None else DEFAULT_HAND
            config = Config.for_hand(self.hand)
        else:
            self.hand = hand if hand is not None else next(
                (h for h in HANDS.values() if Config.for_hand(h) == config), None
            )
        self.config = config
        self.variant = variant
        self._ext = load_variant(variant)
        cfg = self._ext.Config()
        for f in dataclasses.fields(self.config):
            value = getattr(self.config, f.name)
            setattr(cfg, f.name, str(value) if f.name == "urdf_path" else list(value))
        if not Path(cfg.urdf_path).is_file():
            raise FileNotFoundError(cfg.urdf_path)
        self._planner = self._ext.Planner(cfg)
        self.lower_limits = np.array(self._planner.lower_limits)
        self.upper_limits = np.array(self._planner.upper_limits)

    @classmethod
    def from_settings(cls, settings, hand: HandSpec | None = None) -> Planner:
        """A planner for :class:`in_grasp.config.PlannerSettings` (its variant); see ``settings.request_kwargs()``
        and ``settings.solver_options()`` for the rest."""
        return cls(variant=settings.variant, hand=hand)

    @property
    def has_snopt(self) -> bool:
        return bool(self._ext.HAS_SNOPT)

    def _to_ext(self, request: Request, options: SolverOptions | None):
        req = self._ext.Request()
        req.init_joints = np.asarray(request.init_joints, dtype=float).ravel()
        req.object_pose = _array("object_pose", request.object_pose, (4, 4))
        req.desired_object_pose = _array("desired_object_pose", request.desired_object_pose, (4, 4))
        req.weights = [float(w) for w in request.weights]
        req.fingers = [int(f) for f in request.fingers]
        req.rigid_finger = int(request.rigid_finger)
        req.T = int(request.T)
        req.initialize_opt = bool(request.initialize_opt)
        if request.final_joints is not None:
            req.final_joints = np.asarray(request.final_joints, dtype=float).ravel()
        if request.initial_jtraj is not None:
            req.initial_jtraj = np.atleast_2d(np.asarray(request.initial_jtraj, dtype=float))
        req.legacy_finger_offsets = bool(request.legacy_finger_offsets)
        return req, solver_options_to_ext(self._ext, options)

    def validate(self, request: Request, options: SolverOptions | None = None) -> None:
        """Raises ValueError when ``plan`` would reject the request."""
        self._ext.validate(*self._to_ext(request, options))

    def plan(self, request: Request, options: SolverOptions | None = None) -> Result:
        req, opts = self._to_ext(request, options)
        with _SOLVE_LOCK:
            r = self._planner.plan(req, opts)
        return Result(
            joint_traj=np.array(r.joint_traj),
            obj_traj=np.stack(r.obj_traj),
            final_object_pose=np.array(r.final_object_pose),
            solve_time=r.solve_time,
            initial_cost=r.initial_cost,
            final_cost=r.final_cost,
            max_constraint_violation=r.max_constraint_violation,
            feasible=r.feasible,
            solver_status=r.solver_status,
            solver=r.solver,
            variant=self.variant,
        )

    def fingertip_pose(self, q: np.ndarray, finger: int) -> np.ndarray:
        """Finger ``finger``'s tip in ``palm_link`` with the planner's KDL model."""
        q = _array("q", q, (NUM_JOINTS,))
        with _SOLVE_LOCK:  # the KDL solvers are shared with plan()
            return np.array(self._planner.fingertip_pose(q, int(finger)))


def plan_two_stage(
    planner: Planner, request: Request, options: SolverOptions | None = None
) -> tuple[Result, Result]:
    """The benchmark's two solves (generate_in_grasp.py:110-116).

    A T=1 solve with no smoothing term and a loose velocity limit (10.5)
    finds the final joints; then ``request`` is solved seeded with them by
    linear interpolation. Returns ``(first, second)``; ``second`` is the plan.
    """
    weights = list(request.weights)
    if len(weights) < 5:
        raise ValueError("weights needs at least 5 entries [wo, wr, wd, wi, vel_limit]")
    weights[3] = 0.0
    weights[4] = 10.5
    first = planner.plan(
        dataclasses.replace(request, weights=weights, T=1, final_joints=None, initial_jtraj=None),
        options,
    )
    second = planner.plan(dataclasses.replace(request, final_joints=first.joint_traj[-1]), options)
    return first, second

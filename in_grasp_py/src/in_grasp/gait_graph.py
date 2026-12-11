"""A finger-gaiting graph over a grasp library, built lazily (Allegro V5).

Nodes are the library's grasps (:class:`~in_grasp.grasp_library.GraspLibrary`): an object pose, joints and the
fingertips in contact. An edge from a hand *state* (a node's grasp, or where an earlier edge left the hand) to node j
answers: can the hand carry the object to j's pose with relaxed rigidity (its contacts held, Bala's rr_const), and then
switch to j's contacts: bring j's new fingers onto j's contact places and take the fingers j doesn't use off, along
paths clear of the object and keeping the grasp in force closure? Edges are computed only when asked and cached.

Step 1 of the gait loop is :meth:`GaitGraph.expand` on the start: edges to the grasps near the final goal first (is it
reachable in one step?), then to nearby grasps with a different set of fingertips (a new finger comes in; from four
fingertips, one may only lift off), ranked by how close the move gets the object to the goal. :meth:`GaitGraph.verify` plans the chosen edge's move with Bala's planner (SNOPT when built) and
redoes the switch from where the plan ends. The edge's end state is where the next expansion starts.

- Pose reachability (:func:`in_grasp.rigid.closest_rigid`) depends only on the state and the target pose, so it is
  computed once per (state, library pose) and shared by the ~70 grasps at one pose.
- After a switch the fingers that stayed hold the places the move left them at, so an end state is at node j's pose
  and contact set but not exactly at q_j.
- The contact switch is kinematic: fingertip IK (the planner's KDL model) to j's contact place via a pre-contact
  point out along the surface normal, clearance from the object's signed-distance grid on points sampled over the
  moving finger's collision meshes, and Ferrari–Canny ε (:mod:`in_grasp.grasp_quality`) of the contact sets. Bala's
  own relocation problem (:mod:`in_grasp.relocation`) is for his V4 hand only. The other fingers stay put, so only
  the moving finger is checked against the object; palm contacts aren't modelled.
"""

from __future__ import annotations

import threading
import time
from collections import Counter
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
import trimesh
from scipy.optimize import least_squares

from .config import PlannerSettings
from .grasp_library import GraspLibrary, pose_errors
from .grasp_quality import ferrari_canny, fingertip_contacts
from .hand import ALLEGRO_V5, FINGERS, HandSpec
from .kinematics import HandModel
from .planner import DRIFT_LIMITED_VARIANTS, Planner, Request
from .rigid import closest_rigid, rigid_path, roll_limit
from .sdf import SignedDistanceGrid

FINGERTIP_TYPES = ("3f", "4f")  # library grasp types a switch can go to (palm contacts aren't modelled)

# Reasons an edge isn't reachable, in the order they are checked.
NOT_REACHED = "pose not reached with the contacts held"
TOO_FAR = "too far from the current pose"
IK_FAILED = "a new finger can't reach its contact"
COLLIDES = "a moving finger hits the object"
NO_CLOSURE = "no force closure after the switch"
NO_CLOSURE_DURING = "no force closure during the switch"
PLAN_FAILED = "Bala's planner found no plan that holds the contacts"


@dataclass
class GaitParams:
    sigma_pos: float = 0.005  # m, a pose's distance in standard deviations: sqrt((Δpos/σ_pos)² + (Δrot/σ_rot)²)
    sigma_rot: float = np.radians(15.0)
    k_sigma: float = 2.0  # a move reaches node j when it ends within this many σ of j's pose; goal nodes likewise
    max_dpos: float = 0.04  # m: target poses farther from the current pose aren't tried (the move is local)
    max_drot: float = np.radians(60.0)
    pose_budget: int = 60  # target poses tried per expansion, nearest first
    per_pose: int = 10  # grasps tried per reachable pose (best ε first)
    approach: float = 0.010  # m: pre-contact / lift-off distance along the surface normal
    clearance: float = 0.002  # m: a moving finger's clearance from the object, away from its contact
    touch_tolerance: float = 0.0015  # m: penetration allowed near a contact (the SDF's accuracy is ~its 2 mm pitch)
    ik_tolerance: float = 0.002  # m: fingertip IK error accepted
    path_steps: int = 8  # joint-space steps per switch segment
    mu: float = 0.5  # friction coefficient (grasps.yaml's)
    types: tuple[str, ...] = FINGERTIP_TYPES

    def distance(self, dpos, drot):
        return np.sqrt((np.asarray(dpos) / self.sigma_pos) ** 2 + (np.asarray(drot) / self.sigma_rot) ** 2)


@dataclass(frozen=True)
class HandState:
    """The hand holding the object: joints, object pose (palm_link), fingertips in contact, and the library node it
    is at (None for a state that isn't one)."""

    q: np.ndarray
    object_pose: np.ndarray
    fingers: tuple[int, ...]
    node: int | None


@dataclass
class Reach:
    """Relaxed-rigidity reachability of one library pose from a state (shared by every grasp at that pose)."""

    reachable: bool
    q: np.ndarray  # joints that carry the object there with the contacts held (closest_rigid)
    object_pose: np.ndarray
    dpos: float  # m, reached pose vs the library pose
    drot: float  # rad
    d: float  # σ
    finger_residual: float  # m
    seconds: float
    moved_pos: float = 0.0  # m, how far the move carries the object (centre of mass) from the state's pose
    moved_rot: float = 0.0  # rad


@dataclass
class Switch:
    """Bringing the new fingers onto their contacts, then taking the dropped fingers off."""

    ok: bool
    reason: str | None
    new: tuple[int, ...]
    dropped: tuple[int, ...]
    staying: tuple[int, ...]
    path: np.ndarray  # (n, 16) joints from the reached state to the end state (empty without a switch)
    phases: list[tuple[str, int, int]]  # (caption, first row, last row) of path
    eps_before: float
    eps_during: float
    eps_after: float
    min_clearance: float  # m, over the segments away from the contacts
    ik_error: float  # m, the new fingers' largest IK error
    end_fingers: tuple[int, ...]


@dataclass
class Edge:
    source: Any  # the state's key in GaitGraph.states
    target: int  # library index
    reachable: bool
    reason: str | None
    reach: Reach | None
    switch: Switch | None
    goal_node: bool = False  # the target is within kσ of the final goal
    d_goal: float = np.inf  # σ, from the end pose to the final goal (set by expand)
    snopt: bool | None = None  # None until verify(); then whether the planned move and the switch hold
    plan: Any = None  # the planner's PlanOutcome (viz.planning) after verify()
    end: HandState | None = None

    @property
    def end_pose(self) -> np.ndarray:
        return self.end.object_pose if self.end is not None else self.reach.object_pose


@dataclass
class Expansion:
    source: Any
    edges: list[Edge]  # every edge computed in this expansion, reachable or not
    reachable: list[Edge]  # ranked: goal edges first, then by distance to the goal, then ε after
    goal_nodes: np.ndarray  # library indices within kσ of the goal
    poses_tried: int
    poses_reached: int
    seconds: float
    rejected: Counter = field(default_factory=Counter)  # reason -> edges

    @property
    def goal_reached(self) -> bool:
        return any(e.goal_node for e in self.reachable)


def _finger_slice(f: int) -> slice:
    return slice(4 * f, 4 * f + 4)


def finger_ik(planner: Planner, q: np.ndarray, finger: int, target: np.ndarray, start: np.ndarray | None = None
              ) -> tuple[np.ndarray, float]:
    """``q`` with ``finger``'s 4 joints re-solved to put its fingertip centre at ``target`` (palm_link), starting
    from ``start``'s joints for that finger (default ``q``'s). Returns the joints and the fingertip error (m)."""
    q = np.array(q, dtype=float)
    s = _finger_slice(finger)
    lo, hi = planner.lower_limits[s], planner.upper_limits[s]
    x0 = np.clip((q if start is None else np.asarray(start, dtype=float))[s], lo, hi)
    target = np.asarray(target, dtype=float)

    def residual(x):
        qq = q.copy()
        qq[s] = x
        return planner.fingertip_pose(qq, finger)[:3, 3] - target

    sol = least_squares(residual, x0, bounds=(lo, hi), xtol=1e-8, ftol=1e-10, max_nfev=80)
    q[s] = sol.x
    return q, float(np.linalg.norm(sol.fun))


def joint_segment(q0: np.ndarray, q1: np.ndarray, steps: int) -> np.ndarray:
    """(steps, 16) joints from just after ``q0`` to ``q1``, linear."""
    s = (np.arange(1, steps + 1) / steps)[:, None]
    return np.asarray(q0)[None] + s * (np.asarray(q1) - np.asarray(q0))[None]


class FingerGeometry:
    """Points sampled on each finger's collision meshes, for clearance checks against a signed-distance grid."""

    def __init__(self, hand: HandModel, points_per_link: int = 120, seed: int = 0):
        import yourdfpy  # noqa: F401  (HandModel's URDF type)

        self.hand = hand
        self._lock = threading.Lock()
        urdf_dir = hand.spec.urdf.parent
        rng = np.random.default_rng(seed)
        self.links: dict[int, list[tuple[str, np.ndarray, bool]]] = {}  # finger -> (link, points (n, 3), is tip)
        for f in range(4):
            names = [f"link_{4 * f + j}_0" for j in range(4)] + [hand.spec.tip_links[f]]
            out = []
            for name in names:
                link = hand.urdf.link_map.get(name)
                if link is None:
                    continue
                pts = []
                for c in link.collisions:
                    mesh_geom = c.geometry.mesh
                    if mesh_geom is None:
                        continue
                    m = trimesh.load(urdf_dir / mesh_geom.filename, force="mesh")
                    if mesh_geom.scale is not None:
                        m.apply_scale(mesh_geom.scale)
                    if c.origin is not None:
                        m.apply_transform(c.origin)
                    p, _ = trimesh.sample.sample_surface(m, points_per_link, seed=int(rng.integers(1 << 31)))
                    pts.append(np.asarray(p))
                if pts:
                    out.append((name, np.concatenate(pts), name == hand.spec.tip_links[f]))
            self.links[f] = out

    def clearance(self, q_path: np.ndarray, finger: int, sdf: SignedDistanceGrid, object_pose: np.ndarray,
                  include_tip: bool = True, distal: bool = True) -> float:
        """The smallest signed distance (m) from ``finger``'s links to the object along ``q_path`` (n, 16).
        ``include_tip`` False leaves out the fingertip link; ``distal`` False also the link carrying it."""
        T_inv = np.linalg.inv(np.asarray(object_pose, dtype=float))
        last_link = f"link_{4 * finger + 3}_0"
        worst = np.inf
        with self._lock:
            for q in np.atleast_2d(q_path):
                self.hand.urdf.update_cfg(self.hand.urdf_cfg(q))
                for name, pts, is_tip in self.links[finger]:
                    if (is_tip and not include_tip) or (name == last_link and not distal):
                        continue
                    L = T_inv @ np.asarray(self.hand.urdf.get_transform(name, self.hand.spec.palm_frame))
                    worst = min(worst, float(sdf(pts @ L[:3, :3].T + L[:3, 3]).min()))
        return worst


class GaitGraph:
    """The lazily built graph over ``lib`` (one object's grasp library). Thread-safe for one caller at a time."""

    def __init__(self, lib: GraspLibrary, mesh_path, planner: Planner | None = None,
                 settings: PlannerSettings | None = None, params: GaitParams | None = None,
                 hand: HandSpec = ALLEGRO_V5, sdf: SignedDistanceGrid | None = None):
        self.lib = lib
        self.settings = settings if settings is not None else PlannerSettings.load()
        self.planner = planner if planner is not None else Planner(variant=self.settings.variant, hand=hand)
        self.params = params if params is not None else GaitParams()
        self.hand = hand
        self.sdf = sdf if sdf is not None else SignedDistanceGrid.cached(mesh_path)
        mesh = trimesh.load(mesh_path, force="mesh")
        self.r_char = float(np.linalg.norm(mesh.vertices - lib.com_local, axis=1).max())
        self.geometry = FingerGeometry(HandModel(hand))
        weights = self.settings.weights_list()
        self.roll_max = roll_limit(weights[0]) if self.settings.variant in DRIFT_LIMITED_VARIANTS else None
        self.states: dict[Any, HandState] = {}
        self.edges: dict[tuple[Any, int], Edge] = {}
        self._reach: dict[tuple[Any, int], Reach] = {}
        self._group_rep = {}  # pose group -> a library index at that pose
        self.fingers = (np.concatenate([gs.fingers for gs in lib.sets.values()]).astype(bool) if len(lib)
                        else np.zeros((0, 4), dtype=bool))  # (N, 4) fingertips in contact, per library grasp
        for i, g in enumerate(lib.pose_group):
            self._group_rep.setdefault(int(g), i)

    # ---------------- states ----------------
    def node_state(self, i: int) -> HandState:
        """Library grasp ``i`` as a state (key ``i``)."""
        gs, j = self.lib.locate(i)
        state = HandState(gs.q[j].copy(), gs.object_pose[j].copy(), tuple(int(f) for f in np.flatnonzero(gs.fingers[j])), i)
        self.states.setdefault(i, state)
        return self.states[i]

    def add_state(self, state: HandState) -> Any:
        """Register a state (an edge's end); returns its key."""
        key = ("state", len(self.states))
        self.states[key] = state
        return key

    # ---------------- edges ----------------
    def reach(self, source: Any, group: int) -> Reach:
        """Relaxed-rigidity reachability of library pose ``group`` from state ``source`` (cached)."""
        key = (source, int(group))
        if key not in self._reach:
            st = self.states[source]
            target = self.lib.object_pose[self._group_rep[int(group)]]
            t0 = time.perf_counter()
            r = closest_rigid(self.planner, st.q, st.object_pose, target, st.fingers, self.roll_max)
            dpos, drot = pose_errors(r.object_pose[None], self.lib.com_local, target)
            mpos, mrot = pose_errors(r.object_pose[None], self.lib.com_local, st.object_pose)
            d = float(self.params.distance(dpos[0], drot[0]))
            self._reach[key] = Reach(bool(r.holds_contacts and d <= self.params.k_sigma), r.q, r.object_pose,
                                     float(dpos[0]), float(drot[0]), d, r.finger_residual,
                                     time.perf_counter() - t0, float(mpos[0]), float(mrot[0]))
        return self._reach[key]

    def edge(self, source: Any, target: int, goal_node: bool = False) -> Edge:
        """The edge from state ``source`` to library grasp ``target`` (cached)."""
        key = (source, int(target))
        if key in self.edges:
            e = self.edges[key]
            e.goal_node = e.goal_node or goal_node
            return e
        st = self.states[source]
        r = self.reach(source, int(self.lib.pose_group[target]))
        if not r.reachable:
            e = Edge(source, int(target), False, NOT_REACHED, r, None, goal_node)
        else:
            sw = self.plan_switch(r.q, r.object_pose, st.fingers, int(target))
            e = Edge(source, int(target), sw.ok, sw.reason, r, sw, goal_node)
            if sw.ok:
                q_end = sw.path[-1] if len(sw.path) else r.q
                e.end = HandState(q_end, r.object_pose, sw.end_fingers, int(target))
        self.edges[key] = e
        return e

    # ---------------- contact switch ----------------
    def contacts_eps(self, q: np.ndarray, object_pose: np.ndarray, fingers) -> tuple[float, np.ndarray]:
        """Ferrari–Canny ε of fingertips ``fingers`` at ``q`` on the object at ``object_pose``, and their gaps (m)."""
        fingers = list(fingers)
        if not fingers:
            return 0.0, np.zeros(0)
        tips = np.array([self.planner.fingertip_pose(q, f)[:3, 3] for f in fingers])
        pts, nrm, gaps = fingertip_contacts(self.sdf, object_pose, tips, self.hand.tip_radius)
        com = object_pose[:3, :3] @ self.lib.com_local + object_pose[:3, 3]
        return ferrari_canny(pts, nrm, com, self.r_char, self.params.mu), gaps

    def plan_switch(self, q_r: np.ndarray, T_r: np.ndarray, fingers, target: int) -> Switch:
        """From joints ``q_r`` holding the object at ``T_r`` with ``fingers``: put library grasp ``target``'s new
        fingers on its contact places (mapped onto the object at T_r), then lift the fingers it doesn't use to its
        free-finger joints."""
        p, planner = self.params, self.planner
        gs, j = self.lib.locate(target)
        F0 = set(int(f) for f in fingers)
        F1 = set(int(f) for f in np.flatnonzero(gs.fingers[j]))
        new, dropped, staying = tuple(sorted(F1 - F0)), tuple(sorted(F0 - F1)), tuple(sorted(F0 & F1))
        eps_before, _ = self.contacts_eps(q_r, T_r, sorted(F0))
        q = np.array(q_r, dtype=float)
        path, phases = [], []
        min_clear, ik_err = np.inf, 0.0

        def fail(reason):
            return Switch(False, reason, new, dropped, staying, np.array(path).reshape(-1, 16), phases, eps_before,
                          np.nan, np.nan, min_clear, ik_err, tuple(sorted(F1)))

        T_lib_inv = np.linalg.inv(gs.object_pose[j])
        for n in new:
            k = int(np.flatnonzero(gs.contact_finger[j] == n)[0])
            c = T_r[:3, :3] @ (T_lib_inv[:3, :3] @ gs.contact_pos[j, k] + T_lib_inv[:3, 3]) + T_r[:3, 3]
            n_in = T_r[:3, :3] @ (T_lib_inv[:3, :3] @ gs.contact_normal[j, k])
            centre = c - n_in * self.hand.tip_radius
            # the contact first; then the pre-contact point, shortened when the full approach is out of reach
            q_con, e2 = finger_ik(planner, q, n, centre, start=gs.q[j])
            if e2 > p.ik_tolerance:
                ik_err = max(ik_err, e2)
                return fail(f"{IK_FAILED} ({FINGERS[n]}: {e2 * 1e3:.1f} mm off)")
            for approach in (p.approach, p.approach / 2, p.approach / 4):
                q_pre, e1 = finger_ik(planner, q_con, n, centre - n_in * approach)
                if e1 <= p.ik_tolerance:
                    break
            ik_err = max(ik_err, e1, e2)
            if e1 > p.ik_tolerance:
                return fail(f"{IK_FAILED} ({FINGERS[n]}: no approach, {e1 * 1e3:.1f} mm off)")
            seg1 = joint_segment(q, q_pre, p.path_steps)
            seg2 = joint_segment(q_pre, q_con, p.path_steps)
            c1 = self.geometry.clearance(seg1, n, self.sdf, T_r)
            c2 = self.geometry.clearance(seg2, n, self.sdf, T_r, include_tip=False, distal=False)
            min_clear = min(min_clear, c1)
            if c1 < p.clearance or c2 < -p.touch_tolerance:
                return fail(f"{COLLIDES} ({FINGERS[n]} approaching, {min(c1, c2) * 1e3:.1f} mm)")
            start = len(path)
            path += [*seg1, *seg2]
            phases.append((f"place the {FINGERS[n]} finger", start, len(path) - 1))
            q = q_con

        eps_during, _ = self.contacts_eps(q, T_r, sorted(F0 | set(new)))
        if dropped and eps_during <= 0:
            return fail(NO_CLOSURE_DURING)
        for d in dropped:
            tip = planner.fingertip_pose(q, d)[:3, 3]
            _, n_in, _ = fingertip_contacts(self.sdf, T_r, tip[None], self.hand.tip_radius)
            q_lift, _ = finger_ik(planner, q, d, tip - n_in[0] * p.approach)
            q_free = q_lift.copy()
            q_free[_finger_slice(d)] = gs.q[j][_finger_slice(d)]  # Lightning Grasp's collision-free free finger
            seg1 = joint_segment(q, q_lift, p.path_steps)
            seg2 = joint_segment(q_lift, q_free, p.path_steps)
            c1 = self.geometry.clearance(seg1, d, self.sdf, T_r, include_tip=False, distal=False)
            c2 = self.geometry.clearance(seg2, d, self.sdf, T_r)
            min_clear = min(min_clear, c2)
            if c1 < -p.touch_tolerance or c2 < p.clearance:
                return fail(f"{COLLIDES} ({FINGERS[d]} lifting off, {min(c1, c2) * 1e3:.1f} mm)")
            start = len(path)
            path += [*seg1, *seg2]
            phases.append((f"lift the {FINGERS[d]} finger", start, len(path) - 1))
            q = q_free

        end_fingers = tuple(sorted((F0 - set(dropped)) | set(new)))
        eps_after, _ = self.contacts_eps(q, T_r, end_fingers)
        if eps_after <= 0:
            return Switch(False, NO_CLOSURE, new, dropped, staying, np.array(path).reshape(-1, 16), phases,
                          eps_before, eps_during, eps_after, min_clear, ik_err, end_fingers)
        return Switch(True, None, new, dropped, staying, np.array(path).reshape(-1, 16), phases, eps_before,
                      eps_during, eps_after, min_clear, ik_err, end_fingers)

    # ---------------- expansion (step 1) ----------------
    def expand(self, source: Any, goal: np.ndarray, progress: Callable[[str], None] | None = None,
               stop: threading.Event | None = None) -> Expansion:
        """Edges from state ``source``: to the grasps within kσ of ``goal`` first, then to nearby grasps with a
        different set of fingertips (nearest poses first, up to the pose budget). Reachable edges are ranked by distance to
        the goal."""
        p, lib = self.params, self.lib
        t0 = time.perf_counter()
        st = self.states[source]
        F0 = set(st.fingers)
        allowed = np.isin(lib.category, list(p.types))
        goal_res = lib.search(goal, p.sigma_pos, p.sigma_rot, p.k_sigma, categories=set(p.types))
        goal_nodes = goal_res.candidates
        in_F0 = np.isin(np.arange(4), list(F0))[None]
        same_fingers = (self.fingers == in_F0).all(axis=1)
        different = ~same_fingers  # a new finger comes in, or (from 4 fingertips) one lifts off

        # target poses: goal poses first, then intermediate poses (a grasp there brings in a new finger), nearest first
        dpos, drot = pose_errors(lib.object_pose, lib.com_local, st.object_pose)
        near = (dpos <= p.max_dpos) & (drot <= p.max_drot)
        d_here = p.distance(dpos, drot)
        goal_groups = list(dict.fromkeys(int(lib.pose_group[i]) for i in goal_nodes))
        inter = np.flatnonzero(allowed & different & near)
        inter_groups = [int(g) for g in dict.fromkeys(lib.pose_group[inter[np.argsort(d_here[inter], kind="stable")]])
                        if int(g) not in goal_groups]
        groups = [g for g in goal_groups if near[self._group_rep[g]]] + inter_groups[:p.pose_budget]
        goal_set = set(int(i) for i in goal_nodes)

        edges, reached = [], 0
        for n_done, g in enumerate(groups):
            if stop is not None and stop.is_set():
                break
            if progress is not None:
                progress(f"Pose {n_done + 1} of {len(groups)}: {reached} reached so far")
            r = self.reach(source, g)
            members = np.flatnonzero((lib.pose_group == g) & allowed)
            if not len(members):
                continue
            if not r.reachable:
                edges += [self.edge(source, int(members[0]), int(members[0]) in goal_set)]
                continue
            reached += 1
            # at a goal pose, the same contacts need no switch; otherwise the contacts must change
            ok = different[members] | (np.isin(members, list(goal_set)) & same_fingers[members])
            members = members[ok]
            members = members[np.argsort(-lib.epsilon[members], kind="stable")][:p.per_pose]
            edges += [self.edge(source, int(i), int(i) in goal_set) for i in members]

        for e in edges:
            pd, pr = pose_errors(e.end_pose[None], lib.com_local, goal)
            e.d_goal = float(p.distance(pd[0], pr[0]))
        good = [e for e in edges if e.reachable]
        good.sort(key=lambda e: (not e.goal_node, e.d_goal, -(e.switch.eps_after if e.switch else 0.0)))
        rejected = Counter(e.reason.split(" (")[0] for e in edges if not e.reachable)
        return Expansion(source, edges, good, goal_nodes, len(groups), reached, time.perf_counter() - t0, rejected)

    # ---------------- Bala's planner ----------------
    def verify(self, edge: Edge) -> Edge:
        """Plan ``edge``'s move with Bala's planner (planner.yaml's settings; seeded with the contact-holding path to
        the reached joints), then redo the switch from where the plan ends. Sets ``edge.snopt``, ``edge.plan`` and,
        when it holds, the end state to the planned one."""
        from .viz.planning import PlanJob, solve

        st = self.states[edge.source]
        s = self.settings
        target = self.lib.object_pose[edge.target]
        req = Request(init_joints=st.q, object_pose=st.object_pose, desired_object_pose=target,
                      fingers=list(st.fingers), **s.request_kwargs())
        seed = rigid_path(self.planner, st.q, edge.reach.q, st.fingers, req.T) if s.seed == "rigid_ik" else None
        job = PlanJob(edge, req, s.solver_options(self.planner.has_snopt), s.variant, False, True, rigid_seed=seed)
        out = solve(self.planner, job, None)
        edge.plan = out
        res = out.result
        T_end, q_end = res.final_object_pose, res.joint_traj[-1]
        limit = s.effective_drift_limit_mm()
        held = limit is None or max(out.drift.values(), default=0.0) * 1e3 <= limit + 0.1
        dpos, drot = pose_errors(T_end[None], self.lib.com_local, target)
        near = float(self.params.distance(dpos[0], drot[0])) <= self.params.k_sigma
        if not (res.feasible and held and near):
            edge.snopt = False
            edge.reason = PLAN_FAILED
            return edge
        sw = self.plan_switch(q_end, T_end, st.fingers, edge.target)
        edge.switch = sw
        edge.snopt = sw.ok
        edge.reachable = sw.ok
        edge.reason = sw.reason
        if sw.ok:
            edge.end = HandState(sw.path[-1] if len(sw.path) else q_end, T_end, sw.end_fingers, edge.target)
        return edge

    def move_frames(self, edge: Edge, substeps: int = 4) -> tuple[np.ndarray, np.ndarray]:
        """Joints and object poses of the move: the planned frames after verify(), otherwise the contact-holding
        path to the reached joints (a kinematic preview)."""
        if edge.plan is not None:
            return edge.plan.q, edge.plan.T_obj
        from .viz.planning import densify, frames

        st = self.states[edge.source]
        q = densify(rigid_path(self.planner, st.q, edge.reach.q, st.fingers, self.settings.T), substeps)
        T_obj, _ = frames(self.planner, q, st.object_pose)
        return q, T_obj


def describe(edge: Edge) -> str:
    """'+ring −index' style summary of an edge's contact change."""
    if edge.switch is None:
        return ""
    parts = [f"+{FINGERS[f]}" for f in edge.switch.new] + [f"−{FINGERS[f]}" for f in edge.switch.dropped]
    return " ".join(parts) or "same contacts"


__all__ = [
    "GaitGraph", "GaitParams", "HandState", "Reach", "Switch", "Edge", "Expansion", "finger_ik", "joint_segment",
    "FingerGeometry", "describe",
]

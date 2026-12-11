"""The finger-gaiting graph (in_grasp.gait_graph) and grasp quality (in_grasp.grasp_quality): force closure, fingertip
contacts, finger IK and clearance, pose reachability and its caching, and step 1 on the apple's cached library."""

from __future__ import annotations

import numpy as np
import pytest
import trimesh

from conftest import write_synthetic_grasps
from in_grasp.grasp_library import GraspLibrary, load_library
from in_grasp.grasp_quality import ferrari_canny, fingertip_contacts
from in_grasp.grasps import GraspSet
from in_grasp.sdf import SignedDistanceGrid

pytest.importorskip("in_grasp._rr_const", reason="extension modules not built: uv sync")

R_BALL = 0.03


@pytest.fixture(scope="module")
def ball_sdf():
    return SignedDistanceGrid.from_mesh(trimesh.creation.icosphere(radius=R_BALL, subdivisions=3), samples=60_000)


@pytest.fixture(scope="module")
def planner():
    from in_grasp.hand import ALLEGRO_V5
    from in_grasp.planner import Planner

    return Planner(variant="rr_const", hand=ALLEGRO_V5)


def test_force_closure_needs_contacts_around_the_object():
    tetra = np.array([[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]], dtype=float) / np.sqrt(3) * R_BALL
    eps = ferrari_canny(tetra, -tetra / R_BALL, np.zeros(3), R_BALL, mu=0.5)
    assert eps > 0.05
    pair = np.array([[R_BALL, 0, 0], [-R_BALL, 0, 0]])
    assert ferrari_canny(pair, -pair / R_BALL, np.zeros(3), R_BALL, mu=0.5) == 0.0  # can't resist a spin about x
    one_side = tetra[:2] * [1, 1, 0] + [0, 0, R_BALL]
    assert ferrari_canny(one_side, np.tile([0, 0, -1.0], (2, 1)), np.zeros(3), R_BALL, mu=0.5) == 0.0


def test_fingertip_contacts_on_a_sphere(ball_sdf):
    T = np.eye(4)
    T[:3, 3] = (0.1, 0.02, -0.01)
    radius, gap = 0.014, 0.002
    direction = np.array([0.0, 0.6, 0.8])
    centre = T[:3, 3] + direction * (R_BALL + radius + gap)
    pts, nrm, gaps = fingertip_contacts(ball_sdf, T, centre[None], radius)
    np.testing.assert_allclose(pts[0], T[:3, 3] + direction * R_BALL, atol=1.5e-3)
    np.testing.assert_allclose(nrm[0], -direction, atol=0.05)
    assert gaps[0] == pytest.approx(gap, abs=1.5e-3)


def test_finger_ik_reaches_a_reachable_point(planner, tmp_path, sphere_mesh):
    from in_grasp.gait_graph import finger_ik, joint_segment

    gs = GraspSet.load(write_synthetic_grasps(tmp_path / "g.npz", sphere_mesh, n=2))
    q0, q1 = gs.q[0], gs.q[1]
    target = planner.fingertip_pose(q1, 0)[:3, 3]
    q, err = finger_ik(planner, q0, 0, target, start=q0)
    assert err < 1e-4
    np.testing.assert_array_equal(q[4:], q0[4:])  # only the index finger's joints move
    seg = joint_segment(q0, q1, 5)
    assert seg.shape == (5, 16)
    np.testing.assert_allclose(seg[-1], q1)


def test_clearance_sees_a_finger_inside_the_object(planner, ball_sdf, tmp_path, sphere_mesh):
    from in_grasp.gait_graph import FingerGeometry
    from in_grasp.hand import ALLEGRO_V5
    from in_grasp.kinematics import HandModel

    geom = FingerGeometry(HandModel(ALLEGRO_V5), points_per_link=60)
    q = GraspSet.load(write_synthetic_grasps(tmp_path / "g.npz", sphere_mesh, n=1)).q[0]
    tip = planner.fingertip_pose(q, 0)[:3, 3]
    on_tip, far = np.eye(4), np.eye(4)
    on_tip[:3, 3] = tip
    far[:3, 3] = tip + (0.0, 0.0, 0.5)
    assert geom.clearance(q[None], 0, ball_sdf, on_tip) < -0.01
    assert geom.clearance(q[None], 0, ball_sdf, on_tip, include_tip=False, distal=False) > \
        geom.clearance(q[None], 0, ball_sdf, on_tip)
    assert geom.clearance(q[None], 0, ball_sdf, far) > 0.3


def test_pose_reachability_is_cached_and_shared(tmp_path, sphere_mesh, planner):
    from in_grasp.gait_graph import NOT_REACHED, GaitGraph

    a = GraspSet.load(write_synthetic_grasps(tmp_path / "a.npz", sphere_mesh, n=3))
    b = GraspSet.load(write_synthetic_grasps(tmp_path / "b.npz", sphere_mesh, n=3))
    b.object_pose[:, :3, 3] += (0.1, 0.0, 0.0)  # far out of reach
    lib = GraspLibrary({"a": a, "b": b}, np.zeros(3))
    graph = GaitGraph(lib, sphere_mesh, planner=planner)
    graph.node_state(0)

    own = graph.reach(0, int(lib.pose_group[0]))
    assert own.reachable and own.d < 0.05 and own.moved_pos < 1e-4
    assert graph.reach(0, int(lib.pose_group[0])) is own  # cached

    far = graph.edge(0, 3)
    assert not far.reachable and far.reason == NOT_REACHED and far.reach.d > 2.0
    assert graph.edge(0, 3) is far
    assert graph.edges[(0, 3)] is far


@pytest.fixture(scope="module")
def apple_library():
    from in_grasp.grasps import LightningGrasp
    from in_grasp.objects import catalog

    apple = next((e for e in catalog() if e.name == "Apple"), None)
    if apple is None:
        pytest.skip("no YCB meshes")

    class CacheOnly(LightningGrasp):
        def unavailable_reason(self):
            return "cache only in the tests"

    lib, errors = load_library(CacheOnly(), apple.grasp_mesh)
    if errors:
        pytest.skip("the apple's grasp library isn't cached (uv run in-grasp-demo --goal-search --object Apple)")
    return lib, apple


def test_step_one_on_the_apple(apple_library):
    from in_grasp.gait_graph import GaitGraph

    lib, apple = apple_library
    graph = GaitGraph(lib, apple.grasp_mesh)
    tips = np.flatnonzero(np.isin(lib.category, ["3f", "4f"]))
    found = None
    for s in tips[np.argsort(-lib.epsilon[tips])][:40]:
        graph.node_state(int(s))
        ex = graph.expand(int(s), lib.object_pose[int(s)])
        assert ex.edges and all(e.source == s for e in ex.edges)
        if ex.reachable:
            found = ex
            break
    assert found is not None, "no start among the 40 best has a reachable edge"
    keys = [(not e.goal_node, e.d_goal) for e in found.reachable]
    assert keys == sorted(keys, key=lambda k: (k[0], k[1]))
    for e in found.reachable:
        st = graph.states[e.source]
        assert set(e.switch.end_fingers) != set(st.fingers) or e.goal_node
        assert e.switch.eps_after > 0 and e.switch.min_clearance >= graph.params.clearance
    e = graph.verify(found.reachable[0])
    assert e.snopt is True and e.plan.result.feasible
    assert e.end is not None and e.end.node == e.target
    key = graph.add_state(e.end)
    assert graph.states[key].fingers == e.switch.end_fingers

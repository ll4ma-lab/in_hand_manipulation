"""Bala's final committed 2017 C++ gait servers (MIGRATION.md M9 P2), against his recorded runs."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from in_grasp import gait2017
from in_grasp.bala import ros
from in_grasp.gait_data import available_gait_runs, load_gait_run

pytest.importorskip("PyKDL", reason="PyKDL (python-orocos-kdl) not installed")
pytest.importorskip("urdf_parser_py", reason="urdf_parser_py not installed")
pytestmark = [
    pytest.mark.skipif(not gait2017.available(), reason="his C++ gait servers not built, or no SNOPT"),
    pytest.mark.skipif(not available_gait_runs(), reason="YCB meshes for the gait objects not available"),
]
TIPS = ("index_tip", "middle_tip", "ring_tip", "thumb_tip")


@pytest.fixture(scope="module")
def relocation():
    return gait2017.RelocationService("banana")


@pytest.fixture(autouse=True)
def fresh_ros():
    ros.reset()
    yield
    ros.reset()


def _request(relocation, state, finger):
    req = relocation._m.RelocationRequest()
    T = state.object_pose
    req.obj_pose = list(T[:3, 3]) + list(Rotation.from_matrix(T[:3, :3]).as_quat())
    req.contact_pts = [list(map(float, c)) for c in state.contacts]
    req.f_idx = finger
    req.des_contact_pt = [float(v) for v in state.targets[finger]]
    req.js = [float(v) for v in state.joints]
    return req


def test_relocation_cost_uses_his_fingertip_kinematics(relocation):
    """His cost is |target - FK(q)| (plus a displacement term, zero when q = js): zero at a target
    placed on the fingertip by an independent FK of the same URDF."""
    from urdf_parser_py.urdf import URDF

    from in_grasp.bala.pykdl_utils.kdl_kinematics import KDLKinematics

    robot = URDF.from_xml_string(gait2017.URDF.read_text())
    start = load_gait_run("banana", 0).start
    for finger, tip in enumerate(TIPS):
        x = start.joints[4 * finger:4 * finger + 4]
        req = _request(relocation, start, finger)
        req.des_contact_pt = list(np.asarray(KDLKinematics(robot, "palm_link", tip).forward(list(x)))[:3, 3])
        assert relocation.server.evaluate(req, list(x))[0] == pytest.approx(0.0, abs=1e-9), tip


def test_relocation_reaches_the_cost_of_his_recorded_steps(relocation):
    """Each relocation's optimum is a curve (4 joints, a 3-D target) and his server started from a
    random point, so his joints can't be reproduced; the cost he reached can. Over banana_0's
    relocations, his recorded joints score what most of our random starts reach."""
    run = load_gait_run("banana", 0)
    prev, matched, steps = run.start, 0, 0
    for step in run.steps:
        if step.kind == "finger":
            f = step.finger
            req = _request(relocation, prev, f)
            rec = relocation.server.evaluate(req, list(step.state.joints[4 * f:4 * f + 4]))[0]
            costs = [relocation.server.plan(req, seed).champion_f[0] for seed in range(8)]
            assert rec >= min(costs) - 1e-6  # his solution is no better than our best
            matched += abs(rec - np.median(costs)) < 1e-4
            steps += 1
        prev = step.state
    assert steps == 28 and matched >= 0.85 * steps


def test_relocation_is_reproducible_with_a_seed(relocation):
    req = _request(relocation, load_gait_run("banana", 0).start, 1)
    a, b = relocation.server.plan(req, 7), relocation.server.plan(req, 7)
    assert a.n_js == b.n_js
    js0 = np.array(req.js)
    moved = np.flatnonzero(np.array(a.n_js) != js0)
    assert set(moved) <= {4, 5, 6, 7}  # only the relocated finger


def test_his_loop_runs_his_cpp_relocations(tmp_path):
    """With his C++ relocation server, his loop gets through the first round of relocations and
    stops in his Python in-grasp server (T = 10), where his code fails."""
    from in_grasp.bala_gait import run_his_loop

    with pytest.raises(AttributeError, match="linear_finger_poses"):
        run_his_loop("banana", 0, tmp_path, relocation="cpp", in_grasp="python",
                     shell_fixes={"f_index_as_int64": True})  # fmt: skip
    service = ros._SERVICES["/regrasp_planner/relocate_finger"][1]
    assert len(service.results) == 4 and all(len(r.n_js) == 16 for r in service.results)


# ---------------- in-grasp servers ----------------
def test_reconstructed_hulls_rest_on_his_surviving_hulls():
    """His cvx_index.ply is the convex hull of poisson_index.ply, and his cvx_thumb.ply that of
    voxel_thumb.ply scaled by 0.9: the two recipes behind the reconstructions."""
    from scipy.spatial import cKDTree

    for recipe, finger, his in [("poisson", 0, "cvx_index.ply"), ("voxel_0.9", 3, "cvx_thumb.ply")]:
        ours = np.loadtxt(gait2017.reachable_hulls(recipe)[finger], skiprows=7)
        theirs = gait2017._workspace_points(his)
        # the same points both ways (his files are ASCII with 6 significant digits)
        assert cKDTree(theirs).query(ours)[0].max() < 1e-5 and cKDTree(ours).query(theirs)[0].max() < 1e-5


def _in_grasp_request(m):
    """banana_0's first in-grasp call, as his loop made it."""
    from in_grasp.bala_gait import start_contact_server
    from in_grasp.gait_data import gait_run_path

    start_contact_server("banana")
    from in_grasp.bala.grasp_gaits import automated_gait_planner as agp

    raw = ros.load_py2_pickle(open(gait_run_path("banana", 0), "rb"))
    st, d_pts = raw[4], []
    for p in load_gait_run("banana", 0).steps[3].state.targets:
        d = ros.PointStamped()
        d.point.x, d.point.y, d.point.z = map(float, p)
        d_pts.append(d)
    d_obj_pose = agp.rigid_transform(raw[5][3], d_pts, st[0])
    return ros.InGraspManipulationSdRequest(st[1], st[0], d_pts, [0, 1, 2, 3], 10, [10.0, 1.0, 0.0], d_obj_pose)


@pytest.mark.parametrize("server", ["sd", "dpt"])
def test_sd_and_dpt_servers_fail_as_committed(server):
    """Their c_tol vectors have the wrong size (sd 0, dpt 2; the problem has 1 constraint), which
    pagmo rejects before solving."""
    service = gait2017.InGraspService(server, "banana")
    with pytest.raises(ValueError, match="set_c_tol"):
        service(_in_grasp_request(service._m))


def test_sd_server_with_shell_fixes_starts_from_the_current_joints():
    service = gait2017.InGraspService("sd", "banana", fixes={"c_tol_size": True, "f_dof": True})
    req = _in_grasp_request(service._m)
    a, b = service(req), service(req)  # seeded with the current joints: deterministic
    assert a.n_js.position == b.n_js.position and len(a.joint_traj.points) == 1


def test_gait_traj_server_plans_his_loops_trajectory():
    service = gait2017.InGraspService("gait_traj", "banana", seed=3)
    req = _in_grasp_request(service._m)
    res = service(req)
    r = service.results[-1]
    assert len(r.joint_traj) == 10 and list(res.n_js.position) == r.joint_traj[-1]
    q = np.array(r.n_obj_pose[3:])
    assert np.linalg.norm(q) == pytest.approx(1.0)
    assert np.allclose(gait2017.InGraspService("gait_traj", "banana", seed=3).server.plan(
        service.request(req), next(gait2017._seeds(3))).n_js, r.n_js)  # fmt: skip


def test_his_loop_converges_with_his_cpp_servers(tmp_path):
    """His loop with his C++ relocation and gait_traj servers on banana_0 (seeded): it converges, as
    his recorded run did (6 iterations, final errors under his 1 cm threshold)."""
    from in_grasp.bala_gait import load_record, run_his_loop

    path = run_his_loop("banana", 0, tmp_path, relocation="cpp", in_grasp="cpp_gait_traj",
                        relocation_options={"seed": 0}, in_grasp_options={"seed": 0})  # fmt: skip
    run = load_record(path, "banana", 0)
    assert run.converged and run.iterations < 10 and (run.final_errors < 1e-2).all()

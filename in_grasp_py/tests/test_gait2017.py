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

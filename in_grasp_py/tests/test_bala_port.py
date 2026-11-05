"""Bala's Python 2 gait code on Python 3 (MIGRATION.md M9 P1): provenance of the copies, the ROS
stand-in's contract, and his servers reproducing his recorded reads / failing where his code fails."""

import os
import pickle
import re
from pathlib import Path

import numpy as np
import pytest

from in_grasp.bala import ros
from in_grasp.bala.vendor import HERE, MANIFEST, check, copy_path
from in_grasp.gait_data import available_gait_runs, gait_input_path, gait_run_path, load_gait_run

pytest.importorskip("PyKDL", reason="PyKDL (python-orocos-kdl) not installed")
pytest.importorskip("urdf_parser_py", reason="urdf_parser_py not installed")
RUNS = available_gait_runs()
HAS_PYOPT_SNOPT = False
try:
    import pyOpt

    HAS_PYOPT_SNOPT = hasattr(pyOpt, "SNOPT")
except ImportError:
    pass
needs_runs = pytest.mark.skipif(not RUNS, reason="YCB meshes for the gait objects not available")
needs_pyopt = pytest.mark.skipif(not HAS_PYOPT_SNOPT, reason="pyOpt with SNOPT not built (scripts/build_pyopt.sh)")


@pytest.fixture(autouse=True)
def fresh_ros(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)  # pyOpt/SNOPT write print files into the working directory
    ros.reset()
    saved = dict(ros.SHELL_FIXES)
    yield
    ros.SHELL_FIXES.update(saved)
    ros.reset()


# ---------------- provenance ----------------
def test_copies_are_his_files_plus_their_patches():
    assert check() == []


def test_no_real_ros_imports():
    pattern = re.compile(r"^\s*(import (rospy|rospkg|roslib|genpy)\b|from (rospy|rospkg|genpy)\b|from \w+_msgs\.msg import"
                         r"|from \w+\.srv import)", re.M)  # fmt: skip
    for _, _, _, dest in MANIFEST:
        if not dest.startswith("cpp:"):
            assert not pattern.search((HERE / dest).read_text()), dest


def test_no_ros_includes_in_his_vendored_cpp():
    include = re.compile(r"^\s*#\s*include\s*[<\"](ros/|tf/|pcl_ros/|eigen_conversions/|urdf/model|\w+_msgs/|pcl_mesh_tools/(collision_checker_msg|update_env)|point_cloud_segmentation/)", re.M)
    for entry in MANIFEST:
        if entry[3].startswith("cpp:"):
            assert not include.search(copy_path(entry).read_text()), entry[3]


# ---------------- the ROS stand-in ----------------
def test_messages_behave_like_genpy():
    r = ros.RelocateFingerKinRequest()
    assert r.T == 0 and r.js.position == [] and r.obj_pose.pose.orientation.w == 0.0
    with pytest.raises(TypeError, match="Invalid number of arguments"):
        ros.RelocateFingerKinResponse(ros.PointStamped(), ros.JointState(), 0.1)
    ros.SHELL_FIXES["fill_missing_response_fields"] = True
    assert ros.RelocateFingerKinResponse(ros.PointStamped(), ros.JointState(), 0.1).joint_traj.points == []


def test_service_calls_copy_like_serialization():
    seen = {}

    def handler(req):
        seen["req"] = req
        req.js.position = [9.0]  # his relocation server writes into the request
        return ros.PointStamped(), req.js, np.array([0.5]), ros.JointTrajectory()

    ros.rospy.Service("regrasp_planner/relocate_finger", ros.RelocateFingerKin, handler)
    js = ros.JointState(position=np.arange(16.0))
    res = ros.rospy.ServiceProxy("/regrasp_planner/relocate_finger", ros.RelocateFingerKin)(
        ros.PoseStamped(), [], 2, ros.PointStamped(), js, 10)
    assert isinstance(seen["req"].js.position, list) or seen["req"].js.position == [9.0]
    np.testing.assert_array_equal(js.position, np.arange(16.0))  # the caller's object is untouched
    assert res.n_js.position == (9.0,) and res.stability_score == 0.5  # arrays arrive as tuples
    with pytest.raises(ros.SerializationError):
        ros.rospy.ServiceProxy("regrasp_planner/relocate_finger", ros.RelocateFingerKin)(
            ros.PoseStamped(), [], "2", ros.PointStamped(), js, 10)


@needs_runs
def test_his_python2_pickles_load():
    raw = ros.load_py2_pickle(open(gait_input_path("banana", 0), "rb"))
    assert isinstance(raw[0][0], ros.PoseStamped) and len(raw[0][1].position) == 16
    assert isinstance(raw[0][2][0], ros.PointStamped)


# ---------------- his servers ----------------
def _start(obj):
    from in_grasp.bala_gait import start_contact_server

    start_contact_server(obj)
    from in_grasp.bala.grasp_gaits import automated_gait_planner as agp

    return agp


@needs_runs
@pytest.mark.parametrize("obj,index", [("banana", 0), ("sugar_box", 0)])
def test_contact_server_reproduces_every_read_of_his_loop(obj, index):
    """His loop read contacts before each in-grasp move; they're stored with the in-grasp state."""
    agp = _start(obj)
    client = agp.handContactClient()
    states = ros.load_py2_pickle(open(gait_run_path(obj, index), "rb"))[:-1]

    def pose(s):
        p, o = s[0].pose.position, s[0].pose.orientation
        return np.array([p.x, p.y, p.z, o.x, o.y, o.z, o.w])

    reads = [k for k in range(1, len(states)) if not np.allclose(pose(states[k]), pose(states[k - 1]))]
    assert len(reads) >= 3
    for k in reads:
        _, c = client.call(states[k - 1][0], states[k - 1][1], [0, 1, 2, 3], False, states[k - 1][0])
        got = np.array([[p.point.x, p.point.y, p.point.z] for p in c])
        want = np.array([[p.point.x, p.point.y, p.point.z] for p in states[k][3]])
        np.testing.assert_allclose(got, want, atol=1e-9)


def _relocation_call(agp, finger=0):
    from in_grasp.bala_gait import start_python_relocation_server

    start_python_relocation_server()
    raw = ros.load_py2_pickle(open(gait_run_path("banana", 0), "rb"))
    target = load_gait_run("banana", 0).start.targets[finger]
    des = ros.PointStamped()
    des.point.x, des.point.y, des.point.z = map(float, target)
    return agp.relocateClient().call(raw[0][0], raw[0][3], finger, des, raw[0][1])


@needs_runs
@needs_pyopt
def test_python_relocation_server_cannot_answer_his_client_as_committed():
    agp = _start("banana")
    with pytest.raises(TypeError, match="Invalid number of arguments"):
        _relocation_call(agp)
    ros.SHELL_FIXES["fill_missing_response_fields"] = True
    _, n_js, _, _ = _relocation_call(agp)
    assert len(n_js.position) == 16


@needs_runs
@needs_pyopt
def test_his_loop_with_python_servers_stops_where_his_code_does(tmp_path):
    from in_grasp.bala_gait import run_his_loop

    with pytest.raises(TypeError, match="Invalid number of arguments"):  # first relocation
        run_his_loop("banana", 0, tmp_path / "a")
    with pytest.raises(AttributeError, match="linear_finger_poses"):  # first in-grasp move, T = 10
        run_his_loop("banana", 0, tmp_path / "b",
                     shell_fixes={"fill_missing_response_fields": True, "f_index_as_int64": True})  # fmt: skip


@needs_runs
@needs_pyopt
def test_python_in_grasp_server_reads_f_index_data():
    from in_grasp.bala_gait import start_python_in_grasp_server

    agp = _start("banana")
    start_python_in_grasp_server()
    raw = ros.load_py2_pickle(open(gait_run_path("banana", 0), "rb"))
    st = raw[4]  # after the first round of relocations
    d_pts = []
    for p in load_gait_run("banana", 0).steps[3].state.targets:
        m = ros.PointStamped()
        m.point.x, m.point.y, m.point.z = map(float, p)
        d_pts.append(m)
    d_obj_pose = agp.rigid_transform(raw[5][3], d_pts, st[0])  # his SVD fit (its quaternion isn't unit-norm)
    assert isinstance(d_obj_pose, ros.PoseStamped)
    client = agp.inGraspSdClient()
    with pytest.raises(AttributeError, match="'int' object has no attribute 'data'"):
        client.call([0, 1, 2, 3], d_pts, st[0], d_obj_pose, st[1], T=10)
    ros.SHELL_FIXES["f_index_as_int64"] = True
    js, n_obj_pose, _ = client.call([0, 1, 2, 3], d_pts, st[0], d_obj_pose, st[1], T=1)
    assert len(js.position) == 16

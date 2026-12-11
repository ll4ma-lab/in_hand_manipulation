"""The grasp demo, headless, with a stub Lightning Grasp client (no GPU): object, grasp selection,
generation, planning from the grasp, and the fingertip readout."""

from __future__ import annotations

import time
import urllib.request

import numpy as np
import pytest

from in_grasp.grasps import GraspGenerationError, GraspSet
from in_grasp.kinematics import pose_error
from in_grasp.viz.common import GREEN, RED

pytest.importorskip("in_grasp._rr_const", reason="extension modules not built: uv sync")


class StubClient:
    """Serves the synthetic grasps: none cached at first, then whatever generate() made."""

    def __init__(self, tmp_path):
        self.tmp_path = tmp_path
        self.store: dict = {}
        self.calls: list = []
        self.fail = False

    def unavailable_reason(self):
        return None

    def cached(self, mesh, **params):
        return self.store.get((str(mesh), tuple(sorted(params.items()))))

    def generate(self, mesh, force=False, **params):
        from conftest import write_synthetic_grasps

        self.calls.append((str(mesh), force, params))
        if self.fail:
            raise GraspGenerationError("Lightning Grasp found no usable grasps")
        n = 4 if params.get("n_contact") == 4 else 3
        path = write_synthetic_grasps(self.tmp_path / f"g{len(self.calls)}.npz", mesh, n=n)
        gs = GraspSet.load(path)
        self.store[(str(mesh), tuple(sorted(params.items())))] = gs
        return gs

    def close(self):
        pass


def wait(app, timeout=30.0):
    t0 = time.time()
    time.sleep(0.05)
    while app.generation["busy"] and time.time() - t0 < timeout:
        time.sleep(0.05)
    assert app.worker.wait_idle(timeout)


@pytest.fixture(scope="module")
def app(tmp_path_factory):
    import trimesh

    from in_grasp.viz.grasp_demo import run_grasp_demo

    tmp = tmp_path_factory.mktemp("grasp_demo")
    mesh = tmp / "ball.stl"
    trimesh.creation.icosphere(radius=0.035, subdivisions=3).export(mesh)
    client = StubClient(tmp)
    app = run_grasp_demo(host="127.0.0.1", port=8767, object_name=str(mesh), client=client, block=False)
    wait(app)
    yield app
    app.player.stop()
    app.worker.close()
    app.server.stop()


def test_server_serves_the_client(app):
    with urllib.request.urlopen(f"http://127.0.0.1:{app.server.get_port()}/", timeout=10) as r:
        assert r.status == 200


def test_a_new_object_generates_grasps_and_selects_the_best(app):
    assert app.client.calls and app.client.calls[0][1] is False  # generated on demand, not forced
    assert app.gui.object.value == "file: ball"
    gs = app.state["grasps"]
    assert len(gs) == 3 and GREEN in app.gui.object_status.content
    sel = app.state["selection"]
    assert sel.index == 0 and "#0" in app.gui.grasp_info.content
    assert [cb.value for cb in app.gui.fingers] == [True, True, False]  # index+middle(+thumb)
    np.testing.assert_allclose(app.control.position, gs.object_pose[0][:3, 3], atol=1e-6)
    assert app.gui.generate.label == "Regenerate grasps"


def test_moving_the_goal_plans_from_the_grasp(app):
    sel = app.state["selection"]
    T0 = sel.grasps.object_pose[sel.index]
    app.control.position = T0[:3, 3] + np.array([0.0, 0.0, 0.004])
    app.request_plan(animate=False)
    wait(app)
    out = app.state["outcome"]
    assert out is not None and out.key is sel
    np.testing.assert_array_equal(out.request.init_joints, sel.grasps.q[sel.index])
    np.testing.assert_array_equal(out.request.object_pose, T0)
    assert out.result.feasible
    assert pose_error(out.result.final_object_pose, out.request.desired_object_pose)[0] < 0.004
    assert "Fingertip to surface" in app.gui.result.content and "thumb (rigid)" in app.gui.result.content


def test_a_random_reachable_goal_is_reached(app):
    T1 = app.reachable_goal()
    wait(app)
    out = app.state["outcome"]
    np.testing.assert_allclose(out.request.desired_object_pose, T1, atol=1e-6)
    dp, dr = pose_error(out.result.final_object_pose, T1)
    assert out.result.feasible and dp < 0.002 and dr < np.radians(2)


def test_choosing_another_grasp_resets_the_plan_and_goal(app):
    app.gui.rank.value = 2
    sel = app.state["selection"]
    assert sel.index == 2 and app.state["outcome"] is None and app.gui.result.content == ""
    assert [cb.value for cb in app.gui.fingers] == [True, True, True]
    np.testing.assert_allclose(app.control.position, sel.grasps.object_pose[2][:3, 3], atol=1e-6)
    app.gui.sort.value = "joint_margin"  # grasp 2 has the largest margin
    assert app.state["selection"].index == 2 and app.gui.rank.value == 0
    app.gui.sort.value = "epsilon"
    assert app.state["selection"].index == 0


def test_four_finger_grasps_are_generated_separately(app):
    n = len(app.client.calls)
    app.gui.n_contact.value = "4"
    wait(app)
    assert len(app.client.calls) == n + 1 and app.client.calls[-1][2]["n_contact"] == 4
    assert len(app.state["grasps"]) == 4
    app.gui.n_contact.value = "3"  # back to the cached 3-finger set: no new call
    wait(app)
    assert len(app.client.calls) == n + 1 and len(app.state["grasps"]) == 3


def test_regenerate_forces_a_new_set(app):
    n = len(app.client.calls)
    app.generate(force=True)
    wait(app)
    assert len(app.client.calls) == n + 1 and app.client.calls[-1][1] is True


def test_generation_errors_are_reported(app):
    app.client.fail = True
    try:
        app.generate(force=True)
        wait(app)
        assert RED in app.gui.object_status.content and "no usable grasps" in app.gui.object_status.content
        assert not app.gui.generate.disabled
    finally:
        app.client.fail = False


def test_bad_mesh_files_are_reported(app, tmp_path):
    assert not app.load_mesh_file(str(tmp_path / "missing.stl"))
    assert RED in app.gui.object_status.content

"""The grasp demo, headless, with a stub Lightning Grasp client (no GPU): object, grasp selection,
generation, planning from the grasp with the contacts held, the contact readout, and the settings
(started from a planner YAML file; Save settings)."""

from __future__ import annotations

import time
import urllib.request

import numpy as np
import pytest

from in_grasp.config import PlannerSettings
from in_grasp.grasps import GraspGenerationError, GraspSet
from in_grasp.kinematics import pose_error
from in_grasp.planner import PRESETS, wr_for_drift
from in_grasp.viz.common import GREEN, RED

DRIFT_MM = 3.0  # the test's planner file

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
    # A partial planner file, as a user would write one. The synthetic grasps' contacts aren't on the ball,
    # so the surface-gap check is turned off here (see test_contact_report_flags_lost_contacts).
    cfg = tmp / "planner.yaml"
    cfg.write_text(f"finger_drift_limit_mm: {DRIFT_MM}\ncontact_check:\n  surface_gap_mm: 1000\n")
    app = run_grasp_demo(host="127.0.0.1", port=8767, object_name=str(mesh), client=client, block=False,
                         settings=PlannerSettings.load(cfg))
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
    assert "**Contacts**" in app.gui.result.content and "thumb (rigid)" in app.gui.result.content
    assert out.drift and max(out.drift.values()) <= DRIFT_MM * 1e-3 + 1e-4


def test_released_goals_plan_from_the_rigid_seed_and_hold_the_contacts(app):
    sel = app.state["selection"]
    T0 = sel.grasps.object_pose[sel.index]
    app.control.position = T0[:3, 3] + np.array([0.0, 0.003, 0.0])
    app.request_plan(animate=True)
    wait(app)
    out = app.state["outcome"]
    assert out.seed == "rigid IK seed" and out.rigid is not None and out.rigid.holds_contacts
    assert out.request.weights[1] == pytest.approx(wr_for_drift(DRIFT_MM * 1e-3))
    assert max(out.drift.values()) <= DRIFT_MM * 1e-3 + 1e-4
    assert "contacts held" in app.gui.status.content
    assert "Nearest pose with every contact held" in app.gui.goal_info.content


def test_a_random_reachable_goal_is_reached(app):
    from in_grasp.rigid import follow_thumb

    T1 = app.reachable_goal()
    assert T1 is not None
    wait(app)
    out = app.state["outcome"]
    np.testing.assert_allclose(out.request.desired_object_pose, T1, atol=1e-6)
    dp, dr = pose_error(out.result.final_object_pose, T1)
    assert out.result.feasible and dp < 0.002 and dr < np.radians(2)
    assert max(out.drift.values()) <= DRIFT_MM * 1e-3 + 1e-4
    # the goal is one every contact finger can follow: the rigid fit reaches it with the contacts held
    assert out.rigid.position_error < 1e-3 and out.rigid.holds_contacts
    assert follow_thumb  # (reachable_goal checks with it)


def test_the_drift_slider_sets_wr_under_rr_const_only(app):
    assert app.gui.drift.value == DRIFT_MM and app.gui.weights[1].disabled
    assert app.gui.weights[1].value == pytest.approx(wr_for_drift(DRIFT_MM * 1e-3))
    assert app.gui.preset.value == "rr"  # wr follows the slider; the preset still names the other weights
    app.gui.drift.value = 10.0
    assert app.gui.weights[1].value == pytest.approx(1.0)
    try:
        app.gui.variant.value = "rr_cost"  # wr is a cost weight there: the preset's again, editable
        assert app.gui.drift.disabled and not app.gui.weights[1].disabled
        assert app.gui.weights[1].value == PRESETS["rr"][1]
        assert app.controls.drift_limit_mm() is None
    finally:
        app.gui.variant.value = "rr_const"
        app.gui.drift.value = DRIFT_MM
    assert app.gui.weights[1].value == pytest.approx(wr_for_drift(DRIFT_MM * 1e-3))


def test_save_settings_writes_a_file_that_loads_back(app, monkeypatch, tmp_path):
    monkeypatch.setenv("IN_GRASP_CACHE", str(tmp_path))
    app.gui.T.value = 12
    try:
        path = app.controls.save_settings()  # what the Save settings button does
        assert path.parent == tmp_path and str(path) in app.gui.saved.content
        loaded = PlannerSettings.load(path)
        assert loaded == app.controls.current_settings()
        assert loaded.T == 12 and loaded.finger_drift_limit_mm == DRIFT_MM
        assert loaded.weights.wr is None and loaded.contact_check.surface_gap_mm == 1000
    finally:
        app.gui.T.value = 10


def test_contact_report_flags_lost_contacts():
    from types import SimpleNamespace

    from in_grasp.viz.grasp_demo import _contact_report

    class Plane:  # the object's surface is the plane z = 0 (object frame), outside above it
        def __call__(self, p):
            return np.atleast_2d(p)[:, 2]

    # index leaves, middle presses in; the thumb starts 2.5 mm off (Lightning Grasp allows 3) and stays
    tip_z = {0: (0.012, 0.020), 1: (0.012, 0.006), 3: (0.0145, 0.0145)}
    tip_pos = np.zeros((2, 4, 3))
    for f, (z0, z1) in tip_z.items():
        tip_pos[0, f, 2], tip_pos[1, f, 2] = z0, z1
    out = SimpleNamespace(request=SimpleNamespace(fingers=[0, 1, 3]), q=np.zeros((2, 16)),
                          T_obj=np.stack([np.eye(4)] * 2), tip_pos=tip_pos, drift={0: 0.008, 1: 0.001})
    md, problems = _contact_report(out, Plane(), 0.012, drift_limit_mm=5.0, gap_mm=2.0)
    assert problems == ["index: lost contact", "middle: penetrating"]
    assert "| thumb (rigid) | — | +2.5 | +2.5 |" in md
    md, problems = _contact_report(out, Plane(), 0.012, drift_limit_mm=5.0, gap_mm=100.0)
    assert problems == ["index: drifted"]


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

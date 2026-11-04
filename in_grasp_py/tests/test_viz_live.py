"""The live planner demo, headless (MIGRATION.md M4): plans, warm starts, the
latest-wins worker, GUI controls and failure handling."""

import threading
import time
import urllib.request

import numpy as np
import pytest

from in_grasp.kinematics import pose_error, wxyz_position_to_matrix
from in_grasp.viz.common import GREEN, RED
from in_grasp.viz.live import SUBSTEPS, LatestWins, densify


def test_latest_wins_runs_only_the_newest_pending_job():
    started, release = threading.Event(), threading.Event()
    ran = []

    def run(job):
        ran.append(job)
        if job == 1:
            started.set()
            release.wait(5)

    worker = LatestWins(run)
    worker.submit(1)
    assert started.wait(5)
    for job in (2, 3, 4):
        worker.submit(job)
    release.set()
    assert worker.wait_idle(5)
    assert ran == [1, 4]
    worker.close()


def test_latest_wins_survives_a_failing_job(capsys):
    ran = []

    def run(job):
        if job == "bad":
            raise RuntimeError("boom")
        ran.append(job)

    worker = LatestWins(run)
    worker.submit("bad")
    assert worker.wait_idle(5)
    worker.submit("ok")
    assert worker.wait_idle(5)
    assert ran == ["ok"]
    assert "boom" in capsys.readouterr().err
    worker.close()


def test_densify():
    q = np.stack([np.full(16, 0.0), np.full(16, 1.0), np.full(16, 3.0)])
    d = densify(q, 4)
    assert d.shape == (9, 16)
    np.testing.assert_allclose(d[::4], q)
    np.testing.assert_allclose(d[:5, 0], [0.0, 0.25, 0.5, 0.75, 1.0])


@pytest.fixture(scope="module")
def app():
    pytest.importorskip(
        "in_grasp._rr_const", reason="extension modules not built: pip install --no-build-isolation -e in_grasp_py"
    )
    from in_grasp.viz.live import run_live

    app = run_live(host="127.0.0.1", port=8766, block=False)
    assert app.worker.wait_idle(30)
    yield app
    app.player.stop()
    app.worker.close()
    app.server.stop()


def plan(app, animate=True):
    app.request_plan(animate=animate)
    assert app.worker.wait_idle(30)
    return app.state["outcome"]


def goal_error(out):
    return pose_error(out.result.final_object_pose, out.request.desired_object_pose)[0]


def test_server_serves_the_client(app):
    with urllib.request.urlopen(f"http://127.0.0.1:{app.server.get_port()}/", timeout=10) as r:
        assert r.status == 200


def test_initial_plan(app):
    out = app.state["outcome"]
    assert out.goal.row == 0 and out.seed == "two-stage"
    assert out.result.feasible and out.result.converged
    assert goal_error(out) < 5e-3
    assert len(out.q) == 10 * SUBSTEPS + 1
    np.testing.assert_allclose(out.T_obj[::SUBSTEPS], out.result.obj_traj, atol=1e-9)
    assert out.result.status_text in app.gui.result.content  # SNOPT INFO 1 or IPOPT Solve_Succeeded
    assert GREEN in app.gui.status.content
    assert not app.gui.plan.disabled


def test_moved_goal_replans_with_warm_start_and_animates(app):
    p0 = np.array(app.control.position)
    app.control.position = p0 + np.array([0.005, 0.0, -0.003])
    out = plan(app, animate=True)
    np.testing.assert_allclose(
        out.request.desired_object_pose, wxyz_position_to_matrix(app.control.wxyz, app.control.position)
    )
    assert out.seed == "warm start" and out.result.feasible
    assert goal_error(out) < 0.5 * pose_error(out.result.obj_traj[0], out.request.desired_object_pose)[0]
    # 1.5 s animation (deadline-based playback)
    t0 = time.time()
    while app.player.playing and time.time() - t0 < 5.0:
        time.sleep(0.05)
    assert time.time() - t0 < 2.5
    assert app.player.gui_step.value == app.player.n - 1


def test_live_burst_plans_the_last_pose(app):
    p0 = np.array(app.control.position)
    for k in range(10):
        app.control.position = p0 + np.array([0.0, 0.0005 * k, 0.0])
        app.request_plan(animate=False)
    assert app.worker.wait_idle(30)
    out = app.state["outcome"]
    np.testing.assert_allclose(out.request.desired_object_pose[:3, 3], app.control.position)
    assert not app.player.playing and app.player.gui_step.value == app.player.n - 1


def test_changing_T_falls_back_to_two_stage(app):
    app.gui.T.value = 15
    try:
        out = plan(app)
        assert out.seed == "two-stage" and len(out.result.joint_traj) == 16
        assert len(out.q) == 15 * SUBSTEPS + 1
    finally:
        app.gui.T.value = 10


def test_presets_fill_the_weights(app):
    app.gui.preset.value = "ik"
    assert [w.value for w in app.gui.weights] == [0.1, 0.1, 1.0, 0.0, 0.4]
    app.gui.weights[0].value = 0.2
    assert app.gui.preset.value == "custom"
    app.gui.preset.value = "rr"
    assert [w.value for w in app.gui.weights] == [0.001, 0.05, 1.0, 0.01, 0.4]


def test_rr_cost_variant(app):
    app.gui.variant.value = "rr_cost"
    try:
        out = plan(app)
        assert out.result.variant == "rr_cost" and out.result.feasible
    finally:
        app.gui.variant.value = "rr_const"


def test_failure_is_reported_and_the_ui_recovers(app, monkeypatch):
    def broken(*args, **kwargs):
        raise RuntimeError("solver exploded")

    monkeypatch.setattr(app.planners["rr_const"], "plan", broken)
    before = app.state["outcome"]
    plan(app)
    assert RED in app.gui.status.content and "solver exploded" in app.gui.status.content
    assert not app.gui.plan.disabled
    assert app.state["outcome"] is before
    monkeypatch.undo()
    assert plan(app).result.feasible


def test_goal_switch_plans_the_new_goal(app):
    app.gui.goal.value = app.gui.goal.options[40]
    assert app.worker.wait_idle(30)
    out = app.state["outcome"]
    assert out.goal.row == 40 and out.goal.name in app.gui.info.content
    np.testing.assert_allclose(app.control.position, out.goal.desired_pose[:3])
    assert out.result.feasible and goal_error(out) < 5e-3

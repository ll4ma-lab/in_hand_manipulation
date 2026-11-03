"""The finger-gaiting viewer, headless (MIGRATION.md M8, G5): his recorded runs as frames, a
planned gait as frames, and the GUI's run / source / plan controls."""

import urllib.request

import numpy as np
import pytest

from in_grasp.gait_data import available_gait_runs, load_gait_run

if not available_gait_runs():
    pytest.skip("YCB meshes for the gait objects not available", allow_module_level=True)

from in_grasp.viz.common import GREEN  # noqa: E402
from in_grasp.viz.gait import FRAMES_PER_SEGMENT, PLANNED, plan_frames, recorded_errors, recorded_frames  # noqa: E402


def fake_plan(run):
    """One relocation of the index finger, then an in-grasp move that shifts the object 1 cm in x."""
    from in_grasp.gait import GaitPlan, GaitSegment

    s = run.start
    q1 = s.joints.copy()
    q1[0] += 0.1
    moved = s.object_pose.copy()
    moved[0, 3] += 0.01
    reloc = GaitSegment("relocate", 0, np.stack([s.joints, q1]), np.stack([s.object_pose] * 2), s.targets, 1.0, "ok", True)
    ig = GaitSegment("in_grasp", None, np.stack([q1, q1]), np.stack([s.object_pose, moved]), s.targets, 0.1, "ok", True)
    return GaitPlan(segments=[reloc, ig], errors=[np.full(4, 0.02)], iterations=1, total_time=1.1)


def test_recorded_frames_follow_his_states():
    run = load_gait_run("banana", 0)
    f = recorded_frames(run)
    assert len(f.joints) == 1 + FRAMES_PER_SEGMENT * len(run.steps) == len(f.captions)
    np.testing.assert_allclose(f.joints[0], run.start.joints)
    for k, step in enumerate(run.steps, start=1):  # every recorded state is a frame
        i = k * FRAMES_PER_SEGMENT
        np.testing.assert_allclose(f.joints[i], step.state.joints)
        np.testing.assert_allclose(f.object_poses[i], step.state.object_pose, atol=1e-9)
        np.testing.assert_allclose(f.targets[i], step.state.targets, atol=1e-12)
    errors = recorded_errors(run)
    assert len(errors) == run.iterations + 1
    np.testing.assert_allclose(errors[-1], run.final_errors, atol=1e-6)


def test_plan_frames_carry_the_targets_with_the_object():
    run = load_gait_run("banana", 0)
    f = plan_frames(fake_plan(run))
    assert len(f.joints) == 1 + 2 * FRAMES_PER_SEGMENT
    assert f.captions[1].startswith("Iteration 1: relocate index") and f.captions[-1] == "Iteration 1: in-grasp move"
    np.testing.assert_allclose(f.targets[-1], run.start.targets + [0.01, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(f.targets[FRAMES_PER_SEGMENT], run.start.targets)


@pytest.fixture(scope="module")
def app():
    from in_grasp.viz.gait import run_gait

    app = run_gait(host="127.0.0.1", port=8767, run="banana_0", block=False)
    yield app
    app.player.stop()
    app.server.stop()


def test_server_serves_the_client(app):
    with urllib.request.urlopen(f"http://127.0.0.1:{app.server.get_port()}/", timeout=10) as r:
        assert r.status == 200


def test_starts_on_his_recorded_run(app):
    assert app.state["run"].obj == "banana" and app.state["run"].index == 0
    assert "Bala's run: **converged**" in app.gui.info.content
    app.gui.step.value = 30
    assert app.gui.caption.content.startswith("**Iteration 1: relocate")
    assert GREEN in app.gui.status.content


def test_switching_runs_and_sources(app):
    other = next(r for r in app.gui.run.options if r.startswith("sugar_box"))
    app.gui.run.value = other
    assert app.state["run"].obj == "sugar_box"
    app.gui.source.value = PLANNED
    assert "not planned" in app.gui.info.content and len(app.state["frames"].joints) == 1
    app.gui.run.value = "banana_0"


def test_plan_button_plans_and_shows_the_plan(app, monkeypatch):
    import in_grasp.gait as gait

    class FakePlanner:
        def __init__(self, mesh_path, **_):
            self.relocation_T = 10

        def plan(self, q, object_pose, targets, finger_order, max_iterations, progress):
            return fake_plan(load_gait_run("banana", 0))

    monkeypatch.setattr(gait, "GaitPlanner", FakePlanner)
    app.state["planners"].clear()
    app.gui.source.value = PLANNED
    t = app.start_plan()
    t.join(30)
    assert not t.is_alive() and not app.gui.plan.disabled
    assert app.gui.source.value == PLANNED
    assert len(app.state["frames"].joints) == 1 + 2 * FRAMES_PER_SEGMENT
    assert "planned: **not converged**" in app.gui.info.content

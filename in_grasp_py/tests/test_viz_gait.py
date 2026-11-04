"""The finger-gaiting viewer, headless (MIGRATION.md M8 G5, M9): his recorded runs as frames and
the GUI's run control."""

import urllib.request

import numpy as np
import pytest

from in_grasp.gait_data import available_gait_runs, load_gait_run

if not available_gait_runs():
    pytest.skip("YCB meshes for the gait objects not available", allow_module_level=True)

from in_grasp.viz.common import GREEN  # noqa: E402
from in_grasp.viz.gait import FRAMES_PER_SEGMENT, recorded_errors, recorded_frames  # noqa: E402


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


def test_switching_runs(app):
    other = next(r for r in app.gui.run.options if r.startswith("sugar_box"))
    app.gui.run.value = other
    assert app.state["run"].obj == "sugar_box"
    assert "finger order [3, 2, 1, 0]" in app.gui.info.content
    app.gui.run.value = "banana_0"
    assert app.state["run"].obj == "banana"

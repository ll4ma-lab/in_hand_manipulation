"""The finger-gaiting viewer, headless (MIGRATION.md M8 G5, M9): his recorded runs as frames and
the GUI's run control."""

import time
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


def test_plan_options_map_the_gui_choices():
    from in_grasp.viz.gait import plan_options

    assert plan_options("cpp", "cpp_gait_traj", "poisson", 0, False) == {
        "relocation_options": {"seed": 0}, "in_grasp_options": {"seed": 0, "hulls": "poisson", "fixes": {}}}
    kw = plan_options("python", "cpp_sd", "voxel_0.9", None, True)
    assert kw["in_grasp_options"]["fixes"] == {"c_tol_size": True, "f_dof": True}
    assert kw["shell_fixes"] == {"fill_missing_response_fields": True, "f_index_as_int64": True}
    assert "relocation_options" not in kw


def test_plan_this_run_with_his_cpp_servers(app):
    from in_grasp import gait2017

    pytest.importorskip("PyKDL", reason="PyKDL not installed: scripts/build_pykdl.sh")  # his gait loop
    if not gait2017.available():
        pytest.skip("his C++ gait servers not built, or no SNOPT")
    app.gui.run.value = "banana_0"
    app.plan()
    app.state["planning"].result(timeout=300)
    deadline = time.time() + 10
    while app.gui.show.value != "Planned" and time.time() < deadline:
        time.sleep(0.05)
    how, run = app.state["planned"]["banana_0"]
    assert how.startswith("cpp + cpp_gait_traj, seed 0") and run.converged
    assert "His loop with cpp + cpp_gait_traj" in app.gui.info.content
    assert GREEN in app.gui.status.content
    app.gui.show.value = "Recorded"
    assert "His loop with" not in app.gui.info.content

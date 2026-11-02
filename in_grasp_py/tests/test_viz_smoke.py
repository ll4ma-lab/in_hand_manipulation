"""Start the replay viewer headless and drive its GUI callbacks."""

import urllib.request

import pytest

from in_grasp.viz.replay import run_replay


@pytest.fixture(scope="module")
def app():
    app = run_replay(host="127.0.0.1", port=8765, block=False)
    yield app
    app.server.stop()


def test_server_serves_the_client(app):
    with urllib.request.urlopen(f"http://127.0.0.1:{app.server.get_port()}/", timeout=10) as r:
        assert r.status == 200


def test_initial_goal_loaded(app):
    assert app.state["goal"].row == 0
    assert app.state["q"].shape == (100, 16)
    assert "Final object pose vs goal" in app.gui.info.content


def test_switch_goal_method_and_step(app):
    app.gui.goal.value = app.gui.goal.options[42]
    assert app.state["goal"].row == 42

    app.gui.method.value = "trinkle"
    assert app.state["goals"][0].traj_file == app.state["goal"].traj_file
    assert app.state["T_obj"].shape == (100, 4, 4)

    app.gui.step.value = 57
    assert app.gui.step.value == 57
    assert "#dc2626" not in app.gui.status.content

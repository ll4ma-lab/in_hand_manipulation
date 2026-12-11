"""The step-1 gait demo, headless, with a stub Lightning Grasp client (no GPU): building the library and the graph,
a start grasp, expanding it, and the edge readouts."""

from __future__ import annotations

import urllib.request

import pytest

from test_viz_goal_search import StubClient

pytest.importorskip("in_grasp._rr_const", reason="extension modules not built: uv sync")


@pytest.fixture(scope="module")
def app(tmp_path_factory):
    import trimesh

    from in_grasp.viz.gait_step import run_gait_step

    tmp = tmp_path_factory.mktemp("gait_step")
    mesh = tmp / "ball.stl"
    trimesh.creation.icosphere(radius=0.035, subdivisions=3).export(mesh)
    app = run_gait_step(host="127.0.0.1", port=8769, object_name=str(mesh), client=StubClient(tmp), block=False)
    assert app.wait_idle(300)
    yield app
    app.player.stop()
    app.server.stop()


def test_server_serves_the_client(app):
    with urllib.request.urlopen(f"http://127.0.0.1:{app.server.get_port()}/", timeout=10) as r:
        assert r.status == 200


def test_the_library_and_a_start_grasp(app):
    lib = app.state["library"]
    assert len(lib) == 10 and app.state["graph"] is not None
    assert "10 grasps" in app.gui.lib_status.content
    source = app.state["source"]
    assert lib.category[source] in ("3f", "4f")  # starts are fingertip grasps
    assert "Library grasp" in app.gui.start_info.content and "ε" in app.gui.start_info.content


def test_expanding_the_start(app):
    app.gui.auto_verify.value = 1
    app.find_next_step()
    assert app.wait_idle(300)
    ex = app.state["expansion"]
    assert ex is not None and ex.source == app.state["source"]
    assert "poses tried" in app.gui.summary.content
    edges = app.state["edges"]
    assert all(e.reachable for e in edges)
    if edges:  # the synthetic grasps' contacts aren't on the ball, so reachable switches are rare
        e = app.state["edge"]
        assert e is edges[0] and app.state["frames"] is not None
        app.show_frame(len(app.state["frames"][0]) - 1)
        app.take_step()
        assert app.state["source"] != ex.source and "after 1 step" in app.gui.start_info.content

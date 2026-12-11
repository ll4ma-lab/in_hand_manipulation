"""The goal-search demo, headless, with a stub Lightning Grasp client (no GPU): building the library from the
four grasp sets, searching around a goal, stepping through candidates and the report."""

from __future__ import annotations

import urllib.request

import numpy as np
import pytest

from in_grasp.grasps import GraspSet


class StubClient:
    """Synthetic grasp sets: none cached at first; palm sets have the palm touching every grasp."""

    def __init__(self, tmp_path):
        self.tmp_path = tmp_path
        self.store: dict = {}
        self.calls: list = []

    def unavailable_reason(self):
        return None

    def cached(self, mesh, **params):
        return self.store.get((str(mesh), tuple(sorted(params.items()))))

    def generate(self, mesh, force=False, **params):
        from conftest import write_synthetic_grasps

        self.calls.append((str(mesh), force, params))
        n = 3 if params["n_contact"] == 3 else 2
        gs = GraspSet.load(write_synthetic_grasps(self.tmp_path / f"g{len(self.calls)}.npz", mesh, n=n))
        gs.palm_contact[:] = params["palm_contacts"]
        self.store[(str(mesh), tuple(sorted(params.items())))] = gs
        return gs

    def close(self):
        pass


@pytest.fixture(scope="module")
def app(tmp_path_factory):
    import trimesh

    from in_grasp.viz.goal_search import run_goal_search

    tmp = tmp_path_factory.mktemp("goal_search")
    mesh = tmp / "ball.stl"
    trimesh.creation.icosphere(radius=0.035, subdivisions=3).export(mesh)
    app = run_goal_search(host="127.0.0.1", port=8768, object_name=str(mesh), client=StubClient(tmp), block=False,
                          library_size=1234)
    assert app.wait_idle()
    yield app
    app.server.stop()


def test_server_serves_the_client(app):
    with urllib.request.urlopen(f"http://127.0.0.1:{app.server.get_port()}/", timeout=10) as r:
        assert r.status == 200


def test_the_library_has_the_four_grasp_sets(app):
    calls = app.client.calls
    assert len(calls) == 4 and all(not force for _, force, _ in calls)
    assert {(p["n_contact"], p["palm_contacts"]) for _, _, p in calls} == {(3, False), (3, True), (4, False), (4, True)}
    assert all(p["keep"] == 1234 for _, _, p in calls)  # every grasp that passes the filter, not the best 200
    assert all(p.get("batch_inner") == (64 if p["palm_contacts"] else None) for _, _, p in calls)
    lib = app.state["library"]
    assert len(lib) == 10 and set(lib.category) == {"3f", "4f", "3f+palm", "4f+palm"}
    assert "10 grasps" in app.gui.lib_status.content


def test_the_goal_starts_at_the_best_grasp_and_finds_it(app):
    lib = app.state["library"]
    best = int(np.argmax(lib.epsilon))
    np.testing.assert_allclose(app.goal(), lib.object_pose[best], atol=1e-6)
    res, cands = app.state["result"], app.state["cands"]
    assert best in cands and res.d[best] < 1e-3
    assert "candidate grasps" in app.gui.search_status.content
    np.testing.assert_allclose(app.gui.goal_pos.value, lib.object_pose[best][:3, 3] * 1e3, atol=0.01)


def test_type_filters_and_threshold(app):
    lib = app.state["library"]
    for c, h in app.gui.cats.items():
        h.value = c == "3f+palm"
    assert app.wait_idle()
    assert set(lib.category[app.state["cands"]]) <= {"3f+palm"}
    for h in app.gui.cats.values():
        h.value = True
    app.gui.k.value = 0.5
    T = app.goal().copy()
    T[:3, 3] += (0.5, 0.0, 0.0)
    app.set_goal(T)
    assert app.wait_idle()
    assert len(app.state["cands"]) == 0 and "No grasp within" in app.gui.search_status.content
    assert app.selected() == app.state["result"].nearest  # the nearest grasp is shown instead
    app.gui.k.value = 2.0


def test_stepping_through_candidates_shows_each_grasp(app):
    lib = app.state["library"]
    app.set_goal(lib.object_pose[0])  # a pose several grasps share (the synthetic sets reuse their poses)
    assert app.wait_idle()
    cands = app.state["cands"]
    assert len(cands) >= 2
    app.select_rank(1)
    i = app.selected()
    assert i == cands[1]
    gs, j = lib.locate(i)
    np.testing.assert_allclose(app.scene.obj_frame.position, gs.object_pose[j][:3, 3], atol=1e-6)
    assert f"grasp #{i}" in app.gui.info.content
    report = app.report()
    assert f"{len(cands)} candidate grasps" in report and len(report.splitlines()) == 5 + len(cands)


def test_goal_fields_move_the_gizmo(app):
    app.gui.goal_pos.value = (95.0, 1.0, -2.0)
    app.gui.goal_rpy.value = (0.0, 0.0, 30.0)
    assert app.wait_idle()
    np.testing.assert_allclose(app.control.position, (0.095, 0.001, -0.002), atol=1e-9)

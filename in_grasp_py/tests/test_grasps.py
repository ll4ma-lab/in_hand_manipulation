"""Lightning Grasp grasps for the planner: the grasp file, the client's cache, the object catalogue, and
(with a GPU and Lightning Grasp's environment) the worker end to end."""

from __future__ import annotations

import shutil
import subprocess

import numpy as np
import pytest
import trimesh

from in_grasp.config import GraspSettings
from in_grasp.grasps import GraspGenerationError, GraspSet, LightningGrasp, object_stem
from in_grasp.hand import ALLEGRO_V5, ALLEGRO_V4_BALA
from in_grasp.kinematics import THUMB, HandModel
from in_grasp.objects import HAND_SIZED, YCB_MESHES, ObjectEntry, catalog
from in_grasp.paths import lightning_python, lightning_root, ycb_root


def test_grasp_set_loads_and_orders(synthetic_grasps):
    gs = GraspSet.load(synthetic_grasps)
    assert len(gs) == 3 and gs.q.shape == (3, 16) and gs.object_pose.shape == (3, 4, 4)
    assert list(gs.order("epsilon")) == [0, 1, 2]
    assert list(gs.order("joint_margin")) == [2, 1, 0]
    assert gs.metrics["contact_margin"].shape == (3,) and (gs.metrics["contact_margin"] >= 0).all()
    assert gs.label(2) == "#2 ε 0.100 · index+middle+ring+thumb"


def test_grasp_requests_start_from_the_grasp(synthetic_grasps):
    gs = GraspSet.load(synthetic_grasps)
    goal = gs.object_pose[1].copy()
    goal[:3, 3] += 0.01
    req = gs.request(1, goal, T=5)
    np.testing.assert_array_equal(req.init_joints, gs.q[1])
    np.testing.assert_array_equal(req.object_pose, gs.object_pose[1])
    assert THUMB in req.fingers and list(req.fingers) == [0, 1, 3] and req.T == 5
    pytest.importorskip("in_grasp._rr_const", reason="extension modules not built: uv sync")
    from in_grasp import Planner

    Planner().validate(req)


def test_cache_key(tmp_path, sphere_mesh):
    lg = LightningGrasp(root=tmp_path / "nowhere", cache_dir=tmp_path / "cache")
    a = lg.cache_path(sphere_mesh)
    assert a.parent == tmp_path / "cache" and a.name.startswith("ball-")
    assert lg.cache_path(sphere_mesh, seed=7) == a  # a redraw replaces the entry
    assert lg.cache_path(sphere_mesh, n_contact=4) != a
    assert lg.cache_path(sphere_mesh, keep=40) != a  # every setting but the seed is in the key
    assert lg.cache_path(sphere_mesh, canonical_box_min=[0.07, -0.03, -0.065]) != a
    other = LightningGrasp(root=tmp_path / "nowhere", cache_dir=tmp_path / "cache",
                           settings=GraspSettings.load().with_params(dedupe_position_mm=1.0))
    assert other.cache_path(sphere_mesh) != a
    with pytest.raises(ValueError):
        lg.cache_path(sphere_mesh, colour="red")
    assert lg.cached(sphere_mesh) is None
    assert "no Lightning Grasp checkout" in lg.unavailable_reason()
    with pytest.raises(GraspGenerationError, match="no Lightning Grasp checkout"):
        lg.generate(sphere_mesh)


def test_cached_grasps_load_without_lightning_grasp(tmp_path, sphere_mesh):
    from conftest import write_synthetic_grasps

    lg = LightningGrasp(root=tmp_path / "nowhere", cache_dir=tmp_path / "cache")
    write_synthetic_grasps(lg.cache_path(sphere_mesh), sphere_mesh)
    assert len(lg.cached(sphere_mesh)) == 3
    assert len(lg.generate(sphere_mesh)) == 3  # from the cache; no worker needed


def test_client_is_v5_only():
    with pytest.raises(ValueError):
        LightningGrasp(hand=ALLEGRO_V4_BALA)


def test_object_stem(tmp_path):
    assert object_stem(tmp_path / "013_apple/google_16k/nontextured.stl") == "013_apple"
    assert object_stem(tmp_path / "part.stl") == "part"


def test_mesh_files_must_be_in_metres(tmp_path, sphere_mesh):
    e = ObjectEntry.from_path(sphere_mesh)
    assert e.name == "ball" and e.grasp_mesh == e.display_mesh == sphere_mesh.resolve()
    assert e.max_extent == pytest.approx(0.07, abs=1e-3)
    big = tmp_path / "mm.stl"
    trimesh.creation.box((70.0, 70.0, 70.0)).export(big)
    with pytest.raises(ValueError, match="metres"):
        ObjectEntry.from_path(big)


@pytest.mark.skipif(not ycb_root().is_dir(), reason="YCB meshes not downloaded (uv run in-grasp-fetch-ycb)")
def test_catalog_lists_balas_objects_first_then_hand_sized_ones():
    cat = catalog()
    names = [e.name for e in cat]
    assert names[: len(YCB_MESHES)] == list(YCB_MESHES)
    rest = cat[len(YCB_MESHES):]
    assert rest and all(e.max_extent <= HAND_SIZED for e in rest)
    assert all(e.grasp_mesh.name == "nontextured.stl" for e in cat)


# ---------------- the worker, end to end (GPU) ----------------
def _gpu_ready() -> str | None:
    if not (lightning_root() / "lygra").is_dir() or not lightning_python().is_file():
        return "Lightning Grasp's checkout or environment not found"
    if shutil.which("nvidia-smi") is None or subprocess.run(["nvidia-smi"], capture_output=True).returncode:
        return "no CUDA GPU"
    if not ycb_root().is_dir():
        return "YCB meshes not downloaded (uv run in-grasp-fetch-ycb)"
    return None


@pytest.mark.gpu
@pytest.mark.skipif(_gpu_ready() is not None, reason=str(_gpu_ready()))
def test_lightning_grasp_worker_end_to_end(tmp_path):
    mesh = ycb_root() / "013_apple/google_16k/nontextured.stl"
    cfg = tmp_path / "grasps.yaml"  # a partial settings file, as a user would write it
    cfg.write_text("filter:\n  keep: 40\n  dedupe_position_mm: 5.0\nsynthesis:\n  seed: 1\n")
    settings = GraspSettings.load(cfg)
    lg = LightningGrasp(cache_dir=tmp_path, settings=settings)
    try:
        gs = lg.generate(mesh)
    finally:
        lg.close()
    assert gs.meta["params"] == settings.params()  # the worker ran with exactly these settings
    assert 0 < len(gs) <= 40 and gs.meta["params"]["n_contact"] == 3
    for i in range(len(gs)):  # deduplicated with the file's thresholds
        for j in range(i):
            near = (np.abs(gs.q[i] - gs.q[j]).max() < 0.05
                    and np.linalg.norm(gs.object_pose[i, :3, 3] - gs.object_pose[j, :3, 3]) < 0.005)
            assert not near, (i, j)
    assert gs.fingers[:, THUMB].all() and (gs.fingers.sum(1) == 3).all()
    assert (gs.metrics["epsilon"] > 0).all()
    hand = HandModel(ALLEGRO_V5)
    assert (gs.q >= hand.lower - 1e-6).all() and (gs.q <= hand.upper + 1e-6).all()
    # The contacts lie on the fingertips of the planner's own model of the hand: within Lightning Grasp's
    # 3 mm contact tolerance (plus 1 mm: it uses the tip mesh's convex hull) of each tip's collision mesh.
    tips = {}
    for f, link in enumerate(ALLEGRO_V5.tip_links):
        col = hand.urdf.link_map[link].collisions[0]
        m = trimesh.load(ALLEGRO_V5.urdf.parent / col.geometry.mesh.filename, force="mesh")
        m.apply_scale(col.geometry.mesh.scale)
        m.apply_transform(col.origin)
        tips[f] = m
    for i in range(len(gs)):
        hand.urdf.update_cfg(hand.urdf_cfg(gs.q[i]))
        for k, f in enumerate(gs.contact_finger[i]):
            T = np.asarray(hand.urdf.get_transform(ALLEGRO_V5.tip_links[f], "palm_link"))
            p = (np.linalg.inv(T) @ np.append(gs.contact_pos[i, k], 1.0))[:3]
            d = trimesh.proximity.closest_point(tips[f], p[None])[1][0]
            assert d < 0.004, (i, f, p, d)

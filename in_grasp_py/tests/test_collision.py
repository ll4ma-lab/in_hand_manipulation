"""Bala's FCL collision layer (MIGRATION.md M8, G1)."""

import numpy as np
import pytest
import trimesh

from in_grasp.binvox import cached_binvox, write_binvox

gait = pytest.importorskip("in_grasp._finger_gait", reason="gait module not built (needs fcl and octomap)")

from in_grasp.collision import BALA_LINKS, HandCollision, pose7  # noqa: E402
from in_grasp.gait_data import available_gait_runs, load_gait_run  # noqa: E402
from in_grasp.paths import ycb_root  # noqa: E402

TIP = BALA_LINKS.index("index_tip")  # a 12 mm sphere at the link origin


@pytest.fixture(scope="module")
def cube_env(tmp_path_factory):
    """A 40 mm cube centred at the palm origin."""
    path = tmp_path_factory.mktemp("vox") / "cube.binvox"
    assert write_binvox(trimesh.creation.box((0.04, 0.04, 0.04)), path) == 20**3
    hc = HandCollision()
    hc.env.load_obj(str(path))
    hc.set_object_pose(np.eye(4))
    return hc


def tip_distance(hc, x):
    poses = [pose7(np.eye(4))] * len(BALA_LINKS)
    T = np.eye(4)
    T[0, 3] = x
    poses[TIP] = pose7(T)
    d, p_link, p_obj = hc.env.check_contacts(poses, [TIP])[0]
    return d, p_link, p_obj


@pytest.mark.parametrize("x, expected", [(0.05, 0.018), (0.04, 0.008), (0.031, -0.001)])
def test_sphere_to_cube_distance(cube_env, x, expected):
    d, p_link, p_obj = tip_distance(cube_env, x)
    assert d == pytest.approx(expected, abs=1e-3)
    if d > 0:
        np.testing.assert_allclose(p_obj, [0.02, p_obj[1], p_obj[2]], atol=1e-3)  # on the cube's +x face
        assert p_link[0] == pytest.approx(x - 0.012, abs=1e-3)


def test_penetration_is_negative(cube_env):
    d, *_ = tip_distance(cube_env, 0.025)
    assert d < -0.005


@pytest.mark.skipif(not available_gait_runs(), reason="YCB meshes for the gait objects not available")
def test_recorded_contacts_put_the_tip_centres_on_the_surface():
    """In Bala's runs the fingertip frame (our tip-sphere centre) sits on the object surface, so each
    12 mm tip sphere penetrates by about its radius; the link boxes behind the tips don't."""
    run = load_gait_run("banana", 0)
    hc = HandCollision()
    hc.set_object(ycb_root() / run.ycb_id / "google_16k" / "nontextured.stl", run.start.object_pose)
    contacts = hc.distances(run.start.joints)
    tips = [contacts[BALA_LINKS.index(f"{f}_tip")][0] for f in ("index", "middle", "ring", "thumb")]
    np.testing.assert_allclose(tips, -0.012, atol=0.003)


@pytest.mark.skipif(not available_gait_runs(), reason="YCB meshes for the gait objects not available")
def test_tip_sphere_distances_follow_the_mesh():
    """Across poses near the banana, his layer's tip-sphere signed distance follows the mesh's
    signed distance minus the 12 mm radius while the centre is outside the mesh: about 1-2 mm short,
    because the nearest part of a voxelised curved surface is a protruding cube corner. Deeper, it
    saturates near -radius: his signed distance is a minimum over individual voxel boxes, and no
    single box is penetrated by more than about the sphere's radius."""
    run = load_gait_run("banana", 0)
    mesh_path = ycb_root() / run.ycb_id / "google_16k" / "nontextured.stl"
    mesh = trimesh.load(mesh_path, force="mesh")
    hc = HandCollision()
    hc.env.load_obj(str(cached_binvox(mesh_path)))
    hc.set_object_pose(np.eye(4))
    rng = np.random.default_rng(1)
    centres = mesh.sample(80) + rng.normal(scale=0.012, size=(80, 3))
    sd_centre = -trimesh.proximity.signed_distance(mesh, centres)  # trimesh: positive inside
    got = []
    for c in centres:
        poses = [pose7(np.eye(4))] * len(BALA_LINKS)
        T = np.eye(4)
        T[:3, 3] = c
        poses[TIP] = pose7(T)
        got.append(hc.env.check_contacts(poses, [TIP])[0][0])
    got = np.array(got)
    outside = sd_centre > 0.002
    err = got[outside] - (sd_centre[outside] - 0.012)
    assert -3e-3 < np.median(err) < 0 and np.abs(err).max() < 5e-3, (np.median(err), np.abs(err).max())
    inside = sd_centre < -0.002
    assert inside.sum() > 5 and np.all(np.abs(got[inside] + 0.012) < 3e-3), got[inside]

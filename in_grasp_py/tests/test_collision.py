"""Bala's FCL collision layer (MIGRATION.md M8, G1)."""

import numpy as np
import pytest
import trimesh

from in_grasp.binvox import write_binvox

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

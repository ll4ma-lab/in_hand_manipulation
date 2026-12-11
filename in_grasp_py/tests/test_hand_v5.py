"""The pipeline's one hand model: the Allegro V5 asset is the lab robot's hand, and the planner, the
Python kinematics and the viewers all run on it by default."""

from __future__ import annotations

import subprocess
import sys

import numpy as np
import pytest
import yourdfpy

from in_grasp.assets import load_hand_urdf
from in_grasp.hand import ALLEGRO_V4_BALA, ALLEGRO_V5, DEFAULT_HAND
from in_grasp.kinematics import HandModel
from in_grasp.paths import REPO_ROOT

LEGO = REPO_ROOT.parents[1] / "lego_death_star_project"
LAB_URDF = LEGO / "builder/assets/robots/lab/med14_allegro.urdf"
V5_SOURCE = LEGO / "builder/.cache/sources/allegro_hand_ros2_v5"
GENERATOR = REPO_ROOT / "in_grasp_py/scripts/make_allegro_v5.py"

# play2perfect isaacsimenvs/tasks/play/robots.py: fingertip hemisphere centres in the distal links' frames
P2P_FINGERTIPS = {"link_3_0": (0.0002, -0.0009, 0.0381), "link_7_0": (0.0002, -0.0009, 0.0381),
                  "link_11_0": (0.0002, -0.0009, 0.0381), "link_15_0": (-0.0001, -0.0005, 0.0488)}


@pytest.fixture(scope="module")
def v5() -> yourdfpy.URDF:
    return load_hand_urdf(ALLEGRO_V5.urdf, load_meshes=False)


def test_v5_is_the_default_hand():
    assert DEFAULT_HAND is ALLEGRO_V5
    assert HandModel().spec is ALLEGRO_V5


def test_v5_has_the_planner_joint_layout(v5):
    assert v5.base_link == "palm_link"
    assert list(v5.actuated_joint_names) == list(ALLEGRO_V5.joint_names)
    for f in range(4):  # each finger's 4 joints chain from the palm to its contact frame
        chain = [j.name for j in v5.robot.joints if j.type == "revolute"][4 * f:4 * f + 4]
        assert chain == list(ALLEGRO_V5.joint_names[4 * f:4 * f + 4])
        assert v5.joint_map[f"joint_{4 * f + 3}_0_contact"].parent == ALLEGRO_V5.tip_links[f]


def test_every_mesh_exists(v5):
    meshes = {g.geometry.mesh.filename for link in v5.robot.links for g in (*link.visuals, *link.collisions)
              if g.geometry is not None and g.geometry.mesh is not None}
    assert meshes and all((ALLEGRO_V5.urdf.parent / m).is_file() for m in meshes)


@pytest.mark.skipif(not LAB_URDF.is_file(), reason="lego_death_star_project/builder lab robot not present")
def test_v5_matches_the_lab_robot(v5):
    """Every hand joint (origin, axis, limits, parent, child) equals the Med 14 + Allegro V5 model."""
    lab = yourdfpy.URDF.load(LAB_URDF, load_meshes=False, build_scene_graph=False, load_collision_meshes=False,
                             build_collision_scene_graph=False)
    ours = [j for j in v5.robot.joints if not j.name.endswith("_contact")]
    assert len(ours) == 20  # 16 joints and 4 fixed tips
    for j in ours:
        other = lab.joint_map[j.name]
        assert (j.type, j.parent, j.child) == (other.type, other.parent, other.child), j.name
        np.testing.assert_allclose(j.origin, other.origin, atol=1e-9, err_msg=j.name)
        if j.type == "revolute":
            np.testing.assert_allclose(j.axis, other.axis, atol=1e-12)
            assert (j.limit.lower, j.limit.upper) == (other.limit.lower, other.limit.upper), j.name


def test_contact_frames_are_play2perfects_fingertip_centres(v5):
    v5.update_cfg(np.zeros(16))
    for distal, expected in P2P_FINGERTIPS.items():
        contact = f"{distal}_contact"
        p = np.asarray(v5.get_transform(contact, distal))[:3, 3]
        np.testing.assert_allclose(p, expected, atol=5e-4, err_msg=distal)


@pytest.mark.skipif(not V5_SOURCE.is_dir(), reason="builder's allegro_hand_ros2_v5 checkout not present")
def test_the_asset_is_reproducible(tmp_path):
    subprocess.run([sys.executable, str(GENERATOR), "--source", str(V5_SOURCE), "--out", str(tmp_path)],
                   check=True, capture_output=True)
    ours = ALLEGRO_V5.urdf.parent
    for f in [ALLEGRO_V5.urdf.name, "NOTICE.md", "LICENSE", *(f"meshes/{m.name}" for m in (ours / "meshes").iterdir())]:
        assert (tmp_path / f).read_bytes() == (ours / f).read_bytes(), f


# ---------------- the planner on the V5 ----------------
pytest.importorskip("in_grasp._rr_const", reason="extension modules not built: uv sync")
from in_grasp import Planner, SolverOptions, plan_two_stage  # noqa: E402
from in_grasp.kinematics import pose_error  # noqa: E402


@pytest.fixture(scope="module")
def planner() -> Planner:
    return Planner()


def test_planner_defaults_to_the_v5(planner):
    assert planner.hand is ALLEGRO_V5
    assert Planner(hand=ALLEGRO_V4_BALA).hand is ALLEGRO_V4_BALA


def test_planner_limits_and_fk_match_the_urdf(planner):
    hand = HandModel(ALLEGRO_V5)
    np.testing.assert_allclose(planner.lower_limits, hand.lower)
    np.testing.assert_allclose(planner.upper_limits, hand.upper)
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.uniform(hand.lower, hand.upper)
        for f in range(4):
            np.testing.assert_allclose(planner.fingertip_pose(q, f), hand.tip_transform(q, f), atol=1e-9)


def test_planner_moves_an_object_on_the_v5(planner, synthetic_grasps):
    from in_grasp.grasps import GraspSet

    gs = GraspSet.load(synthetic_grasps)
    T0 = gs.object_pose[0]
    T1 = T0.copy()
    T1[:3, 3] += (0.0, 0.0, 0.004)
    req = gs.request(0, T1)
    planner.validate(req)
    _, res = plan_two_stage(planner, req, SolverOptions(solver="ipopt", time_limit=10))
    assert res.feasible
    assert pose_error(res.final_object_pose, T1)[0] < pose_error(T0, T1)[0]

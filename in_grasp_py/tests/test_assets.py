from pathlib import Path

from in_grasp.assets import _resolve_mesh, load_hand_urdf
from in_grasp.kinematics import JOINT_NAMES
from in_grasp.paths import PLANNER_URDF


def test_urdf_has_the_16_hand_joints():
    urdf = load_hand_urdf(PLANNER_URDF, load_meshes=False)
    assert sorted(urdf.actuated_joint_names) == sorted(JOINT_NAMES)


def test_every_visual_mesh_resolves_to_a_vendored_file():
    urdf = load_hand_urdf(PLANNER_URDF, load_meshes=False)
    meshes = [
        v.geometry.mesh.filename
        for link in urdf.robot.links
        for v in link.visuals
        if v.geometry is not None and v.geometry.mesh is not None
    ]
    assert meshes, "expected mesh visuals in allegro.urdf"
    missing = [m for m in meshes if not Path(_resolve_mesh(m)).is_file()]
    assert not missing

import numpy as np
import pytest

from in_grasp.data import load_goal_poses
from in_grasp.objects import YCB_MESHES, base_name, load_object_mesh
from in_grasp.paths import ycb_root


def test_every_benchmark_object_has_a_ycb_mapping():
    names = {base_name(g.name) for g in load_goal_poses("relaxed-rigidity")}
    assert names <= set(YCB_MESHES), names - set(YCB_MESHES)


@pytest.mark.skipif(not ycb_root().is_dir(), reason="YCB meshes not available (set IN_GRASP_YCB_ROOT)")
@pytest.mark.parametrize("name", sorted(YCB_MESHES))
def test_object_mesh_loads_centred(name):
    mesh = load_object_mesh(name, textured=False)
    assert mesh is not None
    np.testing.assert_allclose(mesh.bounds.mean(axis=0), 0.0, atol=1e-9)

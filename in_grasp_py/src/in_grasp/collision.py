"""Hand-object signed distances with Bala's FCL collision layer (MIGRATION.md M8, G1).

``in_grasp._finger_gait.HandEnv`` is his ``fcl_ccheck::handEnv`` (in_hand_collision_lib@15c9c78 on
ll4ma_collision_wrapper@391e5e6): the hand links are the URDF collision primitives, the object is
an octree of 2 mm boxes from a binvox file, and distances come from FCL's libccd signed distance
(negative when penetrating). This wraps it with link poses from our kinematics.
"""

from __future__ import annotations

import importlib
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .binvox import cached_binvox
from .hand import ALLEGRO_V4_BALA
from .kinematics import PALM_FRAME, HandModel
from .paths import PLANNER_URDF

# The collision links of his 2018 relocation server (finger_relocation/src/fg_server.cpp@15c9c78),
# as he listed them: thumb_link_2 appears twice, so thumb_link_3 is never checked.
BALA_LINKS = (
    "index_link_1", "index_link_2", "index_tip",
    "middle_link_1", "middle_link_2", "middle_tip",
    "ring_link_1", "ring_link_2", "ring_tip",
    "thumb_link_2", "thumb_link_2", "thumb_tip",
)  # fmt: skip


def _gait_module():
    try:
        return importlib.import_module("in_grasp._finger_gait")
    except ImportError as e:
        raise ImportError(
            "in_grasp._finger_gait is not built (needs fcl and octomap: apt install libfcl-dev liboctomap-dev, then uv sync)"
        ) from e


def pose7(T: np.ndarray) -> list[float]:
    """[x y z qx qy qz qw], the pose layout of his collision code."""
    return [*map(float, T[:3, 3]), *map(float, Rotation.from_matrix(T[:3, :3]).as_quat())]


class HandCollision:
    def __init__(self, links=BALA_LINKS, resolution: float = 0.002, hand: HandModel | None = None):
        self.links = tuple(links)
        self.hand = hand if hand is not None else HandModel(ALLEGRO_V4_BALA)  # V4 only (primitive collisions)
        self.env = _gait_module().HandEnv(str(PLANNER_URDF), list(self.links), resolution)
        self.resolution = resolution

    def set_object(self, mesh_path: Path, pose: np.ndarray) -> None:
        """Load the object (its mesh file's frame) as an octree and place it at ``pose`` (palm_link)."""
        self.env.load_obj(str(cached_binvox(mesh_path, self.resolution)))
        self.set_object_pose(pose)

    def set_object_pose(self, pose: np.ndarray) -> None:
        self.env.update_grasp_obj_pose(pose7(pose))

    def link_poses(self, q: np.ndarray) -> list[list[float]]:
        self.hand.urdf.update_cfg(self.hand.urdf_cfg(q))
        return [pose7(np.asarray(self.hand.urdf.get_transform(n, PALM_FRAME))) for n in self.links]

    def distances(self, q: np.ndarray, link_idx=None):
        """Signed distance (m), point on the link and point on the object, per link index."""
        idx = list(range(len(self.links))) if link_idx is None else list(link_idx)
        return self.env.check_contacts(self.link_poses(q), idx)

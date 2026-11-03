"""Hand kinematics and pose conventions shared with the C++ planner.

Conventions (matching in_grasp_server.cpp and Bala's Python tools):
- Poses are expressed in ``palm_link``.
- A 6-vector pose is ``[x, y, z, roll, pitch, yaw]`` with ROS
  ``tf.transformations`` static-XYZ Euler angles (scipy ``"xyz"``).
- Joint vectors are 16 long, ordered index, middle, ring, thumb, joints 0..3.
- The object follows the rigid finger's tip:
  ``T_obj(t) = T_tip(t) @ inv(T_tip(0)) @ T_obj(0)``.
"""

from __future__ import annotations

import numpy as np
import yourdfpy
from scipy.spatial.transform import Rotation

from .assets import load_hand_urdf

FINGERS = ("index", "middle", "ring", "thumb")
JOINT_NAMES = tuple(f"{f}_joint_{j}" for f in FINGERS for j in range(4))
PALM_FRAME = "palm_link"
THUMB = 3


def pose6_to_matrix(pose: np.ndarray) -> np.ndarray:
    pose = np.asarray(pose, dtype=float)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("xyz", pose[3:6]).as_matrix()
    T[:3, 3] = pose[:3]
    return T


def matrix_to_pose6(T: np.ndarray) -> np.ndarray:
    return np.concatenate([T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_euler("xyz")])


def matrix_to_wxyz_position(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    x, y, z, w = Rotation.from_matrix(T[:3, :3]).as_quat()
    return np.array([w, x, y, z]), np.asarray(T[:3, 3], dtype=float)


def wxyz_position_to_matrix(wxyz, position) -> np.ndarray:
    """Inverse of :func:`matrix_to_wxyz_position` (viser's pose format)."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(np.asarray(wxyz, dtype=float), scalar_first=True).as_matrix()
    T[:3, 3] = position
    return T


def pose_error(T_a: np.ndarray, T_b: np.ndarray) -> tuple[float, float]:
    """Position error (m) and rotation angle error (rad) between two poses."""
    dp = float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]))
    dr = float(Rotation.from_matrix(T_a[:3, :3].T @ T_b[:3, :3]).magnitude())
    return dp, dr


class HandModel:
    """Forward kinematics of the planner's Allegro URDF (no meshes)."""

    def __init__(self, urdf: yourdfpy.URDF | None = None):
        self.urdf = urdf if urdf is not None else load_hand_urdf(load_meshes=False)
        names = list(self.urdf.actuated_joint_names)
        self._to_urdf = np.array([names.index(n) for n in JOINT_NAMES])
        self._n = len(names)

    def urdf_cfg(self, q: np.ndarray) -> np.ndarray:
        """Reorder a canonical 16-vector into the URDF's actuated-joint order."""
        cfg = np.zeros(self._n)
        cfg[self._to_urdf] = q
        return cfg

    def tip_transform(self, q: np.ndarray, finger: int) -> np.ndarray:
        self.urdf.update_cfg(self.urdf_cfg(q))
        return np.asarray(self.urdf.get_transform(f"{FINGERS[finger]}_tip", PALM_FRAME))

    def tip_transforms(self, q: np.ndarray) -> np.ndarray:
        """(4, 4, 4) fingertip transforms in the palm frame, indexed by finger."""
        self.urdf.update_cfg(self.urdf_cfg(q))
        return np.stack([self.urdf.get_transform(f"{f}_tip", PALM_FRAME) for f in FINGERS])

    def palm_T_root(self) -> np.ndarray:
        """Pose of the URDF root link (``allegro_mount``) in the palm frame."""
        return np.asarray(self.urdf.get_transform(self.urdf.base_link, PALM_FRAME))

    def object_trajectory(
        self, q_traj: np.ndarray, T_obj0: np.ndarray, rigid_finger: int = THUMB
    ) -> np.ndarray:
        """(N, 4, 4) object poses implied by a joint trajectory (planner's rule)."""
        tips = [self.tip_transform(q, rigid_finger) for q in np.asarray(q_traj)]
        offset = np.linalg.inv(tips[0]) @ T_obj0
        return np.stack([T @ offset for T in tips])

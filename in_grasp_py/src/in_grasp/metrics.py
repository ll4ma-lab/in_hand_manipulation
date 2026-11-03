"""Benchmark error metrics, ported from in_hand_manipulation_data/scripts/error_api.py.

The benchmark (in_grasp_manipulation/scripts/generate_in_grasp.py) scores a
plan by its final object pose against the desired one: ``P_err`` is the
position distance (m) and ``O_err`` the quaternion distance
``min(|q_d + q_r|, |q_d - q_r|) / sqrt(2)``, not an angle. For a rotation by
``theta`` it equals ``sqrt(2) * sin(theta / 4)``, about ``theta / (2 sqrt(2))``
for small angles.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def quat_norm(q_des, q_reach) -> float:
    """``errorAPI.quat_norm``: 4-vectors are quaternions (x, y, z, w); 3-vectors are
    static-XYZ roll, pitch, yaw, converted as ``tf.transformations.quaternion_from_euler``."""
    q_des, q_reach = np.asarray(q_des, dtype=float), np.asarray(q_reach, dtype=float)
    if len(q_des) != 4:
        q_des = Rotation.from_euler("xyz", q_des).as_quat()
    if len(q_reach) != 4:
        q_reach = Rotation.from_euler("xyz", q_reach).as_quat()
    return float(min(np.linalg.norm(q_des + q_reach), np.linalg.norm(q_des - q_reach)) / np.sqrt(2.0))


def pose_err(d_pose, r_pose) -> tuple[float, float]:
    """``errorAPI.pose_err``: position and orientation error between [xyz, quat or rpy] poses."""
    d_pose, r_pose = np.asarray(d_pose, dtype=float), np.asarray(r_pose, dtype=float)
    return float(np.linalg.norm(d_pose[:3] - r_pose[:3])), quat_norm(d_pose[3:], r_pose[3:])


def matrix_pose_err(T_des: np.ndarray, T_reach: np.ndarray) -> tuple[float, float]:
    """:func:`pose_err` for 4x4 transforms."""
    q_des = Rotation.from_matrix(T_des[:3, :3]).as_quat()
    q_reach = Rotation.from_matrix(T_reach[:3, :3]).as_quat()
    return pose_err(np.concatenate([T_des[:3, 3], q_des]), np.concatenate([T_reach[:3, 3], q_reach]))

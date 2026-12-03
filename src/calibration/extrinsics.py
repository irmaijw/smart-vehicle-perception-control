# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Construct and perturb LiDAR-to-camera calibration in explicit bases."""

import numpy as np

from .transforms import (OPTICAL_FROM_CARLA, RH_FROM_LIDAR, carla_rotation,
                         compose, from_carla_pose, inverse, parts, rigid)


def camera_from_lidar(camera_pose: dict, lidar_pose: dict) -> np.ndarray:
    """Derive T_camera_from_lidar from poses in a shared parent frame."""
    return compose(inverse(from_carla_pose(camera_pose)), from_carla_pose(lidar_pose))


def pnp_pose(camera_from_lidar_matrix: np.ndarray) -> np.ndarray:
    """Map right-handed LiDAR (forward, left, up) into right-handed optical."""
    r, t = parts(camera_from_lidar_matrix)
    return rigid(OPTICAL_FROM_CARLA @ r @ RH_FROM_LIDAR.T, OPTICAL_FROM_CARLA @ t)


def perturb(reference: np.ndarray, angles_deg=(0., 0., 0.), translation_m=(0., 0., 0.)) -> np.ndarray:
    """Pre-multiply orientation in camera CARLA axes and add camera-axis offset."""
    r, t = parts(reference)
    delta = np.asarray(translation_m, dtype=float)
    if delta.shape != (3,):
        raise ValueError('Expected three translation offsets')
    return rigid(carla_rotation(*angles_deg) @ r, t + delta)

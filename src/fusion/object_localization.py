# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Sensor, tracking-world, and ego coordinates."""

import numpy as np

from src.calibration.transforms import apply, inverse, parts


def relative_motion(world_xy: np.ndarray, world_velocity: np.ndarray, ego_world: np.ndarray,
                    ego_velocity: np.ndarray, yaw_rate_rad_s: float) -> tuple[np.ndarray, np.ndarray]:
    """Rotate relative motion and include the ego yaw-rate term."""
    position = apply(inverse(ego_world), np.array([[*world_xy, ego_world[2, 3]]]))[0, :2]
    r, _ = parts(ego_world)
    velocity = (r.T @ np.array([*(world_velocity-ego_velocity), 0.]))[:2]
    velocity -= yaw_rate_rad_s * np.array([-position[1], position[0]])
    return position, velocity

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Track state and its structured external record."""

from dataclasses import dataclass

import numpy as np

from src.perception.detection_types import Box
from .kalman_filter import KalmanCV


@dataclass
class Track:
    identifier: int
    class_name: str
    filter: KalmanCV
    first: float
    last: float
    hits: int
    box: Box
    detection_id: int
    last_position: np.ndarray
    raw_velocity: np.ndarray | None = None


@dataclass(frozen=True)
class TrackedObject:
    track_id: int
    class_name: str
    frame: int
    timestamp: float
    box: Box
    detection_id: int | None
    world_xy_m: tuple[float, float]
    world_velocity_mps: tuple[float, float]
    ego_xy_m: tuple[float, float]
    relative_velocity_mps: tuple[float, float]
    raw_relative_velocity_mps: tuple[float, float] | None
    closing_speed_mps: float
    measurement_age_s: float
    track_age_s: float
    state: str
    measurement_valid: bool
    predicted_only: bool
    position_std_m: tuple[float, float]
    velocity_std_mps: tuple[float, float]
    sensor_health: tuple[str, ...]

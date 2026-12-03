# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Structured fusion measurement and explicit camera-only invalidity."""

from dataclasses import dataclass

from src.perception.detection_types import Box


@dataclass(frozen=True)
class FusedObject:
    frame: int
    timestamp: float
    detection_id: int
    class_name: str
    confidence: float
    box: Box
    candidate_count: int
    selected_indices: tuple[int, ...]
    optical_depth_m: float | None
    lidar_range_m: float | None
    ego_xyz_m: tuple[float, float, float] | None
    uncertainty_m: float | None
    spread_m: float | None
    naive_mean_x_m: float | None
    median_x_m: float | None
    reason: str
    calibration_id: str

    @property
    def valid(self) -> bool:
        return self.ego_xyz_m is not None

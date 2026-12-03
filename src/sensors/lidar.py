# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Decode LiDAR points in CARLA sensor-local x/y/z metres plus intensity."""

from typing import Any

import numpy as np

from .measurement import Measurement


def validate_points(points: np.ndarray) -> None:
    if points.dtype != np.float32 or points.ndim != 2 or points.shape[1] != 4 or not np.isfinite(points).all():
        raise ValueError('Expected a finite float32 N × 4 LiDAR array')


def decode(sample: Any) -> Measurement:
    if len(sample.raw_data) % 16:
        raise ValueError('LiDAR buffer length must be a multiple of 16 bytes')
    # CARLA exposes borrowed native storage. Own one copy while its callback
    # sample is alive so the synchronizer and recorder can retain the array.
    points = np.frombuffer(sample.raw_data, dtype='<f4').reshape(-1, 4).copy()
    validate_points(points)
    return Measurement.from_carla(sample, points)

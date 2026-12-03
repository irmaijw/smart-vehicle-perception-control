# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Frame-tagged sensor data and geometry shared by capture and replay."""

from dataclasses import dataclass
from math import isfinite
from typing import Any


def transform_values(transform: Any) -> dict[str, float]:
    """Extract the CARLA transform without retaining the native object."""
    loc, rot = transform.location, transform.rotation
    return dict(x=loc.x, y=loc.y, z=loc.z, pitch=rot.pitch, yaw=rot.yaw, roll=rot.roll)


def vector(value: Any) -> list[float]:
    xyz = [value.x, value.y, value.z]
    if not all(isfinite(item) for item in xyz):
        raise ValueError('Non-finite vector')
    return xyz


@dataclass(frozen=True)
class Measurement:
    frame: int
    timestamp: float
    transform: dict[str, float]
    data: Any

    @classmethod
    def from_carla(cls, sample: Any, data: Any) -> 'Measurement':
        pose = transform_values(sample.transform)
        if sample.frame < 0 or not isfinite(sample.timestamp) or not all(map(isfinite, pose.values())):
            raise ValueError('Invalid sensor frame, timestamp, or transform')
        return cls(sample.frame, sample.timestamp, pose, data)

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Validated fusion and tracker configuration."""

from dataclasses import dataclass, fields
from pathlib import Path

import yaml

from src.simulation.config import finite_number


class Settings:
    @classmethod
    def load(cls, path: Path):
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
        if not isinstance(data, dict) or set(data) != {field.name for field in fields(cls)}:
            raise ValueError(f'Unexpected settings: {path}')
        return cls(**data)


@dataclass(frozen=True)
class FusionConfig(Settings):
    minimum_points: int
    depth_gap_m: float
    minimum_depth_m: float
    inset_fraction: float
    maximum_spread_m: float
    minimum_uncertainty_m: float
    timestamp_tolerance_s: float

    def __post_init__(self):
        if type(self.minimum_points) is not int or not 2 <= self.minimum_points <= 100:
            raise ValueError('minimum_points must be an integer in [2,100]')
        for name in ('depth_gap_m', 'minimum_depth_m', 'maximum_spread_m',
                     'minimum_uncertainty_m', 'timestamp_tolerance_s'):
            value = getattr(self, name)
            if not finite_number(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')
        if not finite_number(self.inset_fraction) or not 0 <= self.inset_fraction < .4:
            raise ValueError('Invalid bounding-box inset')
        if self.timestamp_tolerance_s > .01:
            raise ValueError('Timestamp tolerance exceeds synchronization budget')


@dataclass(frozen=True)
class TrackingConfig(Settings):
    acceleration_noise: float
    initial_velocity_std: float
    mahalanobis_squared_gate: float
    maximum_association_distance_m: float
    confirmation_hits: int
    maximum_missing_s: float

    def __post_init__(self):
        if type(self.confirmation_hits) is not int or not 1 <= self.confirmation_hits <= 20:
            raise ValueError('Invalid confirmation hit count')
        for name in ('acceleration_noise', 'initial_velocity_std', 'mahalanobis_squared_gate',
                     'maximum_association_distance_m', 'maximum_missing_s'):
            value = getattr(self, name)
            if not finite_number(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')

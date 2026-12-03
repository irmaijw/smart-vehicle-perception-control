# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Validate virtual sensor mounts, rates, and capture budgets."""

from dataclasses import dataclass
from math import isclose
from pathlib import Path

import yaml

from src.simulation.config import finite_number

POSE = ('x', 'y', 'z', 'pitch', 'yaw', 'roll')
PERIODIC = ('rgb', 'lidar', 'gnss', 'imu')
BLUEPRINTS = dict(zip((*PERIODIC, 'collision'), (
    'sensor.camera.rgb', 'sensor.lidar.ray_cast', 'sensor.other.gnss',
    'sensor.other.imu', 'sensor.other.collision',
)))
LIMITS = {
    'rgb': {'image_size_x': (1, 1920, int), 'image_size_y': (1, 1080, int), 'fov': (1, 179, float)},
    'lidar': {'channels': (1, 128, int), 'range': (1, 200, float),
              'points_per_second': (1, 400_000, int), 'rotation_frequency': (0.1, 30, float)},
    'gnss': {}, 'imu': {}, 'collision': {},
}


@dataclass(frozen=True)
class SensorSpec:
    blueprint: str
    attributes: dict
    transform: dict


@dataclass(frozen=True)
class SensorConfig:
    warmup_frames: int
    evaluated_frames: int
    pipeline_frames: int
    buffer_frames: int
    timeout_seconds: float
    timestamp_tolerance_seconds: float
    max_recording_mib: int
    sensors: dict[str, SensorSpec]

    @classmethod
    def load(cls, path: Path, step: float) -> 'SensorConfig':
        """Read YAML and check that periodic channels can produce one sample per tick."""
        with path.open(encoding='utf-8') as stream:
            return cls.from_mapping(yaml.safe_load(stream), step)

    @classmethod
    def from_mapping(cls, config: dict, step: float) -> 'SensorConfig':
        limits = {
            'warmup_frames': (0, 100), 'evaluated_frames': (1, 1000),
            'pipeline_frames': (1, 16), 'buffer_frames': (4, 48), 'max_recording_mib': (1, 500),
        }
        floats = {'timeout_seconds': (0.01, 10), 'timestamp_tolerance_seconds': (1e-9, 0.001)}
        if not isinstance(config, dict) or set(config) != {*limits, *floats, 'sensors'}:
            raise ValueError('Invalid top-level sensor configuration keys')
        for key, (low, high) in limits.items():
            if type(config[key]) is not int or not low <= config[key] <= high:
                raise ValueError(f'{key} out of range')
        for key, (low, high) in floats.items():
            if not finite_number(config[key]) or not low <= config[key] <= high:
                raise ValueError(f'{key} out of range')
        if config['buffer_frames'] <= config['pipeline_frames'] + 2:
            raise ValueError('buffer_frames must allow pending frames and callback lead')
        entries = config['sensors']
        if not isinstance(entries, dict) or set(entries) != set(BLUEPRINTS):
            raise ValueError('Expected exactly RGB, LiDAR, GNSS, IMU and collision sensor specs')
        specs = {}
        for name, blueprint in BLUEPRINTS.items():
            entry = entries[name]
            if not isinstance(entry, dict) or set(entry) != {'blueprint', 'attributes', 'transform'}:
                raise ValueError(f'Invalid {name} sensor fields')
            attributes, pose = entry['attributes'], entry['transform']
            schema = dict(LIMITS[name])
            if name in PERIODIC:
                schema['sensor_tick'] = (0.001, 1, float)
            if entry['blueprint'] != blueprint or not isinstance(attributes, dict) or set(attributes) != set(schema):
                raise ValueError(f'Invalid {name} blueprint or attributes')
            for key, (low, high, kind) in schema.items():
                value = attributes[key]
                if (not finite_number(value) or not low <= value <= high
                        or (kind is int and type(value) is not int)):
                    raise ValueError(f'Invalid {name}.{key}')
            if name in PERIODIC and not isclose(attributes['sensor_tick'], step, rel_tol=0, abs_tol=1e-9):
                raise ValueError(f'{name}.sensor_tick must match the simulation timestep')
            if not isinstance(pose, dict) or set(pose) != set(POSE):
                raise ValueError(f'Invalid {name} transform fields')
            for key, value in pose.items():
                if not finite_number(value) or abs(value) > (10 if key in POSE[:3] else 360):
                    raise ValueError(f'Invalid {name} transform {key}')
            specs[name] = SensorSpec(blueprint, dict(attributes), dict(pose))
        return cls(**{**config, 'sensors': specs})

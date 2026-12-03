# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Small explicitly synthetic fixtures for offline Phase 2 unit tests."""

from copy import deepcopy
from pathlib import Path
from shutil import rmtree
from uuid import uuid4

import numpy as np
import pytest
import yaml

from src.sensors.config import POSE, SensorConfig
from src.sensors.measurement import Measurement
from src.sensors.recorder import Recorder
from src.sensors.synchronizer import Packet

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def sensor_mapping():
    return yaml.safe_load((ROOT / 'configs/sensors.yaml').read_text(encoding='utf-8'))


@pytest.fixture
def small_sensor_config(sensor_mapping):
    attributes = sensor_mapping['sensors']['rgb']['attributes']
    attributes.update(image_size_x=2, image_size_y=1)
    sensor_mapping['max_recording_mib'] = 1
    return SensorConfig.from_mapping(sensor_mapping, 0.1)


@pytest.fixture
def synthetic_packet():
    def create(frame=10, timestamp=1.0):
        pose = dict.fromkeys(POSE, 0.0)
        data = {
            'rgb': np.array([[[200, 33, 9], [7, 20, 240]]], dtype=np.uint8),
            'lidar': np.array([[2, 3, 4, 0.5]], dtype=np.float32),
            'gnss': {'latitude': 20.0, 'longitude': 121.0, 'altitude': 3.0},
            'imu': {'accelerometer': [0, 0, 9.81], 'gyroscope': [0, 0, 0], 'compass': 0.25},
        }
        return Packet(frame, timestamp, {
            name: Measurement(frame, timestamp, dict(pose), value) for name, value in data.items()
        })
    return create


@pytest.fixture
def synthetic_recorder(small_sensor_config):
    applied = {
        name: {'blueprint': spec.blueprint, 'relative_transform': deepcopy(spec.transform),
               'attributes': {key: str(value) for key, value in spec.attributes.items()}}
        for name, spec in small_sensor_config.sensors.items()
    }
    root = ROOT / '.pytest_cache' / f'synthetic_{uuid4().hex}'
    try:
        yield Recorder(root, small_sensor_config, 0.1, applied, {'synthetic_fixture': True})
    finally:
        if root.exists() and root.resolve().is_relative_to(ROOT):
            rmtree(root)

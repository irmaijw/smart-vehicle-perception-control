# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Verify density overrides and the non-mutating diagnostic funnel."""

from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

from scripts.fusion_optimization import configuration, eligible_for_selection
from src.calibration.intrinsics import Intrinsics
from src.fusion.association import fuse
from src.fusion.config import FusionConfig
from src.perception.detection_types import Detection
from src.sensors.config import SensorConfig
from src.sensors.measurement import Measurement
from src.simulation.config import SimulationConfig


def test_density_and_lag_are_isolated_from_baseline():
    sim = SimulationConfig.load(Path('configs/simulation.yaml'))
    sensors = SensorConfig.load(Path('configs/sensors.yaml'), sim.fixed_delta_seconds)
    _, candidate = configuration((sim, sensors), 'D', 2)
    assert candidate.sensors['lidar'].attributes['points_per_second'] == 400_000
    assert candidate.sensors['lidar'].attributes['channels'] == 64
    assert candidate.pipeline_frames == 2
    assert sensors.sensors['lidar'].attributes['points_per_second'] == 32_000
    assert candidate.sensors['lidar'].transform == sensors.sensors['lidar'].transform
    assert candidate.sensors['rgb'] == sensors.sensors['rgb']
    settings = asdict(candidate)
    settings['sensors']['lidar']['attributes']['points_per_second'] = 400_001
    with pytest.raises(ValueError):
        SensorConfig.from_mapping(settings, sim.fixed_delta_seconds)


def test_audit_tracks_exclusive_ownership_without_changing_fusion():
    config = FusionConfig.load(Path('configs/fusion.yaml'))
    camera = Intrinsics(100, 80, 90)
    pose = dict.fromkeys(('x', 'y', 'z', 'pitch', 'yaw', 'roll'), 0.)
    rgb = Measurement(1, .1, pose, np.zeros((80, 100, 3), np.uint8))
    lidar = Measurement(1, .1, pose, np.array([[10., 0., .8, .5], [10.1, .1, .8, .5], [9.9, -.1, .8, .5]]))
    high = Detection(1, .1, 0, 2, 'car', .9, 20, 20, 80, 60, 'cuda:0', 1)
    low = Detection(1, .1, 1, 2, 'car', .6, 20, 20, 80, 60, 'cuda:0', 1)
    audit = {}
    args = ([low, high], rgb, lidar, camera, np.eye(4), np.eye(4), config)
    baseline, _ = fuse(*args)
    traced, _ = fuse(*args, audit=audit)
    assert baseline == traced
    assert audit[0]['selected'] == 3 and audit[1]['inset_box'] == 3 and audit[1]['after_ownership'] == 0


def test_selection_requires_all_three_original_gates():
    assert not eligible_for_selection({'checks': {'distance': True, 'velocity': True, 'valid_rate': False}})
    assert eligible_for_selection({'checks': {'distance': True, 'velocity': True, 'valid_rate': True}})

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Validate configuration and actuator bounds without connecting to CARLA."""

from dataclasses import replace
from io import StringIO
from pathlib import Path

import pytest

from src.simulation.config import SimulationConfig
from src.simulation.vehicle_manager import Actuators

CONFIG = Path(__file__).resolve().parents[1] / 'configs' / 'simulation.yaml'


def test_valid_config():
    config = SimulationConfig.load(CONFIG)
    assert (config.host, config.port, config.map_name) == ('localhost', 2000, 'Town01')
    assert config.synchronous_mode and config.fixed_delta_seconds == 0.1


@pytest.mark.parametrize('contents', ['[]', '{}', 'host: localhost', 'broken: ['])
def test_invalid_or_incomplete_yaml(monkeypatch, contents):
    import yaml
    monkeypatch.setattr(Path, 'open', lambda *_args, **_kwargs: StringIO(contents))
    with pytest.raises((ValueError, yaml.YAMLError)):
        SimulationConfig.load(CONFIG)


@pytest.mark.parametrize(('key', 'value'), [
    ('port', 0), ('port', 65536), ('port', True), ('port', '2000'),
    ('fixed_delta_seconds', 0), ('fixed_delta_seconds', 0.11),
    ('fixed_delta_seconds', float('nan')), ('timeout', -1), ('timeout', float('inf')),
    ('timeout', True), ('seed', -1), ('synchronous_mode', False), ('max_ticks', 65),
    ('output_csv', '../escape.csv'), ('vehicle_blueprint', 'walker.pedestrian.0001'),
])
def test_invalid_values(key, value):
    with pytest.raises(ValueError, match=key):
        replace(SimulationConfig.load(CONFIG), **{key: value})


@pytest.mark.parametrize('command', [Actuators(), Actuators(1, 0.5, -1), Actuators(0, 1, 1)])
def test_valid_actuators(command):
    assert 0 <= command.throttle <= 1
    assert 0 <= command.brake <= 1
    assert -1 <= command.steering <= 1


@pytest.mark.parametrize(('key', 'value'), [
    ('throttle', -0.01), ('throttle', 1.01), ('throttle', True),
    ('brake', -0.01), ('brake', 1.01), ('brake', float('nan')),
    ('steering', -1.01), ('steering', 1.01), ('steering', '0'),
])
def test_invalid_actuators(key, value):
    with pytest.raises(ValueError, match=key):
        Actuators(**{key: value})

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Configuration and mock attachment cleanup checks."""

from types import SimpleNamespace

import pytest

from src.sensors.config import SensorConfig
from src.sensors.sensor_manager import SensorManager
from src.sensors.synchronizer import Synchronizer


def test_sensor_baseline(sensor_mapping):
    config = SensorConfig.from_mapping(sensor_mapping, 0.1)
    assert config.sensors['rgb'].attributes['image_size_x'] == 640
    assert config.sensors['lidar'].attributes['points_per_second'] == 32000
    assert config.evaluated_frames == 100


@pytest.mark.parametrize(('field', 'value'), [
    ('buffer_frames', 7), ('pipeline_frames', 0), ('evaluated_frames', True),
    ('timeout_seconds', float('inf')), ('timestamp_tolerance_seconds', 1),
    ('max_recording_mib', 501), ('warmup_frames', -1), ('sensors', {}),
])
def test_bad_top_level(sensor_mapping, field, value):
    sensor_mapping[field] = value
    with pytest.raises(ValueError):
        SensorConfig.from_mapping(sensor_mapping, 0.1)


@pytest.mark.parametrize(('name', 'group', 'key', 'value'), [
    ('rgb', 'attributes', 'image_size_y', 2.2), ('rgb', 'attributes', 'fov', 180),
    ('gnss', 'attributes', 'sensor_tick', 0.2), ('imu', 'transform', 'yaw', float('nan')),
    ('lidar', 'attributes', 'range', 0), ('collision', 'attributes', 'sensor_tick', 0.1),
])
def test_bad_sensor(sensor_mapping, name, group, key, value):
    sensor_mapping['sensors'][name][group][key] = value
    with pytest.raises(ValueError):
        SensorConfig.from_mapping(sensor_mapping, 0.1)


def test_partial_attachment_cleanup(small_sensor_config):
    calls = []

    class Actor:
        id = 42
        type_id = 'sensor.other.collision'
        attributes = {}
        is_listening = False

        def listen(self, callback):
            self.is_listening = True

        def stop(self):
            self.is_listening = False
            calls.append('stop')

        def destroy(self):
            calls.append('destroy')
            return True

    def spawn(blueprint, *args, **kwargs):
        if blueprint == 'sensor.other.collision':
            return Actor()
        raise RuntimeError('injected spawn failure')

    def tick(world):
        calls.append('verify')
        return SimpleNamespace(find=lambda _: None)

    blueprint = SimpleNamespace(has_attribute=lambda _: True,
                                get_attribute=lambda _: SimpleNamespace(is_modifiable=True),
                                set_attribute=lambda *_: None)
    world = SimpleNamespace(
        get_blueprint_library=lambda: SimpleNamespace(
            find=lambda name: name if name == 'sensor.other.collision' else blueprint),
        spawn_actor=spawn,
    )
    manager = SensorManager(world, small_sensor_config, Synchronizer(('gnss',), 5, 1),
                            SimpleNamespace(tick=tick))
    with pytest.raises(RuntimeError, match='injected spawn failure'):
        with manager.attach(object(), ('collision', 'gnss')):
            pytest.fail('partial initialization must not enter capture')
    assert calls == ['stop', 'destroy', 'verify']
    assert manager.cleanup['collision']['actor_absent']

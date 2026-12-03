# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Synthetic CARLA-like payload tests; no server required."""

from types import SimpleNamespace as NS

import numpy as np
import pytest

from src.sensors import camera, collision, gnss, imu, lidar


def sample(**values):
    return NS(frame=8, timestamp=0.8,
              transform=NS(location=NS(x=1, y=2, z=3), rotation=NS(pitch=0, yaw=0, roll=0)),
              **values)


def test_bgra_to_rgb():
    result = camera.decode(sample(width=1, height=1, raw_data=bytes([5, 20, 240, 255])), 1, 1)
    assert result.data.dtype == np.uint8 and result.data.tolist() == [[[240, 20, 5]]]
    assert result.frame == 8 and result.transform['z'] == 3


@pytest.mark.parametrize(('width', 'raw'), [(2, bytes(4)), (1, bytes(3))])
def test_bad_bgra(width, raw):
    with pytest.raises(ValueError):
        camera.decode(sample(width=width, height=1, raw_data=raw), 1, 1)


def test_lidar_layout():
    points = np.array([[1, 2, 3, 0.25]], dtype='<f4')
    raw = bytearray(points.tobytes())
    result = lidar.decode(sample(raw_data=memoryview(raw)))
    raw[:] = bytes(len(raw))
    assert result.data.dtype == np.float32 and np.array_equal(result.data, points)
    assert result.data.flags.owndata


@pytest.mark.parametrize('raw', [bytes(15), np.array([0, 2, np.nan, 1], dtype='<f4').tobytes()])
def test_bad_lidar(raw):
    with pytest.raises(ValueError):
        lidar.decode(sample(raw_data=raw))


def test_geodetic_and_inertial_decoding():
    assert gnss.decode(sample(latitude=23, longitude=121, altitude=12)).data['longitude'] == 121
    xyz = NS(x=0, y=0, z=9.81)
    assert imu.decode(sample(accelerometer=xyz, gyroscope=xyz, compass=1.5)).data['accelerometer'][2] == 9.81
    with pytest.raises(ValueError):
        gnss.decode(sample(latitude=100, longitude=121, altitude=12))
    with pytest.raises(ValueError):
        imu.decode(sample(accelerometer=xyz, gyroscope=xyz, compass=float('inf')))


def test_collision_impulse_and_actor_tags():
    event = collision.decode(sample(actor=NS(id=4, type_id='vehicle.audi.tt'),
                                    other_actor=NS(id=9, type_id='static.wall'),
                                    normal_impulse=NS(x=1, y=2, z=3)))
    assert event.frame == 8 and event.data['other_actor_id'] == 9
    assert event.data['normal_impulse'] == [1, 2, 3]

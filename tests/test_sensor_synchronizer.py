# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Exact-frame join, callback ordering, expiry and bounded buffering."""

from dataclasses import replace
from time import monotonic

from src.sensors.synchronizer import Synchronizer


def test_out_of_order_exact_and_duplicate(synthetic_packet):
    sync = Synchronizer(('rgb', 'lidar'), 4, 10)
    a, b = synthetic_packet(), synthetic_packet(11, 1.1)
    sync.push('rgb', b.measurements['rgb'])
    sync.push('rgb', a.measurements['rgb'])
    sync.push('rgb', replace(a.measurements['rgb'], timestamp=8.0))
    sync.push('lidar', a.measurements['lidar'])
    result = sync.collect(10, 1.0, monotonic(), 0, 1e-4)
    assert result.valid and set(m.frame for m in result.measurements.values()) == {10}
    assert sync.summary()['out_of_order'] == sync.summary()['duplicates'] == 1
    assert sync.collect(11, 1.1, monotonic(), 0, 1e-4).missing == ('lidar',)


def test_timeout_stale_and_overflow(synthetic_packet):
    sync = Synchronizer(('rgb', 'lidar'), 2, 10)
    sync.push('rgb', synthetic_packet(12, 1.2).measurements['rgb'])
    sync.push('rgb', synthetic_packet().measurements['rgb'])
    sync.push('rgb', synthetic_packet(11, 1.1).measurements['rgb'])
    start = monotonic()
    packet = sync.collect(10, 1.0, start, 0.025, 1e-4)
    assert 0.02 <= monotonic() - start < 1.0
    assert not packet.valid and packet.missing == ('lidar',)
    sync.push('lidar', synthetic_packet().measurements['lidar'])
    stats = sync.summary()
    assert stats['timeouts'] == stats['overflow'] == stats['stale'] == 1
    assert stats['max_occupancy_frames'] == 2 and stats['discarded'] == 2


def test_invalid_timing_and_sparse_collision(synthetic_packet):
    sync = Synchronizer(('lidar',), 3, 10)
    packet = synthetic_packet()
    sync.push('collision', packet.measurements['lidar'])
    sync.push('lidar', replace(packet.measurements['lidar'], timestamp=1.01))
    result = sync.collect(10, 1.0, monotonic(), 0, 1e-4)
    assert not result.valid and result.invalid == ('lidar',)
    assert len(sync.events) == 1

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Deterministic replay and explicit corrupt/missing asset handling."""

import json

import numpy as np
import pytest

from src.sensors.replay import Replay


def test_replay_order_and_rgb_round_trip(synthetic_recorder, synthetic_packet):
    writer = synthetic_recorder
    for frame, timestamp in ((10, 1.0), (11, 1.1)):
        writer.record(synthetic_packet(frame, timestamp))
    writer.finish([], {})
    replay = Replay(writer.path)
    packets = list(replay.packets())
    assert [p.frame for p in packets] == [10, 11] and all(p.valid for p in packets)
    assert np.array_equal(packets[0].measurements['rgb'].data, synthetic_packet().measurements['rgb'].data)
    assert not replay.errors and not list(replay.collision_events())


@pytest.mark.parametrize('corruption', ['missing_png', 'corrupt_npy', 'wrong_timestamp', 'wrong_frame'])
def test_damaged_replay_reports_invalid(synthetic_recorder, synthetic_packet, corruption):
    writer = synthetic_recorder
    writer.record(synthetic_packet())
    writer.finish([], {})
    path = writer.path
    if corruption == 'missing_png':
        (path / 'rgb/10.png').unlink()
    elif corruption == 'corrupt_npy':
        (path / 'lidar/10.npy').write_bytes(b'bad data')
    else:
        manifest = path / 'frames.jsonl'
        row = json.loads(manifest.read_text())
        row['sensors']['gnss']['timestamp' if corruption == 'wrong_timestamp' else 'frame'] = 77
        manifest.write_text(json.dumps(row) + '\n')
    replay = Replay(path)
    packet, = replay.packets()
    assert not packet.valid and replay.errors

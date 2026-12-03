# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Portable metadata, lossless channel order and hard recording cap."""

import json

import cv2
import pytest

from src.sensors.recorder import RecordingLimit, metadata_config


def test_recording_payload_and_metadata(synthetic_recorder, synthetic_packet):
    writer = synthetic_recorder
    writer.record(synthetic_packet())
    writer.finish([], {})
    manifest = json.loads((writer.path / 'frames.jsonl').read_text())
    rgb = cv2.imread(str(writer.path / manifest['sensors']['rgb']['path']))
    assert rgb[0, 0].tolist() == [9, 33, 200]
    assert writer.used == sum(path.stat().st_size for path in writer.path.rglob('*') if path.is_file())
    metadata = json.loads((writer.path / 'metadata.json').read_text())
    assert metadata_config(metadata).sensors['rgb'].blueprint == 'sensor.camera.rgb'
    metadata['applied']['rgb']['attributes']['fov'] = '100'
    with pytest.raises(ValueError):
        metadata_config(metadata)


def test_size_limit_does_not_commit_partial_frame(synthetic_recorder, synthetic_packet):
    writer = synthetic_recorder
    writer.limit = writer.used + 10
    with pytest.raises(RecordingLimit):
        writer.record(synthetic_packet())
    assert writer.frames == 0 and not list((writer.path / 'rgb').iterdir())

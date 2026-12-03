# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Write portable, size-bounded sensor recordings."""

from dataclasses import asdict
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
from uuid import uuid4

import cv2
import numpy as np
import yaml

from .config import POSE, PERIODIC, SensorConfig
from .synchronizer import Measurement, Packet

SCHEMA = 1
TRAILER_RESERVE = 128 * 1024


class RecordingLimit(RuntimeError):
    """The next frame would exceed the recording budget."""


def json_bytes(value: object) -> bytes:
    return (json.dumps(value, sort_keys=True, allow_nan=False) + '\n').encode('utf-8')


def metadata_config(metadata: dict) -> SensorConfig:
    """Verify metadata and reconstruct the sensor schema for replay."""
    if not isinstance(metadata, dict) or metadata.get('schema_version') != SCHEMA:
        raise ValueError('Unsupported recording schema')
    config = SensorConfig.from_mapping(metadata.get('config'), metadata.get('fixed_delta_seconds'))
    applied = metadata.get('applied')
    if not isinstance(applied, dict) or set(applied) != {*PERIODIC, 'collision'}:
        raise ValueError('Incomplete applied sensor metadata')
    for name, spec in config.sensors.items():
        actual = applied[name]
        if actual['blueprint'] != spec.blueprint or set(actual['relative_transform']) != set(POSE):
            raise ValueError(f'Invalid applied metadata for {name}')
        for key, value in spec.attributes.items():
            if abs(float(actual['attributes'][key]) - value) > 1e-6:
                raise ValueError(f'Applied attribute mismatch for {name}.{key}')
        for key, value in spec.transform.items():
            if abs(float(actual['relative_transform'][key]) - value) > 1e-5:
                raise ValueError(f'Applied transform mismatch for {name}.{key}')
    return config


class Recorder:
    """Persist each packet's payload once and append a manifest row after it lands."""

    def __init__(self, root: Path, config: SensorConfig, step: float, applied: dict, context: dict) -> None:
        metadata = dict(schema_version=SCHEMA, fixed_delta_seconds=step, config=asdict(config),
                        applied=applied, context=context)
        metadata_config(metadata)
        root.mkdir(parents=True, exist_ok=True)
        self.path = root / f'run_{uuid4().hex}'
        self.path.mkdir()
        self.limit = config.max_recording_mib * 1024**2
        self.used = 0
        self.last_frame: int | None = None
        self.frames = 0
        self._write('metadata.json', json_bytes(metadata))
        self._write('sensors.yaml', yaml.safe_dump(asdict(config), sort_keys=False).encode())
        self._write('frames.jsonl', b'')
        for name in ('rgb', 'lidar'):
            (self.path / name).mkdir()

    def _write(self, relative: str, data: bytes, mode: str = 'wb') -> None:
        if self.used + len(data) > self.limit:
            raise RecordingLimit('Recording size limit reached')
        with (self.path / relative).open(mode) as stream:
            stream.write(data)
        self.used += len(data)

    def record(self, packet: Packet) -> None:
        if self.last_frame is not None and packet.frame != self.last_frame + 1:
            raise ValueError('Recording frames must be consecutive')
        row = dict(frame=packet.frame, timestamp=packet.timestamp, valid=packet.valid,
                   missing=packet.missing, invalid=packet.invalid, sensors={})
        files = {}
        for name, sensor in packet.measurements.items():
            if name not in PERIODIC or sensor.frame != packet.frame:
                raise ValueError('Recording packet contains mismatched sensor frame')
            sample = dict(frame=sensor.frame, timestamp=sensor.timestamp, transform=sensor.transform)
            if name == 'rgb':
                ok, png = cv2.imencode('.png', cv2.cvtColor(sensor.data, cv2.COLOR_RGB2BGR),
                                       [cv2.IMWRITE_PNG_COMPRESSION, 1])
                if not ok:
                    raise OSError('Could not encode RGB PNG')
                files[f'rgb/{packet.frame}.png'] = png.tobytes()
                sample['path'] = f'rgb/{packet.frame}.png'
            elif name == 'lidar':
                buffer = BytesIO()
                np.save(buffer, sensor.data, allow_pickle=False)
                sample['path'] = f'lidar/{packet.frame}.npy'
                files[sample['path']] = buffer.getvalue()
            else:
                sample['data'] = sensor.data
            if 'path' in sample:
                sample['sha256'] = sha256(files[sample['path']]).hexdigest()
            row['sensors'][name] = sample
        manifest = json_bytes(row)
        if self.used + TRAILER_RESERVE + len(manifest) + sum(map(len, files.values())) > self.limit:
            raise RecordingLimit('Recording size limit would be exceeded by the next frame')
        for relative, data in files.items():
            self._write(relative, data)
        self._write('frames.jsonl', manifest, 'ab')
        self.last_frame = packet.frame
        self.frames += 1

    def finish(self, events: list[Measurement], stats: dict) -> None:
        """Write sparse events and final synchronization evidence."""
        self._write('collision.jsonl', b''.join(json_bytes(asdict(event)) for event in events))
        self._write('synchronization.json', json_bytes(stats))

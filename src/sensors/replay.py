# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Replay validated sensor recordings without importing CARLA."""

from hashlib import sha256
from io import BytesIO
import json
from math import pi
from pathlib import Path
from typing import Iterator

import cv2
import numpy as np

from src.simulation.config import finite_number
from .config import POSE, PERIODIC
from .lidar import validate_points
from .measurement import Measurement
from .recorder import metadata_config
from .synchronizer import Packet


def pose_valid(pose: dict) -> bool:
    return isinstance(pose, dict) and set(pose) == set(POSE) and all(map(finite_number, pose.values()))


def scalar_data_valid(name: str, data: dict) -> bool:
    if name == 'gnss':
        return (set(data) == {'latitude', 'longitude', 'altitude'}
                and all(map(finite_number, data.values()))
                and -90 <= data['latitude'] <= 90 and -180 <= data['longitude'] <= 180)
    return (set(data) == {'accelerometer', 'gyroscope', 'compass'}
            and all(isinstance(data[key], list) and len(data[key]) == 3 and all(map(finite_number, data[key]))
                    for key in ('accelerometer', 'gyroscope'))
            and finite_number(data['compass']) and 0 <= data['compass'] <= 2 * pi + 1e-6)


class Replay:
    """Iterate the manifest in acquisition order and expose corruption per frame."""

    def __init__(self, recording: Path) -> None:
        self.path = recording.resolve(strict=True)
        self.metadata = json.loads((self.path / 'metadata.json').read_text(encoding='utf-8'))
        self.config = metadata_config(self.metadata)
        self.errors: list[str] = []

    def _read_sample(self, name: str, frame: int, timestamp: float, sample: dict) -> Measurement:
        if (type(sample['frame']) is not int or sample['frame'] != frame
                or not finite_number(sample['timestamp']) or not pose_valid(sample['transform'])
                or abs(sample['timestamp'] - timestamp) > self.config.timestamp_tolerance_seconds):
            raise ValueError('Mismatched frame, timestamp or transform')
        if name in ('gnss', 'imu'):
            data = sample['data']
            if not isinstance(data, dict) or not scalar_data_valid(name, data):
                raise ValueError('Invalid scalar measurement')
        else:
            suffix = '.png' if name == 'rgb' else '.npy'
            relative = f'{name}/{frame}{suffix}'
            path = (self.path / relative).resolve(strict=True)
            if sample['path'] != relative or not path.is_relative_to(self.path):
                raise ValueError('Invalid sensor payload path')
            if path.stat().st_size > 16 * 1024**2:
                raise ValueError('Oversized sensor payload')
            content = path.read_bytes()
            if sha256(content).hexdigest() != sample['sha256']:
                raise ValueError('Payload checksum mismatch')
            if name == 'rgb':
                attr = self.config.sensors['rgb'].attributes
                expected = (attr['image_size_y'], attr['image_size_x'], 3)
                if (content[:8] != b'\x89PNG\r\n\x1a\n' or content[12:16] != b'IHDR'
                        or int.from_bytes(content[16:20], 'big') != expected[1]
                        or int.from_bytes(content[20:24], 'big') != expected[0]):
                    raise ValueError('Unexpected PNG header or dimensions')
                bgr = cv2.imdecode(np.frombuffer(content, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
                if bgr is None or bgr.shape != expected or bgr.dtype != np.uint8:
                    raise ValueError('Invalid RGB image')
                data = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            else:
                data = np.load(BytesIO(content), allow_pickle=False)
                validate_points(data)
        return Measurement(frame, sample['timestamp'], sample['transform'], data)

    def packets(self) -> Iterator[Packet]:
        """Emit explicit invalid packets for damaged rows or referenced payloads."""
        self.errors.clear()
        previous = None
        with (self.path / 'frames.jsonl').open(encoding='utf-8') as stream:
            for line_number, line in enumerate(stream, 1):
                try:
                    row = json.loads(line)
                    frame, timestamp = row['frame'], row['timestamp']
                    if type(frame) is not int or frame < 0 or not finite_number(timestamp):
                        raise ValueError('Invalid frame or timestamp')
                    missing, invalid = set(row['missing']), set(row['invalid'])
                    names = set(row['sensors'])
                    if (names | missing | invalid != set(PERIODIC) or names & missing or names & invalid
                            or missing & invalid or row['valid'] is not (not missing and not invalid)):
                        raise ValueError('Inconsistent manifest channel status')
                except (ValueError, KeyError, TypeError) as exc:
                    self.errors.append(f'Manifest line {line_number}: {exc}')
                    yield Packet(-1, 0.0, {}, PERIODIC, ('manifest',))
                    continue
                if previous is not None:
                    step = self.metadata['fixed_delta_seconds']
                    if frame != previous[0] + 1 or abs(timestamp - previous[1] - step) > self.config.timestamp_tolerance_seconds:
                        self.errors.append(f'Frame {frame}: invalid ordering or timestamp increment')
                        invalid.add('manifest')
                previous = frame, timestamp
                measurements = {}
                for name, sample in row['sensors'].items():
                    try:
                        measurements[name] = self._read_sample(name, frame, timestamp, sample)
                    except (OSError, ValueError, KeyError, TypeError, EOFError, cv2.error) as exc:
                        self.errors.append(f'Frame {frame} {name}: {exc}')
                        invalid.add(name)
                yield Packet(frame, timestamp, measurements, tuple(sorted(missing)), tuple(sorted(invalid)))

    def collision_events(self) -> Iterator[Measurement]:
        """Read sparse collision records with original frame tags."""
        with (self.path / 'collision.jsonl').open(encoding='utf-8') as stream:
            for line in stream:
                event = Measurement(**json.loads(line))
                impulse = event.data['normal_impulse']
                if (type(event.frame) is not int or event.frame < 0 or not finite_number(event.timestamp)
                        or not pose_valid(event.transform) or len(impulse) != 3
                        or not all(map(finite_number, impulse))):
                    raise ValueError('Invalid collision event')
                yield event

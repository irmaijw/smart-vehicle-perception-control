# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Validate a recording offline and optionally export representative views."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from src.sensors.replay import Replay


def export_views(packet, directory: Path) -> list[str]:
    """Export true RGB and a sensor-local LiDAR bird's-eye view."""
    directory.mkdir(parents=True, exist_ok=True)
    rgb_path = directory / 'phase_2_rgb.png'
    lidar_path = directory / 'phase_2_lidar.png'
    rgb = cv2.cvtColor(packet.measurements['rgb'].data, cv2.COLOR_RGB2BGR)
    points = packet.measurements['lidar'].data
    image = np.full((600, 600, 3), 24, dtype=np.uint8)
    scale = 5
    centre = 300
    for delta in range(-50, 51, 10):
        position = centre + delta * scale
        cv2.line(image, (position, 50), (position, 550), (60, 60, 60), 1)
        cv2.line(image, (50, position), (550, position), (60, 60, 60), 1)
    columns = np.rint(centre + points[:, 1] * scale).astype(int)
    rows = np.rint(centre - points[:, 0] * scale).astype(int)
    inside = (rows >= 50) & (rows <= 550) & (columns >= 50) & (columns <= 550)
    image[rows[inside], columns[inside]] = (220, 200, 70)
    cv2.circle(image, (centre, centre), 4, (60, 120, 255), -1)
    for label, origin in (
        (f'LiDAR top view | frame {packet.frame}', (20, 30)),
        ('Forward +X up / right +Y right | 10 m grid', (20, 578)),
    ):
        cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1, cv2.LINE_AA)
    if not cv2.imwrite(str(rgb_path), rgb) or not cv2.imwrite(str(lidar_path), image):
        raise OSError('Could not save representative views')
    return [str(rgb_path), str(lidar_path)]


def validate_recording(recording: Path, views: Path | None = None) -> dict:
    replay = Replay(recording)
    result = dict(frames=0, complete=0, incomplete=0, collision_events=0, files=[], representative_frame=None)
    for packet in replay.packets():
        result['frames'] += 1
        if packet.valid:
            result['complete'] += 1
            if views is not None and not result['files']:
                result['files'] = export_views(packet, views)
                result['representative_frame'] = packet.frame
        else:
            result['incomplete'] += 1
    result['collision_events'] = sum(1 for _ in replay.collision_events())
    result['errors'] = replay.errors
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--views', type=Path)
    args = parser.parse_args()
    try:
        result = validate_recording(args.recording, args.views)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f'Replay failed: {exc}\n')
    print(json.dumps(result, indent=2))
    return int(bool(result['errors'] or not result['frames']))


if __name__ == '__main__':
    raise SystemExit(main())

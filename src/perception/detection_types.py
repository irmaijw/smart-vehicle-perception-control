# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Frame-local detection types and output sanitation."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

Box = tuple[float, float, float, float]


@dataclass(frozen=True)
class Detection:
    frame: int
    timestamp: float
    detection_id: int
    class_id: int
    class_name: str
    confidence: float
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    device: str
    inference_ms: float

    @property
    def box(self) -> Box:
        return self.x_min, self.y_min, self.x_max, self.y_max


def class_ids(names: dict, requested: list[str]) -> tuple[int, ...]:
    inverted = {name: int(key) for key, name in names.items()}
    if any(name not in inverted for name in requested):
        raise ValueError('Requested class missing from model metadata')
    return tuple(inverted[name] for name in requested)


def parse_rows(rows: np.ndarray, frame: int, timestamp: float, width: int, height: int,
               names: dict, ids: tuple, device: str, latency: float) -> tuple[list[Detection], int]:
    """Parse original-image xyxy, clip to the half-open image and count rejected rows."""
    if rows.ndim != 2 or rows.shape[1] != 6 or type(frame) is not int or frame < 0 or not isfinite(timestamp):
        raise ValueError('Unexpected detection matrix or frame tag')
    detections = []
    rejected = 0
    for x1, y1, x2, y2, score, cls in rows:
        if (not all(map(isfinite, (x1, y1, x2, y2, score, cls))) or cls != int(cls)
                or cls not in ids or not 0 <= score <= 1):
            rejected += 1
            continue
        x1, x2 = np.clip([x1, x2], 0, width).tolist()
        y1, y2 = np.clip([y1, y2], 0, height).tolist()
        if x1 >= x2 or y1 >= y2:
            rejected += 1
            continue
        detections.append(Detection(frame, timestamp, len(detections), int(cls), names[int(cls)],
                                    float(score), x1, y1, x2, y2, device, latency))
    return detections, rejected

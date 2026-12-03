# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Decode CARLA BGRA8 frames to contiguous uint8 RGB."""

from typing import Any

import cv2
import numpy as np

from .measurement import Measurement


def decode(sample: Any, width: int, height: int) -> Measurement:
    if (sample.width, sample.height) != (width, height):
        raise ValueError('Unexpected RGB dimensions')
    raw = np.frombuffer(sample.raw_data, dtype=np.uint8)
    if raw.size != width * height * 4:
        raise ValueError('Invalid BGRA buffer length')
    rgb = cv2.cvtColor(raw.reshape(height, width, 4), cv2.COLOR_BGRA2RGB)
    return Measurement.from_carla(sample, rgb)

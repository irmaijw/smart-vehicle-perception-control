# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Decode accelerometer m/s², gyroscope rad/s, and compass radians."""

from math import pi
from typing import Any

from .measurement import Measurement, vector


def decode(sample: Any) -> Measurement:
    if not 0 <= sample.compass <= 2 * pi + 1e-6:
        raise ValueError('Invalid compass angle')
    return Measurement.from_carla(sample, dict(
        accelerometer=vector(sample.accelerometer), gyroscope=vector(sample.gyroscope), compass=sample.compass,
    ))

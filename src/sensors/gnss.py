# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Decode geodetic degrees and altitude in metres."""

from math import isfinite
from typing import Any

from .measurement import Measurement


def decode(sample: Any) -> Measurement:
    lat, lon, alt = sample.latitude, sample.longitude, sample.altitude
    if not (-90 <= lat <= 90 and -180 <= lon <= 180 and isfinite(alt)):
        raise ValueError('Invalid GNSS coordinates')
    return Measurement.from_carla(sample, dict(latitude=lat, longitude=lon, altitude=alt))

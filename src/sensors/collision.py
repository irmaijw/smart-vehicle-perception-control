# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Decode a sparse collision event with actor IDs and normal impulse."""

from typing import Any

from .measurement import Measurement, vector


def decode(sample: Any) -> Measurement:
    return Measurement.from_carla(sample, dict(
        actor_id=sample.actor.id, actor_type=sample.actor.type_id,
        other_actor_id=sample.other_actor.id, other_actor_type=sample.other_actor.type_id,
        normal_impulse=vector(sample.normal_impulse),
    ))

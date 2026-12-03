# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Time-based expiry and confirmation rules."""

from enum import StrEnum


class State(StrEnum):
    TENTATIVE = 'tentative'
    CONFIRMED = 'confirmed'
    LOST = 'temporarily_lost'
    DELETED = 'deleted'


def state(hits: int, minimum_hits: int, age: float, maximum_age: float) -> State:
    if age >= maximum_age - 1e-9:
        return State.DELETED
    if hits < minimum_hits:
        return State.TENTATIVE
    return State.LOST if age > 1e-9 else State.CONFIRMED

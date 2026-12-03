# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Independent identity and continuity accounting."""


def continuity(assignments: list[int | None]) -> dict:
    """Count gaps after a track has appeared and ID changes across matched observations."""
    last = None
    covered = switches = fragments = 0
    gap = False
    for identifier in assignments:
        if identifier is None:
            gap |= last is not None
            continue
        covered += 1
        switches += last is not None and identifier != last
        fragments += gap
        gap = False
        last = identifier
    return dict(eligible=len(assignments), covered=covered, identity_switches=switches, fragments=fragments,
                coverage=covered/len(assignments) if assignments else None)

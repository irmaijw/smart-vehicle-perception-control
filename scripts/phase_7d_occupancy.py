# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Positive-only occupancy experiment. Never clears a volume from absent returns."""
from dataclasses import dataclass
from enum import Enum

import numpy as np

from src.calibration.transforms import apply


class Occupancy(str, Enum):
    OCCUPIED='OCCUPIED'
    OBSERVED_CLEAR='OBSERVED_CLEAR'
    UNKNOWN='UNKNOWN'


@dataclass(frozen=True)
class Observation:
    state: Occupancy
    reason: str
    eligible_points: int = 0
    cell_support: int = 0


def estimate(lidar, frame, now, mount):
    if lidar is None:
        return Observation(Occupancy.UNKNOWN,'missing_lidar')
    age=now-lidar.timestamp
    if lidar.frame!=frame or not np.isfinite(age) or not 0<=age<=.21:
        return Observation(Occupancy.UNKNOWN,'stale_or_mismatched_lidar')
    points=apply(mount,lidar.data[:,:3])
    x,y,z=points.T
    mask=(x>=2.5)&(x<=15)&(np.abs(y)<=1.55)&(z>=.24)&(z<=2.5)
    candidates=points[mask]
    if len(candidates)<3:
        return Observation(Occupancy.UNKNOWN,'coverage_unproven',len(candidates))
    cells=np.floor(candidates/.65).astype(np.int64)
    _,counts=np.unique(cells,axis=0,return_counts=True)
    support=int(counts.max())
    state=Occupancy.OCCUPIED if support>=3 else Occupancy.UNKNOWN
    return Observation(state,'cluster_support' if support>=3 else 'coverage_unproven',len(candidates),support)

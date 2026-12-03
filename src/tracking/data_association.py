# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Class-aware Hungarian assignment with Euclidean and innovation gating."""

import numpy as np
from scipy.optimize import linear_sum_assignment

from src.fusion.config import TrackingConfig
from src.fusion.fused_object import FusedObject
from src.perception.evaluation import iou
from .track import Track


def assign(tracks: list[Track], observations: list[tuple[FusedObject, np.ndarray]],
           config: TrackingConfig) -> tuple[list[tuple[int, int]], list[int], list[int]]:
    limit = 1.e6
    costs = np.full((len(tracks), len(observations)), limit)
    for i, track in enumerate(tracks):
        for j, (measurement, position) in enumerate(observations):
            if track.class_name != measurement.class_name:
                continue
            residual, covariance = track.filter.innovation(position, measurement.uncertainty_m)
            if np.linalg.norm(residual) > config.maximum_association_distance_m:
                continue
            squared = float(residual @ np.linalg.solve(covariance, residual))
            if squared <= config.mahalanobis_squared_gate:
                costs[i, j] = squared + .3*(1-iou(track.box, measurement.box))
    rows, columns = linear_sum_assignment(costs)
    matched = [(int(i), int(j)) for i, j in zip(rows, columns) if costs[i, j] < limit]
    used_t, used_o = zip(*matched) if matched else ((), ())
    return matched, [i for i in range(len(tracks)) if i not in used_t], [j for j in range(len(observations)) if j not in used_o]

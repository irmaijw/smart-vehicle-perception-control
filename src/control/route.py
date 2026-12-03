# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Map-assisted pure pursuit on a predeclared waypoint path."""

import numpy as np

from src.calibration.transforms import apply, inverse
from .controller import Settings, clip


def route_view(waypoints: np.ndarray, pose: np.ndarray) -> np.ndarray:
    local = apply(inverse(pose), waypoints)
    nearest = int(np.argmin(np.linalg.norm(local[:, :2], axis=1)))
    return local[nearest:]


def cross_track_distance(waypoints: np.ndarray, world_position: np.ndarray) -> float:
    start, end = waypoints[:-1,:2], waypoints[1:,:2]
    segment = end-start
    relative = world_position[:2]-start
    scale = np.sum(segment*segment,axis=1)
    fraction = np.divide(np.sum(relative*segment,axis=1),scale,out=np.zeros_like(scale),where=scale>0)
    return float(np.min(np.linalg.norm(relative-np.clip(fraction,0.,1.)[:,None]*segment,axis=1)))


def lateral_at(route: np.ndarray, x: float) -> float:
    """Approximate a near-forward route slice without reordering a folded path."""
    end = np.flatnonzero(np.diff(route[:, 0]) <= 0)
    forward = route[:int(end[0])+1] if len(end) else route
    return float(np.interp(x, forward[:, 0], forward[:, 1]))


def steering(route: np.ndarray, previous: float, dt: float, cfg: Settings) -> float:
    forward = route[route[:, 0] > 0]
    if not len(forward):
        return 0.
    index = np.searchsorted(np.cumsum(np.r_[0., np.linalg.norm(np.diff(forward[:, :2], axis=0), axis=1)]),
                            cfg.lookahead_m)
    x, y = forward[min(index, len(forward)-1), :2]
    angle = np.arctan2(2*cfg.wheelbase_m*y, x*x+y*y)
    request = clip(float(angle)/cfg.steering_angle_rad, -1., 1.)
    return clip(request, previous-cfg.steering_rate*dt, previous+cfg.steering_rate*dt)


def continuous_steering(route: np.ndarray, pose: np.ndarray, speed: float,
                        previous: float, dt: float, cfg: Settings) -> float:
    """Pursue a continuous point ahead of the projected ego position."""
    local = apply(inverse(pose), route)[:, :2]
    starts = local[:-1]
    vectors = np.diff(local, axis=0)
    lengths = np.linalg.norm(vectors, axis=1)
    along = np.clip(np.divide(-np.sum(starts*vectors, axis=1), lengths**2,
                              out=np.zeros_like(lengths), where=lengths>0), 0., 1.)
    projected = starts + along[:, None]*vectors
    index = int(np.argmin(np.linalg.norm(projected, axis=1)))
    stations = np.r_[0., np.cumsum(lengths)]
    lookahead = min(cfg.lookahead_m, 1.95 + .26*max(0., speed))
    target = stations[index] + along[index]*lengths[index] + lookahead
    x, y = (np.interp(target, stations, axis) for axis in local.T)
    angle = np.arctan2(2*cfg.wheelbase_m*y, x*x+y*y)
    request = clip(float(angle)/cfg.steering_angle_rad, -1., 1.)
    return clip(request, previous-cfg.steering_rate*dt, previous+cfg.steering_rate*dt)

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Maintain persistent world-aligned tracks using only sensor measurements and ego pose."""

from math import isfinite

import numpy as np

from src.calibration.transforms import apply, parts
from src.fusion.config import TrackingConfig
from src.fusion.fused_object import FusedObject
from src.fusion.object_localization import relative_motion
from .data_association import assign
from .kalman_filter import KalmanCV
from .track import Track, TrackedObject
from .track_lifecycle import State, state


class MultiObjectTracker:
    def __init__(self, config: TrackingConfig):
        self.config = config
        self.tracks: list[Track] = []
        self.last_timestamp: float | None = None
        self.last_frame: int | None = None
        self.next_id = 1

    def update(self, frame: int, timestamp: float, fused: list[FusedObject], ego_pose: np.ndarray,
               ego_velocity: np.ndarray, yaw_rate_rad_s: float, sensor_health: tuple[str, ...] = ()) -> list[TrackedObject]:
        """Apply at most one fresh fused measurement per track."""
        parts(ego_pose)
        if (not isfinite(timestamp) or not isfinite(yaw_rate_rad_s)
                or not np.isfinite(ego_velocity).all() or ego_velocity.shape != (2,)
                or type(frame) is not int or frame < 0
                or (self.last_timestamp is not None and (timestamp <= self.last_timestamp or frame <= self.last_frame))
                or any(item.frame != frame or abs(item.timestamp-timestamp) > .0001 for item in fused)):
            raise ValueError('Invalid, unordered or mismatched tracking input')
        config = self.config
        self.tracks = [track for track in self.tracks if state(track.hits, config.confirmation_hits,
                       timestamp-track.last, config.maximum_missing_s) != State.DELETED]
        if self.last_timestamp is not None:
            for track in self.tracks:
                track.filter.predict(timestamp-self.last_timestamp, config.acceleration_noise)
        self.last_timestamp, self.last_frame = timestamp, frame
        valid = [item for item in fused if item.valid]
        points = apply(ego_pose, np.asarray([item.ego_xyz_m for item in valid]).reshape(-1, 3))
        observations = [(obj, point[:2]) for obj, point in zip(valid, points)]
        matched, _, unmatched = assign(self.tracks, observations, config)
        for i, j in matched:
            track = self.tracks[i]
            measurement, point = observations[j]
            track.filter.update(point, measurement.uncertainty_m)
            track.raw_velocity = (point-track.last_position)/(timestamp-track.last)
            track.last = timestamp
            track.hits += 1
            track.box, track.detection_id, track.last_position = measurement.box, measurement.detection_id, point
        for j in unmatched:
            measurement, point = observations[j]
            estimator = KalmanCV(point, measurement.uncertainty_m, config.initial_velocity_std)
            self.tracks.append(Track(self.next_id, measurement.class_name, estimator, timestamp, timestamp,
                                     1, measurement.box, measurement.detection_id, point))
            self.next_id += 1
        outputs = []
        for track in self.tracks:
            age = timestamp-track.last
            measured = age <= 1e-9
            x, p = track.filter.x, track.filter.p
            position, velocity = relative_motion(x[:2], x[2:], ego_pose, ego_velocity, yaw_rate_rad_s)
            raw = (relative_motion(x[:2], track.raw_velocity, ego_pose, ego_velocity, yaw_rate_rad_s)[1]
                   if measured and track.raw_velocity is not None else None)
            outputs.append(TrackedObject(
                track.identifier, track.class_name, frame, timestamp, track.box,
                track.detection_id if measured else None, tuple(x[:2]), tuple(x[2:]), tuple(position),
                tuple(velocity), tuple(raw) if raw is not None else None, -float(velocity[0]), age, timestamp-track.first,
                state(track.hits, config.confirmation_hits, age, config.maximum_missing_s).value,
                measured, not measured, tuple(np.sqrt(np.maximum(0., p.diagonal()[:2]))),
                tuple(np.sqrt(np.maximum(0., p.diagonal()[2:]))), sensor_health,
            ))
        return outputs

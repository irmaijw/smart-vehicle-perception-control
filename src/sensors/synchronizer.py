# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Bounded exact-frame join for independently delivered sensor callbacks."""

from collections import Counter
from dataclasses import dataclass
from math import isfinite
from threading import Condition
from time import monotonic

from .measurement import Measurement


@dataclass(frozen=True)
class Packet:
    frame: int
    timestamp: float
    measurements: dict[str, Measurement]
    missing: tuple[str, ...] = ()
    invalid: tuple[str, ...] = ()

    @property
    def valid(self) -> bool:
        return not (self.missing or self.invalid)


class Synchronizer:
    """Store bounded frame buckets, including callbacks that beat tick registration."""

    def __init__(self, required: tuple[str, ...], capacity: int, first_frame: int) -> None:
        self.required = required
        self.capacity = capacity
        self.next_frame = first_frame
        self._frames: dict[int, dict[str, tuple[Measurement, float]]] = {}
        self._latest: dict[str, int] = {}
        self._condition = Condition()
        self.stats: Counter = Counter()
        self.events: list[Measurement] = []
        self.event_capacity = 256
        self.latency_max: dict[str, float] = {}
        self._latency_sum: Counter = Counter()
        self._latency_count: Counter = Counter()
        self.timestamp_error_max = 0.0

    def push(self, name: str, measurement: Measurement, arrival: float | None = None) -> None:
        """Accept the first sample for a channel/frame without waiting for space."""
        if arrival is None:
            arrival = monotonic()
        with self._condition:
            if name == 'collision':
                if len(self.events) == self.event_capacity:
                    self.stats['event_overflow'] += 1
                else:
                    self.events.append(measurement)
                return
            if name not in self.required:
                raise ValueError(f'Unexpected sensor channel {name}')
            frame = measurement.frame
            if frame < self.next_frame:
                self.stats['stale'] += 1
                self.stats['discarded'] += 1
                return
            if frame >= self.next_frame + self.capacity:
                self.stats['overflow'] += 1
                self.stats['discarded'] += 1
                return
            bucket = self._frames.setdefault(frame, {})
            if name in bucket:
                self.stats['duplicates'] += 1
                self.stats['discarded'] += 1
                return
            if frame < self._latest.get(name, frame):
                self.stats['out_of_order'] += 1
            self._latest[name] = max(frame, self._latest.get(name, frame))
            bucket[name] = (measurement, arrival)
            self.stats['max_occupancy_frames'] = max(self.stats['max_occupancy_frames'], len(self._frames))
            self._condition.notify_all()

    def count(self, key: str) -> None:
        with self._condition:
            self.stats[key] += 1

    def collect(self, frame: int, timestamp: float, tick_returned: float,
                timeout: float, tolerance: float) -> Packet:
        """After pipeline ticks have run, wait at most timeout for the oldest frame."""
        if not isfinite(timestamp):
            raise ValueError('Non-finite simulation timestamp')
        with self._condition:
            if frame != self.next_frame:
                raise ValueError(f'Expected sequential frame {self.next_frame}, received {frame}')
            ready = self._condition.wait_for(
                lambda: len(self._frames.get(frame, {})) == len(self.required), timeout=timeout,
            )
            if not ready:
                self.stats['timeouts'] += 1
            bucket = self._frames.pop(frame, {})
            self.next_frame += 1
        missing = tuple(name for name in self.required if name not in bucket)
        measurements = {}
        invalid = []
        for name, (measurement, arrival) in bucket.items():
            error = abs(measurement.timestamp - timestamp)
            self.timestamp_error_max = max(self.timestamp_error_max, error)
            if error > tolerance:
                invalid.append(name)
                continue
            measurements[name] = measurement
            delay = arrival - tick_returned
            self.latency_max[name] = max(delay, self.latency_max.get(name, delay))
            self._latency_sum[name] += delay
            self._latency_count[name] += 1
        return Packet(frame, timestamp, measurements, missing, tuple(sorted(invalid)))

    def summary(self) -> dict:
        """Snapshot callback counters and signed arrival delays by sensor."""
        with self._condition:
            return {
                **{key: self.stats[key] for key in (
                    'stale', 'overflow', 'duplicates', 'out_of_order', 'discarded', 'event_overflow',
                    'timeouts', 'max_occupancy_frames', 'decode_errors', 'injected_drops',
                )},
                'remaining_buffered_frames': len(self._frames),
                'callback_delay_from_tick_return_s': {
                    name: {'max': self.latency_max[name], 'mean': self._latency_sum[name] / count, 'count': count}
                    for name, count in self._latency_count.items()
                },
                'max_timestamp_error_s': self.timestamp_error_max,
            }

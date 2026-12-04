# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""PI speed control, freshness, lead selection and emergency arbitration."""

from dataclasses import dataclass, fields
from enum import StrEnum
from math import inf, isfinite
from pathlib import Path

import yaml


@dataclass(frozen=True)
class Settings:
    cruise_mps: float
    kp: float
    ki: float
    integral_limit: float
    accel_limit: float
    comfort_brake: float
    emergency_brake: float
    standstill_gap: float
    headway_s: float
    reaction_s: float
    max_age_s: float
    failure_timeout_s: float
    corridor_half_width: float
    lookahead_m: float
    wheelbase_m: float
    steering_angle_rad: float
    steering_rate: float

    @classmethod
    def load(cls, path: Path) -> 'Settings':
        values = yaml.safe_load(path.read_text(encoding='utf-8'))
        if not isinstance(values, dict) or values.keys() != {field.name for field in fields(cls)}:
            raise ValueError('Unexpected control configuration fields')
        if any(type(x) not in (int, float) or not isfinite(x) or x <= 0 for x in values.values()):
            raise ValueError('Control parameters must be positive finite numbers')
        settings = cls(**values)
        if settings.emergency_brake <= settings.comfort_brake or settings.max_age_s > .5:
            raise ValueError('Unsafe control configuration bounds')
        return settings


class State(StrEnum):
    INITIALIZING = 'INITIALIZING'
    CRUISE = 'CRUISE'
    FOLLOWING = 'FOLLOWING'
    CAUTION = 'CAUTION'
    EMERGENCY = 'EMERGENCY_BRAKING'
    DEGRADED = 'DEGRADED'
    SAFE_STOP = 'SAFE_STOP'


@dataclass(frozen=True)
class Obstacle:
    track_id: int
    kind: str
    x: float
    y: float
    closing: float
    sigma: float
    measured_at: float
    fresh_measurement: bool


@dataclass(frozen=True)
class Perception:
    captured_at: float | None
    healthy: bool
    unresolved_corridor_detection: bool
    obstacles: tuple[Obstacle, ...] = ()


@dataclass(frozen=True)
class Decision:
    state: State
    reason: str
    target_speed: float
    throttle: float
    brake: float
    lead_id: int | None = None
    gap: float | None = None
    desired_gap: float | None = None
    closing: float | None = None
    ttc: float | None = None
    measurement_age: float | None = None


def clip(value: float, lower: float, upper: float) -> float:
    return min(upper, max(lower, value))


def ttc_seconds(gap: float, closing: float) -> float:
    if not isfinite(gap) or not isfinite(closing):
        raise ValueError('Nonfinite TTC input')
    if gap <= 0:
        return 0.
    return gap / closing if closing > 0 else inf


def stopping_distance(speed: float, reaction: float, decel: float) -> float:
    if not all(map(isfinite, (speed, reaction, decel))) or min(speed, reaction) < 0 or decel <= 0:
        raise ValueError('Invalid stopping-distance input')
    return reaction * speed + speed**2 / (2 * decel)


def select_lead(obstacles: tuple[Obstacle, ...], now: float, front: float, settings: Settings,
                corridor, previous_id: int | None) -> Obstacle | None:
    occupants = [
        row for row in obstacles if row.kind in ('car', 'truck', 'bus', 'person', 'bicycle', 'motorcycle')
        and row.fresh_measurement and all(map(isfinite, (row.x, row.y, row.closing, row.sigma, row.measured_at)))
        and row.sigma >= 0 and row.x > 0 and 0 <= now - row.measured_at <= settings.max_age_s
        and abs(row.y - corridor(row.x)) <= settings.corridor_half_width
    ]
    return min(occupants, key=lambda row: row.x-front-.15*(row.track_id == previous_id), default=None)


class SpeedPI:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.integral = 0.

    def update(self, error: float, dt: float) -> float:
        cfg = self.settings
        trial = clip(self.integral + error * dt, -cfg.integral_limit, cfg.integral_limit)
        requested = cfg.kp * error + cfg.ki * trial
        if -cfg.comfort_brake <= requested <= cfg.accel_limit or (
                requested > cfg.accel_limit and error < 0 or requested < -cfg.comfort_brake and error > 0):
            self.integral = trial
        return clip(cfg.kp * error + cfg.ki * self.integral, -cfg.comfort_brake, cfg.accel_limit)


class Controller:
    """Control inputs contain only ego quantities, route geometry and perception primitives."""

    def __init__(self, settings: Settings):
        self.cfg = settings
        self.pi = SpeedPI(settings)
        self.state = State.INITIALIZING
        self.bad_since: float | None = None
        self.previous_lead: int | None = None
        self.last_time: float | None = None
        self.last_accel = 0.
        self.emergency_until = -inf

    def step(self, time: float, speed: float, front: float, data: Perception, corridor) -> Decision:
        cfg = self.cfg
        if (not all(map(isfinite, (time, speed, front))) or min(speed, front) < 0
                or (self.last_time is not None and time <= self.last_time)):
            raise ValueError('Invalid ego state or nonmonotonic control time')
        dt = .1 if self.last_time is None else time-self.last_time
        self.last_time = time
        age = time-data.captured_at if data.captured_at is not None else None
        healthy = data.healthy and age is not None and 0 <= age <= cfg.max_age_s
        lead = select_lead(data.obstacles, time, front, cfg, corridor, self.previous_lead) if healthy else None
        gap = closing = ttc = None
        desired = cfg.standstill_gap + cfg.headway_s * speed
        target = 0.
        if not healthy:
            if self.bad_since is None:
                self.bad_since = time
            elapsed = time-self.bad_since
            state = State.SAFE_STOP if elapsed >= cfg.failure_timeout_s-1e-9 and speed < .15 else (
                State.DEGRADED if elapsed >= cfg.failure_timeout_s-1e-9 else State.CAUTION)
            reason = 'missing_or_stale_perception'
            accel = (-cfg.emergency_brake if time < self.emergency_until else
                     -cfg.comfort_brake if state != State.CAUTION else -1.)
        else:
            self.bad_since = None
            if lead:
                lead_age = time-lead.measured_at
                closing = lead.closing
                gap = lead.x-front-max(0., closing)*lead_age-min(2., 2*lead.sigma)
                ttc = ttc_seconds(gap, closing)
                stopping = stopping_distance(max(0., min(speed, closing)), cfg.reaction_s + lead_age,
                                             cfg.emergency_brake)
                if gap <= .55 or closing > .2 and gap <= max(stopping + 1., 1.35*closing):
                    self.emergency_until = time + .5
            if time < self.emergency_until:
                state, reason, accel = State.EMERGENCY, 'obstacle_braking_envelope', -cfg.emergency_brake
            elif data.unresolved_corridor_detection or any(
                    row.fresh_measurement and 0 < row.x < 35.
                    and abs(row.y - corridor(row.x)) <= cfg.corridor_half_width
                    and isfinite(row.measured_at) and not 0 <= time - row.measured_at <= cfg.max_age_s
                    for row in data.obstacles):
                state, reason, accel = State.CAUTION, 'corridor_object_without_fresh_range', -1.2
            else:
                state, reason = (State.FOLLOWING, 'relevant_obstacle') if lead else (State.CRUISE, 'healthy_observation')
                target = (clip(speed-closing + .55*(gap-desired), 0., cfg.cruise_mps) if lead else cfg.cruise_mps)
                if state != self.state:
                    self.pi.integral = 0.
                if state == State.CRUISE and speed >= target and self.pi.integral > 0:
                    self.pi.integral = 0.
                accel = self.pi.update(target-speed, dt)
        if state not in (State.FOLLOWING, State.CRUISE):
            self.pi.integral = 0.
        if state in (State.CRUISE, State.FOLLOWING):
            accel = clip(accel, self.last_accel-3*dt, self.last_accel+3*dt)
        self.state, self.last_accel = state, accel
        self.previous_lead = lead.track_id if lead else None
        return Decision(state, reason, float(target), float(clip(accel/cfg.accel_limit, 0., 1.)),
                        float(clip(-accel/cfg.emergency_brake, 0., 1.)), self.previous_lead,
                        gap, desired, closing, ttc if ttc != inf else None, age)

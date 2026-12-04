# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Manage one owned ego actor and validate manual vehicle controls."""

from contextlib import contextmanager
from dataclasses import dataclass
from math import sqrt
from random import Random
from typing import Iterator

import carla

from .config import SimulationConfig, finite_number


@dataclass(frozen=True)
class Actuators:
    throttle: float = 0.0
    brake: float = 0.0
    steering: float = 0.0

    def __post_init__(self) -> None:
        for name, minimum in (('throttle', 0), ('brake', 0), ('steering', -1)):
            value = getattr(self, name)
            if not finite_number(value) or not minimum <= value <= 1:
                raise ValueError(f'{name} must be in [{minimum}, 1]')

    def apply(self, vehicle: carla.Vehicle) -> None:
        """Submit a manual command for the next tick."""
        throttle = 0. if self.brake > 0 else self.throttle
        vehicle.apply_control(carla.VehicleControl(throttle=throttle, brake=self.brake, steer=self.steering))


def motion(snapshot: carla.ActorSnapshot) -> tuple[carla.Location, float]:
    """Read position and 3D speed in m/s from a single frame."""
    velocity = snapshot.get_velocity()
    return snapshot.get_transform().location, sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)


def position_spectator(spectator: carla.Actor, transform: carla.Transform) -> None:
    """Put the camera behind and above the ego vehicle."""
    position = transform.transform(carla.Location(x=-7.0, z=4.0))
    spectator.set_transform(carla.Transform(position, carla.Rotation(pitch=-18, yaw=transform.rotation.yaw)))


class VehicleManager:
    """Spawn an ego vehicle and destroy only that actor on scope exit."""

    def __init__(self, world: carla.World, config: SimulationConfig) -> None:
        self.world = world
        self.config = config
        self.evidence: dict = {'spawn_attempts': 0}

    @contextmanager
    def ego(self) -> Iterator[carla.Vehicle]:
        """Try up to 12 seeded spawn points and verify actor removal on exit."""
        blueprint = self.world.get_blueprint_library().find(self.config.vehicle_blueprint)
        if blueprint.has_attribute('role_name'):
            blueprint.set_attribute('role_name', 'hero')
        points = self.world.get_map().get_spawn_points()
        Random(self.config.seed).shuffle(points)
        for point in points[:12]:
            self.evidence['spawn_attempts'] += 1
            vehicle = self.world.try_spawn_actor(blueprint, point)
            if vehicle is not None:
                break
        else:
            raise RuntimeError('No available ego spawn point within 12 attempts')
        try:
            self.evidence.update(actor_id=vehicle.id, blueprint=vehicle.type_id)
            yield vehicle
        finally:
            self.evidence['actor_cleanup_verified'] = False
            self.evidence['destroy_returned'] = vehicle.destroy()
            # In synchronous mode the latest snapshot can still contain a
            # destroyed actor until the server publishes another frame.
            frame = self.world.tick(self.config.timeout)
            snapshot = self.world.get_snapshot()
            self.evidence['cleanup_frame'] = snapshot.frame
            self.evidence['actor_cleanup_verified'] = snapshot.frame == frame and snapshot.find(vehicle.id) is None
            if not self.evidence['actor_cleanup_verified']:
                raise RuntimeError(f'Ego actor {vehicle.id} remains after destruction')

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Attach project-owned sensors and shut down their callbacks before the ego."""

import logging
from contextlib import contextmanager
from functools import partial
from threading import Event
from time import monotonic
from typing import Iterator

import carla

from src.simulation.world_manager import WorldManager
from . import camera, collision, gnss, imu, lidar
from .config import BLUEPRINTS, SensorConfig
from .measurement import transform_values
from .synchronizer import Synchronizer

DECODERS = {'rgb': camera.decode, 'lidar': lidar.decode, 'gnss': gnss.decode,
            'imu': imu.decode, 'collision': collision.decode}


def is_listening(actor: carla.Sensor) -> bool:
    """Read either binding of CARLA's listening state."""
    state = actor.is_listening
    return bool(state() if callable(state) else state)


class SensorManager:
    """Own attachments for the duration of a single acquisition stage."""

    def __init__(self, world: carla.World, config: SensorConfig, synchronizer: Synchronizer,
                 manager: WorldManager, *, profile=None) -> None:
        self.world = world
        self.config = config
        self.sync = synchronizer
        self.manager = manager
        self.applied: dict = {}
        self.cleanup: dict = {}
        self._closing = Event()
        self.profile = profile

    def _receive(self, name: str, decoder, drop_frame: int | None, sample) -> None:
        if self._closing.is_set():
            return
        arrival = monotonic()
        if name == 'lidar' and sample.frame == drop_frame:
            self.sync.count('injected_drops')
            return
        try:
            measurement = decoder(sample)
        except Exception:
            self.sync.count('decode_errors')
            logging.exception('Could not decode %s frame %s', name, sample.frame)
            return
        if not self._closing.is_set():
            if self.profile is not None and name in self.profile:
                self.profile[name].append((measurement.frame, 1000*(monotonic()-arrival)))
            self.sync.push(name, measurement, arrival)

    @contextmanager
    def attach(self, ego: carla.Vehicle, names: tuple[str, ...],
               drop_frame: int | None = None) -> Iterator[None]:
        """Validate every blueprint before spawning and clean up partial starts."""
        if len(set(names)) != len(names) or any(name not in BLUEPRINTS for name in names):
            raise ValueError('Invalid or duplicated sensor selection')
        self._closing.clear()
        self.applied.clear()
        self.cleanup.clear()
        library = self.world.get_blueprint_library()
        prepared = []
        for name in names:
            spec = self.config.sensors[name]
            blueprint = library.find(spec.blueprint)
            if blueprint is None:
                raise ValueError(f'Blueprint unavailable: {spec.blueprint}')
            for key, value in spec.attributes.items():
                if not blueprint.has_attribute(key) or not blueprint.get_attribute(key).is_modifiable:
                    raise ValueError(f'{spec.blueprint} has no writable {key}')
                blueprint.set_attribute(key, str(value))
            pose = spec.transform
            transform = carla.Transform(
                carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']),
            )
            decoder = DECODERS[name]
            if name == 'rgb':
                decoder = partial(decoder, width=spec.attributes['image_size_x'], height=spec.attributes['image_size_y'])
            prepared.append((name, blueprint, transform, decoder))
        actors = {}
        try:
            for name, blueprint, transform, decoder in prepared:
                actor = self.world.spawn_actor(blueprint, transform, attach_to=ego,
                                               attachment_type=carla.AttachmentType.Rigid)
                actors[name] = actor
                self.applied[name] = {
                    'actor_id': actor.id, 'blueprint': actor.type_id,
                    'attributes': dict(actor.attributes), 'relative_transform': transform_values(transform),
                }
                actor.listen(partial(self._receive, name, decoder, drop_frame))
            yield
        finally:
            self._closing.set()
            errors = []
            for name, actor in actors.items():
                try:
                    if is_listening(actor):
                        actor.stop()
                    self.cleanup[name] = {'callback_stopped': not is_listening(actor)}
                except Exception as exc:
                    self.cleanup[name] = {'callback_stopped': False}
                    errors.append(f'{name} callback stop: {exc}')
            for name, actor in reversed(list(actors.items())):
                try:
                    self.cleanup[name]['destroy_returned'] = actor.destroy()
                except Exception as exc:
                    errors.append(f'{name} destruction: {exc}')
            if actors:
                snapshot = self.manager.tick(self.world)
                for name, actor in actors.items():
                    absent = snapshot.find(actor.id) is None
                    self.cleanup[name]['actor_absent'] = absent
                    if not absent or not self.cleanup[name]['callback_stopped']:
                        errors.append(f'{name} cleanup did not verify')
            if errors:
                raise RuntimeError('; '.join(errors))

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Manage fixed-step world settings for the lifetime of one simulation run."""

import logging
from contextlib import contextmanager
from typing import Iterator

import carla

from .config import MAX_SUBSTEPS, SUBSTEP_SECONDS, SimulationConfig

SETTINGS_FIELDS = (
    'synchronous_mode', 'fixed_delta_seconds', 'no_rendering_mode', 'substepping',
    'max_substep_delta_time', 'max_substeps', 'max_culling_distance',
    'deterministic_ragdolls', 'tile_stream_distance', 'actor_active_distance',
    'spectator_as_ego',
)


def settings_values(settings: carla.WorldSettings) -> dict:
    """Return exposed settings as comparable JSON-compatible values."""
    return {name: getattr(settings, name) for name in SETTINGS_FIELDS if hasattr(settings, name)}


class WorldManager:
    """Own the map change, fixed-step tick budget, and settings restoration."""

    def __init__(self, client: carla.Client, config: SimulationConfig) -> None:
        self.client = client
        self.config = config
        self.ticks = 0
        self.evidence: dict = {}

    @contextmanager
    def session(self) -> Iterator[carla.World]:
        """Replace the map when necessary and restore settings without reloading the old map."""
        source = self.client.get_world()
        original = source.get_settings()
        self.evidence = {'original_map': source.get_map().name, 'original_settings': settings_values(original)}
        candidates = [
            name for name in self.client.get_available_maps()
            if name.rsplit('/', 1)[-1] == self.config.map_name
        ]
        self.evidence['target_map_available'] = len(candidates) == 1
        if len(candidates) != 1:
            raise RuntimeError(f'Expected one exact CARLA map named {self.config.map_name}, found {candidates}')
        world = source
        self.ticks = 0
        try:
            if self.evidence['original_map'].rsplit('/', 1)[-1] != self.config.map_name:
                world = self.client.load_world(candidates[0], reset_settings=False)
            self.evidence['loaded_map'] = world.get_map().name
            if self.evidence['loaded_map'].rsplit('/', 1)[-1] != self.config.map_name:
                raise RuntimeError(f"Unexpected loaded map: {self.evidence['loaded_map']}")
            settings = world.get_settings()
            settings.synchronous_mode = True
            settings.fixed_delta_seconds = self.config.fixed_delta_seconds
            settings.substepping = True
            settings.max_substep_delta_time = SUBSTEP_SECONDS
            settings.max_substeps = MAX_SUBSTEPS
            if hasattr(settings, 'deterministic_ragdolls'):
                settings.deterministic_ragdolls = True
            world.set_pedestrians_seed(self.config.seed)
            world.apply_settings(settings)
            active_settings = settings_values(world.get_settings())
            self.evidence['active_settings'] = active_settings
            if active_settings != settings_values(settings):
                raise RuntimeError('Active world settings did not match the requested values')
            yield world
        finally:
            try:
                # Reacquire the active world even if load_world timed out after replacing it.
                active = self.client.get_world()
                active.apply_settings(original)
                self.evidence['restored_settings'] = settings_values(active.get_settings())
                self.evidence['settings_restored'] = (
                    self.evidence['restored_settings'] == self.evidence['original_settings']
                )
                if not self.evidence['settings_restored']:
                    raise RuntimeError('World settings readback did not match the original')
            except Exception:
                self.evidence['settings_restored'] = False
                logging.exception('Could not restore CARLA world settings')
                raise

    def tick(self, world: carla.World) -> carla.WorldSnapshot:
        """Advance exactly one frame and obtain its matching snapshot."""
        if self.ticks >= self.config.max_ticks:
            raise RuntimeError('Simulation tick budget exhausted')
        frame = world.tick(self.config.timeout)
        self.ticks += 1
        snapshot = world.get_snapshot()
        if snapshot.frame != frame:
            raise RuntimeError(f'Unexpected snapshot frame {snapshot.frame} after tick {frame}')
        return snapshot

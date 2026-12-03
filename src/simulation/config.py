# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Read and validate simulation configuration before contacting the server."""

from dataclasses import dataclass, fields
from math import isfinite
from pathlib import Path

import yaml

SUBSTEP_SECONDS = 0.01
MAX_SUBSTEPS = 10


@dataclass(frozen=True)
class SimulationConfig:
    host: str
    port: int
    timeout: float
    map_name: str
    synchronous_mode: bool
    fixed_delta_seconds: float
    seed: int
    vehicle_blueprint: str
    max_ticks: int
    output_csv: str
    output_json: str

    def __post_init__(self) -> None:
        for name in ('host', 'map_name', 'vehicle_blueprint', 'output_csv', 'output_json'):
            value = getattr(self, name)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f'{name} must be a nonempty string')
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError('port must be an integer from 1 to 65535')
        if not finite_number(self.timeout) or not 0 < self.timeout <= 300:
            raise ValueError('timeout must be in (0, 300] seconds')
        if self.synchronous_mode is not True:
            raise ValueError('synchronous_mode must be true for explicit ticks')
        if not finite_number(self.fixed_delta_seconds) or not (
            0 < self.fixed_delta_seconds <= SUBSTEP_SECONDS * MAX_SUBSTEPS
        ):
            raise ValueError('fixed_delta_seconds exceeds the physics substep budget or is nonpositive')
        if type(self.seed) is not int or not 0 <= self.seed <= 2**31 - 1:
            raise ValueError('seed must be a nonnegative signed 32-bit integer')
        if type(self.max_ticks) is not int or self.max_ticks < 66:
            raise ValueError('max_ticks must allow the 66-frame smoke sequence')
        if not self.vehicle_blueprint.startswith('vehicle.'):
            raise ValueError('vehicle_blueprint must start with vehicle.')
        for name, suffix in (('output_csv', '.csv'), ('output_json', '.json')):
            path = Path(getattr(self, name))
            if path.anchor or '..' in path.parts or path.suffix.lower() != suffix:
                raise ValueError(f'{name} must be a project-relative {suffix} path')

    @classmethod
    def load(cls, path: Path) -> 'SimulationConfig':
        with path.open(encoding='utf-8') as stream:
            values = yaml.safe_load(stream)
        expected = {field.name for field in fields(cls)}
        if not isinstance(values, dict) or values.keys() != expected:
            raise ValueError(f'Configuration must contain exactly these keys: {sorted(expected)}')
        return cls(**values)


def finite_number(value: object) -> bool:
    """Reject booleans, nonnumeric values, and values outside finite float range."""
    try:
        return type(value) in (int, float) and isfinite(value)
    except OverflowError:
        return False

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Square-pixel pinhole intrinsics derived from camera metadata."""

from dataclasses import dataclass
from math import atan, degrees, isfinite, radians, tan

import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    horizontal_fov: float

    def __post_init__(self) -> None:
        if any(type(size) is not int or size <= 0 for size in (self.width, self.height)):
            raise ValueError('Image dimensions must be positive integers')
        if type(self.horizontal_fov) not in (int, float) or not isfinite(self.horizontal_fov) or not 0 < self.horizontal_fov < 180:
            raise ValueError('Horizontal FOV must be in (0, 180) degrees')

    @classmethod
    def from_attributes(cls, attributes: dict) -> 'Intrinsics':
        """Use the camera actor's recorded attributes."""
        return cls(int(attributes['image_size_x']), int(attributes['image_size_y']), float(attributes['fov']))

    @property
    def matrix(self) -> np.ndarray:
        focal = self.width / (2 * tan(radians(self.horizontal_fov) / 2))
        return np.array([[focal, 0, self.width / 2], [0, focal, self.height / 2], [0, 0, 1]])

    @property
    def vertical_fov(self) -> float:
        return degrees(2 * atan(self.height / (2 * self.matrix[1, 1])))

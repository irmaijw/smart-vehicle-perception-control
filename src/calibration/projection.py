# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Vectorized projection with sequential rejection accounting."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

from .intrinsics import Intrinsics
from .transforms import OPTICAL_FROM_CARLA, apply


@dataclass(frozen=True)
class Projection:
    pixels: np.ndarray
    depth: np.ndarray
    indices: np.ndarray
    intensity: np.ndarray
    counts: dict[str, int]


def pinhole(optical: np.ndarray, camera: Intrinsics) -> np.ndarray:
    homogeneous = optical @ camera.matrix.T
    return homogeneous[:, :2] / homogeneous[:, 2, None]


def project(points: np.ndarray, transform: np.ndarray, camera: Intrinsics,
            minimum_depth: float = 0.1, nearest: bool = False) -> Projection:
    """Project finite XYZI points, retaining the original row identities."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 4 or not isfinite(minimum_depth) or minimum_depth <= 0:
        raise ValueError('Expected N × 4 LiDAR data and a positive finite depth threshold')
    finite = np.flatnonzero(np.isfinite(points).all(axis=1))
    optical = apply(transform, points[finite, :3]) @ OPTICAL_FROM_CARLA.T
    forward = np.isfinite(optical).all(axis=1) & (optical[:, 2] >= minimum_depth)
    depth = optical[forward, 2]
    pixels = pinhole(optical[forward], camera)
    ids = finite[forward]
    inside = ((pixels[:, 0] >= 0) & (pixels[:, 0] < camera.width)
              & (pixels[:, 1] >= 0) & (pixels[:, 1] < camera.height))
    pixels, depth, ids = pixels[inside], depth[inside], ids[inside]
    in_image = len(ids)
    if nearest and in_image:
        cells = np.floor(pixels).astype(np.int64)
        cell_ids = cells[:, 1] * camera.width + cells[:, 0]
        order = np.lexsort((ids, depth, cell_ids))
        _, first = np.unique(cell_ids[order], return_index=True)
        keep = np.sort(order[first])
        pixels, depth, ids = pixels[keep], depth[keep], ids[keep]
    counts = dict(input=len(points), finite=len(finite), positive_depth=int(forward.sum()),
                  in_image=in_image, retained=len(ids), reject_nonfinite=len(points) - len(finite),
                  reject_depth=len(finite) - int(forward.sum()), reject_bounds=int(forward.sum()) - in_image,
                  reject_same_pixel=in_image - len(ids))
    return Projection(pixels, depth, ids, points[ids, 3], counts)

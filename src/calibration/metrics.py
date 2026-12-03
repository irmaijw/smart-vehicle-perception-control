# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Reprojection, rotation, and matched-point displacement metrics."""

import numpy as np

from .projection import Projection
from .transforms import proper_rotation


def distance_summary(distances: np.ndarray) -> dict:
    if not len(distances):
        return dict(mean_px=None, median_px=None, rmse_px=None, max_px=None, p95_px=None)
    return dict(mean_px=float(np.mean(distances)), median_px=float(np.median(distances)),
                rmse_px=float(np.sqrt(np.mean(distances**2))), max_px=float(np.max(distances)),
                p95_px=float(np.percentile(distances, 95)))


def reprojection(predicted: np.ndarray, reference: np.ndarray) -> dict:
    if (predicted.shape != reference.shape or predicted.ndim != 2 or predicted.shape[1] != 2
            or not (np.isfinite(predicted).all() and np.isfinite(reference).all())):
        raise ValueError('Expected matching finite N × 2 image coordinates')
    return distance_summary(np.linalg.norm(predicted - reference, axis=1))


def rotation_error_deg(estimated: np.ndarray, reference: np.ndarray) -> float:
    if not proper_rotation(estimated) or not proper_rotation(reference):
        raise ValueError('Geodesic error requires two proper rotations')
    relative = estimated @ reference.T
    return float(np.degrees(np.arccos(np.clip((np.trace(relative) - 1) / 2, -1, 1))))


def compare(reference: Projection, perturbed: Projection) -> tuple[dict, np.ndarray, np.ndarray]:
    _, ref_rows, changed_rows = np.intersect1d(reference.indices, perturbed.indices, assume_unique=True,
                                                return_indices=True)
    distances = np.linalg.norm(reference.pixels[ref_rows] - perturbed.pixels[changed_rows], axis=1)
    summary = dict(reference_valid=len(reference.indices), perturbed_valid=len(perturbed.indices),
                   comparable=len(distances), leaving=len(reference.indices) - len(distances),
                   entering=len(perturbed.indices) - len(distances), **distance_summary(distances))
    return summary, reference.depth[ref_rows], distances

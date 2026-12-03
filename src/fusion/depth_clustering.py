# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Foreground selection from supported contiguous bands of optical depth."""

import numpy as np

from .config import FusionConfig


def foreground(depth: np.ndarray, config: FusionConfig, audit: dict | None = None) -> np.ndarray:
    """Select the nearest supported, compact band, rejecting isolated returns."""
    depth = np.asarray(depth, dtype=float)
    if depth.ndim != 1:
        raise ValueError('Expected a depth vector')
    finite = np.flatnonzero(np.isfinite(depth) & (depth >= config.minimum_depth_m))
    order = finite[np.argsort(depth[finite], kind='stable')]
    splits = np.flatnonzero(np.diff(depth[order]) > config.depth_gap_m) + 1
    if audit is not None:
        audit.update(band_support=0, quality_rejections=0)
    for band in np.split(order, splits):
        if audit is not None:
            audit['band_support'] = max(audit['band_support'], len(band))
        if len(band) < config.minimum_points:
            continue
        values = depth[band]
        median = np.median(values)
        mad = np.median(np.abs(values-median))
        keep = band[np.abs(values-median) <= max(.22, 2.8*1.4826*mad)]
        if len(keep) >= config.minimum_points and np.ptp(depth[keep]) <= config.maximum_spread_m:
            return keep
        if audit is not None:
            audit['quality_rejections'] += 1
    return np.empty(0, dtype=int)

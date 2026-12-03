# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Longitudinal front-surface estimates and robust distribution summaries."""

import numpy as np


def characterize(points: np.ndarray, minimum_uncertainty: float) -> tuple[tuple, float, float]:
    centre = np.median(points, axis=0)
    sigma = 1.4826 * np.median(np.abs(points[:, 0]-centre[0]))
    return tuple(map(float, centre)), float(max(minimum_uncertainty, sigma)), float(np.ptp(points[:, 0]))


def error_metrics(errors: list[float]) -> dict:
    values = np.asarray(errors, dtype=float)
    if not len(values):
        return dict(samples=0, mae=None, rmse=None, median_absolute=None, p95_absolute=None, bias=None)
    if not np.isfinite(values).all():
        raise ValueError('Nonfinite error samples')
    absolute = np.abs(values)
    return dict(samples=len(values), mae=float(absolute.mean()), rmse=float(np.sqrt(np.mean(values**2))),
                median_absolute=float(np.median(absolute)), p95_absolute=float(np.percentile(absolute, 95)),
                bias=float(values.mean()))

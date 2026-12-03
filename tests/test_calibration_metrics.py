# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Validate distance summaries, the SO(3) metric, and boundary counts."""

import numpy as np
import pytest

from src.calibration.metrics import compare, reprojection, rotation_error_deg
from src.calibration.projection import Projection
from src.calibration.transforms import OPTICAL_FROM_CARLA, carla_rotation


def test_pixel_metrics():
    summary = reprojection(np.array([[0., 0.], [3., 4.]]), np.zeros((2, 2)))
    assert summary['rmse_px'] == pytest.approx(np.sqrt(12.5))
    assert summary['median_px'] == 2.5


def test_rotation_metric():
    assert rotation_error_deg(carla_rotation(0, 0, 40), np.eye(3)) == pytest.approx(40)
    assert rotation_error_deg(np.eye(3), np.eye(3)) == 0
    with pytest.raises(ValueError):
        rotation_error_deg(OPTICAL_FROM_CARLA, np.eye(3))


def test_compare_reports_entering_and_leaving():
    one = Projection(np.array([[7., 2.], [0., 0.]]), np.array([9., 8.]),
                     np.array([2, 5]), np.ones(2), {})
    two = Projection(np.array([[3., 4.], [1., 1.]]), np.array([8., 7.]),
                     np.array([5, 6]), np.ones(2), {})
    summary, depths, delta = compare(one, two)
    assert summary['comparable'] == summary['entering'] == summary['leaving'] == 1
    assert depths.tolist() == [8] and delta.tolist() == [5]

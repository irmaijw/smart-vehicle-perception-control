# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Analytical pixels, rejection categories, indices and nearest depth."""

import numpy as np
import pytest

from src.calibration.intrinsics import Intrinsics
from src.calibration.projection import project

CAMERA = Intrinsics(640, 480, 90)


def test_projection_filters_and_identifiers():
    points = [[10, 0, 0, .5], [-1, 0, 0, 1], [0, 0, 0, 1], [.01, 0, 0, 1],
              [10, 20, 0, 1], [np.nan, 0, 0, 1], [10, 2, 1, .75], [10, 0, 0, np.inf]]
    result = project(points, np.eye(4), CAMERA)
    np.testing.assert_allclose(result.pixels, [[320, 240], [384, 208]], atol=1e-9)
    np.testing.assert_array_equal(result.indices, [0, 6])
    np.testing.assert_array_equal(result.intensity, [.5, .75])
    assert result.counts['reject_depth'] == 3
    assert result.counts['reject_bounds'] == 1
    assert result.counts['reject_nonfinite'] == 2


def test_nearest_pixel_and_ties():
    result = project([[8, 0, 0, 0], [4, 0, 0, 1], [4, 0, 0, .5]], np.eye(4), CAMERA, nearest=True)
    assert result.indices.tolist() == [1]
    assert result.depth.tolist() == [4]
    assert result.counts['reject_same_pixel'] == 2


def test_empty_and_invalid_depth():
    assert project(np.empty((0, 4)), np.eye(4), CAMERA).pixels.shape == (0, 2)
    with pytest.raises(ValueError):
        project(np.empty((0, 4)), np.eye(4), CAMERA, 0)

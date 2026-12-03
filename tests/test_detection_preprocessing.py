# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""RGB/BGR conversion preserves the source shape for original-space boxes."""

import numpy as np
import pytest

from src.perception.preprocessing import detector_image


def test_rgb_to_bgr_preserves_dimensions():
    rgb = np.full((3, 5, 3), [31, 63, 127], np.uint8)
    bgr = detector_image(rgb)
    assert bgr.shape == rgb.shape and bgr.flags.c_contiguous
    assert bgr[0, 0].tolist() == [127, 63, 31] and rgb[0, 0].tolist() == [31, 63, 127]


@pytest.mark.parametrize('image', [np.zeros((3, 5)), np.zeros((0, 5, 3), np.uint8),
                                  np.zeros((3, 5, 4), np.uint8), np.zeros((3, 5, 3), np.float32)])
def test_invalid_image(image):
    with pytest.raises(ValueError):
        detector_image(image)

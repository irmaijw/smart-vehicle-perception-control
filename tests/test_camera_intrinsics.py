# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Intrinsics use observed dimensions and a valid horizontal FOV."""

import numpy as np
import pytest

from src.calibration.intrinsics import Intrinsics


def test_metadata_intrinsics():
    camera = Intrinsics.from_attributes(dict(image_size_x='640', image_size_y='480', fov='90'))
    np.testing.assert_allclose(camera.matrix, [[320, 0, 320], [0, 320, 240], [0, 0, 1]], atol=1e-10)
    assert camera.vertical_fov == pytest.approx(73.7397953)


@pytest.mark.parametrize('width,height,fov', [(0, 480, 90), (640, -1, 90), (True, 480, 90),
                                            (640, 480, 0), (640, 480, 180), (640, 480, float('nan'))])
def test_invalid_intrinsics(width, height, fov):
    with pytest.raises(ValueError):
        Intrinsics(width, height, fov)

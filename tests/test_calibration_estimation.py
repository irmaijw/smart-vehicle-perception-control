# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Synthetic held-out recovery and invalid geometry handling."""

import numpy as np
import pytest

from src.calibration.estimation import estimate, trial
from src.calibration.extrinsics import perturb, pnp_pose
from src.calibration.intrinsics import Intrinsics
from src.calibration.transforms import from_carla_pose

CAMERA = Intrinsics(640, 480, 90)
NOMINAL = from_carla_pose(dict(x=-1.5, y=.08, z=.4, roll=2, pitch=-1, yaw=3))
REFERENCE = pnp_pose(NOMINAL)
BASELINE = pnp_pose(perturb(NOMINAL, (1, -2, 5), (.1, -.2, .05)))


def test_noiseless_held_out_estimation():
    evidence, estimated = trial(REFERENCE, BASELINE, CAMERA, 110, 0, 0, 60, 80)
    assert evidence['held_clean_rmse_px'] < .001 and evidence['held_positive_depth'] == 80
    np.testing.assert_allclose(estimated, REFERENCE, atol=1e-6, rtol=0)


def test_robust_held_out_is_deterministic():
    first, pose = trial(REFERENCE, BASELINE, CAMERA, 119, 1, .2, 120, 100)
    second, repeated = trial(REFERENCE, BASELINE, CAMERA, 119, 1, .2, 120, 100)
    assert first == second and first['held_clean_rmse_px'] < 2
    assert first['inliers'] < 120 and first['improvement_px'] > 0
    np.testing.assert_array_equal(pose, repeated)


@pytest.mark.parametrize('points,pixels', [
    (np.zeros((5, 3)), np.zeros((5, 2))),
    (np.column_stack((np.arange(8), np.arange(8)**2, np.zeros(8))), np.ones((8, 2))),
    (np.full((8, 3), np.nan), np.zeros((8, 2))),
])
def test_reject_invalid_correspondences(points, pixels):
    with pytest.raises(ValueError):
        estimate(points, pixels, CAMERA, False, 1)

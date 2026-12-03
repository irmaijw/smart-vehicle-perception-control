# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Surface coordinates, uncertainty, and moving ego sign conventions."""

import numpy as np
import pytest
from src.calibration.transforms import carla_rotation,rigid
from src.fusion.distance_estimation import characterize
from src.fusion.object_localization import relative_motion


def test_surface_and_uncertainty():
    point,sigma,spread=characterize(np.array([[9,2,.4],[10,2,.4],[11,2,.4]]),.25)
    assert point==(10.,2.,.4) and sigma==pytest.approx(1.4826) and spread==2


def test_ego_translation_rotation_and_relative_sign():
    pose=rigid(carla_rotation(0,0,90),[2,3,0])
    position,velocity=relative_motion(np.array([2,13]),np.array([0.,1.]),pose,np.array([0.,3.]),.1)
    np.testing.assert_allclose(position,[10,0],atol=1e-9)
    np.testing.assert_allclose(velocity,[-2,-1],atol=1e-9)

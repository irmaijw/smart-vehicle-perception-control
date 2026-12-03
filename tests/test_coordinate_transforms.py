# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Independent axes, CARLA matrix agreement, and rigid transform tests."""

import carla
import numpy as np
import pytest

from src.calibration.extrinsics import camera_from_lidar, perturb, pnp_pose
from src.calibration.transforms import (OPTICAL_FROM_CARLA, RH_FROM_LIDAR, apply, carla_rotation,
                                        compose, from_carla_pose, inverse, proper_rotation, rigid)


def pose(**overrides):
    return dict(x=0, y=0, z=0, roll=0, pitch=0, yaw=0) | overrides


def test_reference_axes_and_handedness():
    np.testing.assert_array_equal(np.eye(3) @ OPTICAL_FROM_CARLA.T, [[0, 0, 1], [1, 0, 0], [0, -1, 0]])
    assert np.linalg.det(OPTICAL_FROM_CARLA) == np.linalg.det(RH_FROM_LIDAR) == -1
    assert proper_rotation(pnp_pose(np.eye(4))[:3, :3])
    with pytest.raises(ValueError):
        rigid(OPTICAL_FROM_CARLA, np.zeros(3))


def test_identity_translation_and_rotation():
    point = np.array([[1, 0, 0]])
    np.testing.assert_array_equal(apply(np.eye(4), point), point)
    np.testing.assert_allclose(apply(from_carla_pose(pose(x=2, y=3, yaw=90)), point), [[2, 4, 0]], atol=1e-6)
    np.testing.assert_allclose(apply(from_carla_pose(pose(pitch=90)), point), [[0, 0, 1]], atol=1e-6)


def test_carla_api_matrix_agreement():
    native = carla.Transform(carla.Location(x=3, y=4, z=5), carla.Rotation(roll=-21, pitch=13, yaw=46))
    matrix = from_carla_pose(pose(x=3, y=4, z=5, roll=-21, pitch=13, yaw=46))
    np.testing.assert_allclose(matrix, native.get_matrix(), atol=1e-6, rtol=0)


def test_composition_inverse_and_direction():
    a = from_carla_pose(pose(x=13, y=8, z=-2, yaw=45, roll=2))
    b = from_carla_pose(pose(x=-3, y=1, z=7, pitch=65))
    xyz = np.array([[1, 2, 3], [3, -4, 5]])
    np.testing.assert_allclose(apply(compose(a, b), xyz), apply(a, apply(b, xyz)), atol=1e-6, rtol=0)
    np.testing.assert_allclose(inverse(a) @ a, np.eye(4), atol=1e-6, rtol=0)
    relative = camera_from_lidar(pose(x=2, yaw=90), pose(x=2, y=3))
    np.testing.assert_allclose(apply(relative, [[0, 0, 0]]), [[3, 0, 0]], atol=1e-6)


def test_camera_axis_perturbation_preserves_reference():
    reference = from_carla_pose(pose(x=2, y=3, z=4))
    altered = perturb(reference, (0, 0, 90), (0, 1, -2))
    np.testing.assert_allclose(altered[:3, :3], carla_rotation(0, 0, 90), atol=1e-6)
    np.testing.assert_array_equal(altered[:3, 3], [2, 4, 2])
    np.testing.assert_array_equal(reference[:3, 3], [2, 3, 4])

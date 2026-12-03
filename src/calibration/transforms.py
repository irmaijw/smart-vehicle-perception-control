# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Proper rigid transforms using T_destination_from_source column convention."""

import numpy as np

OPTICAL_FROM_CARLA = np.array([[0., 1., 0.], [0., 0., -1.], [1., 0., 0.]])
RH_FROM_LIDAR = np.diag([1., -1., 1.])
OPTICAL_FROM_CARLA.setflags(write=False)
RH_FROM_LIDAR.setflags(write=False)


def proper_rotation(rotation: np.ndarray) -> bool:
    r = np.asarray(rotation, dtype=float)
    return (r.shape == (3, 3) and np.isfinite(r).all()
            and np.allclose(r.T @ r, np.eye(3), atol=1e-8, rtol=0)
            and bool(np.isclose(np.linalg.det(r), 1, atol=1e-8, rtol=0)))


def rigid(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    r, t = np.asarray(rotation, dtype=float), np.asarray(translation, dtype=float)
    if not proper_rotation(r) or t.shape != (3,) or not np.isfinite(t).all():
        raise ValueError('Expected a proper rotation and finite three-element translation')
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = r, t
    return matrix


def parts(matrix: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    t = np.asarray(matrix, dtype=float)
    if (t.shape != (4, 4) or not np.array_equal(t[3], [0, 0, 0, 1])
            or not proper_rotation(t[:3, :3]) or not np.isfinite(t[:3, 3]).all()):
        raise ValueError('Invalid homogeneous rigid transform')
    return t[:3, :3], t[:3, 3]


def inverse(matrix: np.ndarray) -> np.ndarray:
    r, t = parts(matrix)
    return rigid(r.T, -(r.T @ t))


def compose(a_from_b: np.ndarray, b_from_c: np.ndarray) -> np.ndarray:
    parts(a_from_b)
    parts(b_from_c)
    return a_from_b @ b_from_c


def apply(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    r, t = parts(matrix)
    xyz = np.asarray(points, dtype=float)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError('Expected an N × 3 point array')
    return xyz @ r.T + t


def carla_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Reconstruct CARLA Transform::GetMatrix rotation from Euler degrees."""
    x, y, z = np.deg2rad([-roll, -pitch, yaw])
    a, b, c = np.cos([x, y, z])
    p, q, s = np.sin([x, y, z])
    rx = np.array([[1, 0, 0], [0, a, -p], [0, p, a]])
    ry = np.array([[b, 0, q], [0, 1, 0], [-q, 0, b]])
    rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return rz @ ry @ rx


def from_carla_pose(pose: dict) -> np.ndarray:
    return rigid(carla_rotation(pose['roll'], pose['pitch'], pose['yaw']),
                 np.array([pose[key] for key in ('x', 'y', 'z')]))

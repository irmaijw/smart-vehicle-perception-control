# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Numerically stable planar constant-velocity filter."""

from math import isfinite

import numpy as np

H = np.eye(2, 4)


class KalmanCV:
    def __init__(self, position: np.ndarray, sigma: float, velocity_sigma: float):
        self.x = np.array([*position, 0., 0.], dtype=float)
        if self.x.shape != (4,) or not np.isfinite(self.x).all() or min(sigma, velocity_sigma) <= 0:
            raise ValueError('Invalid initial Kalman state')
        self.p = np.diag([sigma**2]*2 + [velocity_sigma**2]*2)

    def predict(self, dt: float, acceleration_std: float) -> None:
        if not isfinite(dt) or dt <= 0 or not isfinite(acceleration_std) or acceleration_std <= 0:
            raise ValueError('Invalid Kalman prediction interval or noise')
        f = np.eye(4)
        f[:2, 2:] = dt*np.eye(2)
        g = np.vstack((.5*dt**2*np.eye(2), dt*np.eye(2)))
        self.x = f @ self.x
        self.p = f @ self.p @ f.T + acceleration_std**2*(g @ g.T)
        self.p = (self.p+self.p.T)/2

    def innovation(self, position: np.ndarray, sigma: float) -> tuple[np.ndarray, np.ndarray]:
        if not isfinite(sigma) or sigma <= 0 or not np.isfinite(position).all():
            raise ValueError('Invalid Kalman measurement')
        return position-H @ self.x, H @ self.p @ H.T + sigma**2*np.eye(2)

    def update(self, position: np.ndarray, sigma: float) -> None:
        residual, covariance = self.innovation(position, sigma)
        gain = np.linalg.solve(covariance, H @ self.p).T
        self.x += gain @ residual
        residual_map = np.eye(4)-gain @ H
        self.p = residual_map @ self.p @ residual_map.T + sigma**2*(gain @ gain.T)
        self.p = (self.p+self.p.T)/2

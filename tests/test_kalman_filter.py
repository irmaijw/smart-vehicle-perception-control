# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Kalman state, time intervals, innovation and covariance stability."""

import numpy as np
import pytest
from src.tracking.kalman_filter import KalmanCV


def test_cv_with_variable_dt_and_noise():
    k=KalmanCV(np.array([0.,0.]),.3,4)
    t=0.
    for i,dt in enumerate([.05,.2,.1]*20):
        k.predict(dt,1.)
        t+=dt
        if i%4!=0:
            k.update(np.array([2*t+.03*np.sin(i),0]),.3)
        assert np.allclose(k.p,k.p.T) and np.linalg.eigvalsh(k.p).min()>=-1e-10
    assert k.x[2]==pytest.approx(2,abs=.15)


def test_missing_update_and_bad_time():
    k=KalmanCV(np.zeros(2),.2,3)
    prior=k.p.copy()
    k.predict(.2,2.)
    assert k.p[0,0]>prior[0,0]
    with pytest.raises(ValueError):
        k.predict(0,1)

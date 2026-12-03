# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Independent metric denominators and identity bookkeeping."""

import pytest
from src.fusion.distance_estimation import error_metrics
from src.tracking.metrics import continuity


def test_metric_definitions():
    metrics=error_metrics([-1,2])
    assert metrics['mae']==1.5 and metrics['bias']==.5
    assert metrics['rmse']==pytest.approx((2.5)**.5)
    assert error_metrics([])['mae'] is None
    assert continuity([None,1,1,None,2])==dict(eligible=5,covered=3,identity_switches=1,fragments=1,coverage=.6)

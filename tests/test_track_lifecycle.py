# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Confirmation, dropout, age, expiry and late measurement behavior."""

import pytest
from src.tracking.multi_object_tracker import MultiObjectTracker
from test_tracking_association import C,obj,update


def test_interruption_and_reacquisition():
    tracker=MultiObjectTracker(C)
    a,=update(tracker,1,[obj(1,10)])
    assert a.state=='tentative'
    update(tracker,2,[obj(2,10)])
    b,=update(tracker,3,[obj(3,10)])
    assert b.state=='confirmed'
    c,=update(tracker,4,health=('lidar',))
    assert c.predicted_only and not c.measurement_valid and c.position_std_m[0]>b.position_std_m[0]
    assert c.sensor_health==('lidar',) and c.measurement_age_s==pytest.approx(.1)
    d,=update(tracker,6,[obj(6,10)])
    assert d.track_id==a.track_id and not d.predicted_only
    assert update(tracker,15,health=('rgb',))==[]
    e,=update(tracker,16,[obj(16,10)])
    assert e.track_id!=a.track_id
    with pytest.raises(ValueError):
        update(tracker,16)

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Regression checks for emergency hold, stale inputs and exact-frame buffering."""

from pathlib import Path

import numpy as np

from src.control.controller import Controller, Obstacle, Perception, Settings, State
from src.control.dashboard import compose, front_view
from src.sensors.measurement import Measurement
from src.sensors.synchronizer import Synchronizer


def test_emergency_holds_through_outage_and_releases():
    ctrl=Controller(Settings.load(Path('configs/control.yaml')))
    obstacle=Obstacle(1,'car',3.5,0.,4.,.25,1.,True)
    emergency=ctrl.step(1.,4.,2.,Perception(1.,True,False,(obstacle,)),lambda _:0.)
    outage=ctrl.step(1.1,3.,2.,Perception(None,False,False),lambda _:0.)
    released=ctrl.step(1.6,0.,2.,Perception(1.6,True,False),lambda _:0.)
    assert emergency.state==State.EMERGENCY
    assert emergency.brake==outage.brake==1. and emergency.throttle==outage.throttle==0.
    assert released.state==State.CRUISE and 0.<=released.throttle<=1.


def test_missing_frame_cannot_take_data_from_next_frame():
    sync=Synchronizer(('rgb',),4,10)
    sync.push('rgb',Measurement(11,1.1,{},None))
    missing=sync.collect(10,1.,0.,0.,.001)
    assert not missing.valid and missing.missing==('rgb',)
    assert sync.collect(11,1.1,0.,0.,.001).valid


def test_dashboard_images_do_not_mutate_acquisition():
    rgb = np.full((480, 640, 3), (20, 60, 100), dtype=np.uint8)
    original = rgb.copy()
    front = front_view(rgb, [], [], None)
    dashboard = compose(front, front, front, 800, 600, ['Control telemetry'])
    dashboard[:] = 0
    np.testing.assert_array_equal(rgb, original)
    assert front[0, 0].tolist() == [100, 60, 20]

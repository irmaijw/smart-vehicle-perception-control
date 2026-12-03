# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Offline controller and dashboard checks."""

from pathlib import Path

import numpy as np
import pytest

from src.control.controller import Controller, Obstacle, Perception, Settings, SpeedPI, State, stopping_distance, ttc_seconds
from src.control.dashboard import Dashboard, compose, fit, front_view
from src.control.route import cross_track_distance, lateral_at, steering

CFG=Settings.load(Path('configs/control.yaml'))


def test_ttc_and_stopping():
    assert ttc_seconds(0.,0.)==0
    assert ttc_seconds(10.,0.)==float('inf')
    assert ttc_seconds(10.,2.)==5
    assert stopping_distance(5.,.2,5.)==3.5
    with pytest.raises(ValueError):
        stopping_distance(1.,1.,0.)


def test_acc_and_aeb_ignore_adjacent_and_predicted_tracks():
    ctrl=Controller(CFG)
    adjacent=Obstacle(1,'car',3.,4.,5.,.1,1.,True)
    stale=Obstacle(2,'car',3.,0.,5.,.1,1.,False)
    car=Obstacle(3,'car',12.,0.,2.,.1,1.,True)
    result=ctrl.step(1.,5.,2.,Perception(1.,True,False,(adjacent,stale,car)),lambda _:0.)
    assert result.state==State.FOLLOWING and result.lead_id==3
    closer=Obstacle(3,'car',4.,0.,5.,.1,1.1,True)
    result=ctrl.step(1.1,5.,2.,Perception(1.1,True,False,(closer,)),lambda _:0.)
    assert result.state==State.EMERGENCY and result.brake==1 and result.throttle==0


def test_anti_windup_and_missing_sensor():
    pi=SpeedPI(CFG)
    assert all(pi.update(30.,.1)==CFG.accel_limit for _ in range(20))
    assert pi.integral==0.
    ctrl=Controller(CFG)
    for tick in range(3):
        result=ctrl.step(tick*.1,2.,2.,Perception(None,False,False),lambda _:0.)
        assert result.throttle==0 and result.brake>0
    assert result.state==State.DEGRADED


def test_stale_and_unresolved():
    ctrl=Controller(CFG)
    assert ctrl.step(1.,1.,2.,Perception(.4,True,False),lambda _:0.).state==State.CAUTION
    assert ctrl.step(1.1,1.,2.,Perception(1.1,True,True),lambda _:0.).throttle==0


def test_numpy_perception_produces_native_actuators():
    from src.simulation.vehicle_manager import Actuators
    lead=Obstacle(1,'car',np.float64(12),np.float64(0),np.float64(.7),np.float64(.25),1.,True)
    result=Controller(CFG).step(1.1,2.,2.,Perception(1.,True,False,(lead,)),lambda _:0.)
    assert isinstance(Actuators(result.throttle,result.brake).throttle,float)


def test_steering_and_layout():
    route=np.array([[0.,0.,0.],[3.,1.,0.],[8.,2.,0.]])
    assert lateral_at(route,3.)==1.
    assert 0<steering(route,0.,.1,CFG)<=.12
    frame=np.zeros((480,640,3),np.uint8)
    image,offset,scale=fit(frame,960,540)
    assert image.shape[:2]==(540,720) and offset==(120,0) and scale==1.125
    assert compose(frame,frame,frame,1280,720,['Phase 6']).shape==(720,1280,3)


def test_cross_track_uses_segments_not_waypoint_spacing():
    route=np.array([[0.,0.,0.],[4.,0.,0.],[8.,1.,0.]])
    assert cross_track_distance(route,np.array([2.,.5,0.]))==pytest.approx(.5)


def test_dashboard_close_requests_run_cleanup():
    dashboard=object.__new__(Dashboard)
    dashboard.closed=False
    dashboard.close()
    assert dashboard.closed
    rgb=np.full((480,640,3),[20,60,100],np.uint8)
    assert front_view(rgb,[],[],None)[0,0].tolist()==[100,60,20]

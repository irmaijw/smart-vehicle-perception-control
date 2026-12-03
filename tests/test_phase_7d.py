# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Tests for conservative evidence and direction-constrained junction geometry."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from scripts.phase_7d_live import Route
from scripts.phase_7d_occupancy import Occupancy, estimate
from scripts.phase_7d_replay import target_label
from src.sensors.measurement import Measurement


def packet(points):
    return Measurement(7,1.,{},np.asarray(points,dtype=float).reshape(-1,4))


def test_ground_empty_and_isolated_returns_stay_unknown():
    for sample in (packet([]),packet([[6.,0.,0.,1.]]*4),packet([[6.,0.,.8,1.]]*2),
                   packet([[6.,3.,.8,1.]]*4),packet([[17.,0.,.8,1.]]*4)):
        assert estimate(sample,7,1.1,np.eye(4)).state==Occupancy.UNKNOWN


def test_occupied_evidence_requires_fresh_exact_frame():
    cloud=packet([[6.,.1,.9,1.],[6.02,.1,.91,1.],[6.03,.11,.91,1.]])
    assert estimate(cloud,7,1.1,np.eye(4)).state==Occupancy.OCCUPIED
    for sample,frame,now in [(None,7,1.1),(cloud,8,1.1),(cloud,7,1.4),(cloud,7,.9)]:
        assert estimate(sample,frame,now,np.eye(4)).state==Occupancy.UNKNOWN


def test_independent_reference_keeps_occluded_cuboid_occupied():
    actor=dict(annotation=dict(class_name='person',ignored=True),
               actor_corners_ego_m=[[x,y,z] for x in (5.,5.5) for y in (-.15,.15) for z in (0.,1.8)])
    assert target_label([actor],1,True)==(Occupancy.OCCUPIED,['person'])
    assert target_label([],1,True)==(Occupancy.UNKNOWN,[])


def test_junction_foreign_heading_cannot_override_current_route():
    def waypoint(x,y):
        return SimpleNamespace(transform=SimpleNamespace(location=SimpleNamespace(x=x,y=y)),lane_width=4.)
    route=Route([waypoint(0.,0.),waypoint(3.,0.),waypoint(6.,0.),waypoint(6.,3.),waypoint(6.,6.)])
    match=route.nearest((5.8,.5),0.,5.,3.,4.)
    assert match[1]==pytest.approx(.5)
    assert match[4]==0.

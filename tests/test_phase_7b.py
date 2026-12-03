# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Regression tests for continuous map steering and Phase 7B evaluation."""
from pathlib import Path

import numpy as np
import pytest

from scripts.phase_7b_calibration import conditions
from scripts.phase_7b_report import fault_metrics, lane_pass
from src.control.controller import Settings
from src.control.route import continuous_steering

CFG = Settings.load(Path('configs/control.yaml'))


def test_continuous_steering_is_sampling_invariant_on_straight_line():
    coarse = np.array([[0., .4, 0.], [2., .4, 0.], [8., .4, 0.]])
    dense = np.array([[x, .4, 0.] for x in np.arange(0., 8.01, .5)])
    request = continuous_steering(coarse, np.eye(4), 5., 0., .1, CFG)
    assert request > 0
    assert continuous_steering(dense,np.eye(4),5.,0.,.1,CFG) == pytest.approx(request)
    coarse[:,1] *= -1
    assert continuous_steering(coarse,np.eye(4),5.,0.,.1,CFG) == pytest.approx(-request)


def test_footprint_can_fail_while_center_metrics_pass():
    evidence = dict(lateral_rmse_m=.20,max_lateral_m=.4,sidewalk_frames=0,footprint_outside_frames=0)
    assert lane_pass(evidence)
    assert not lane_pass(dict(evidence,sidewalk_frames=1))
    assert not lane_pass(dict(evidence,footprint_outside_frames=1))


def test_fault_protocol_retains_missed_non_faulted_bundle():
    rows = []
    for index in range(85):
        active = 39 <= index < 47
        rows.append(dict(frame=str(index+1),source_frame=str(index),sync='False' if index==1 else 'True',
                         state='DEGRADED' if active and index>=41 else 'CRUISE',health='rgb' if active else '',
                         applied_throttle='0',applied_brake='0.4' if active else '0',
                         fresh_tracks='0',predicted_only_tracks='1' if active else '0'))
    result = fault_metrics(rows,'rgb')
    assert result['status']=='PASS' and not result['original_sync_pass'] and result['response_ticks']==2
    rows[40]['sync']='False'
    assert fault_metrics(rows,'rgb')['status']=='FAIL'


def test_calibration_matrix_pairs_both_signs_and_axes_without_combining_offsets():
    entries=list(conditions())
    for axis in ('pitch','yaw'):
        assert {item[1] for item in entries if item[0]==axis}=={-5,-3,-2,-1,1,2,3,5}
    assert all(not any(angles) or not any(shift) for _,_,angles,shift in entries)

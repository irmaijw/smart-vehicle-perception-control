# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Regression checks for Phase 7C stop evidence and conservative recovery."""
from pathlib import Path

from scripts.phase_7c_report import stop_runs, summarize_stops
from src.control.controller import Controller, Perception, Settings, State


def test_unknown_corridor_detection_never_becomes_clear_only_with_time():
    controller=Controller(Settings.load(Path('configs/control.yaml')))
    for i in range(1,31):
        time=i*.1
        decision=controller.step(time,0.,2.,Perception(time-.1,True,True,()),lambda _:0.)
        assert decision.state==State.CAUTION and decision.throttle==0.
    restored=controller.step(3.1,0.,2.,Perception(3.,True,False,()),lambda _:0.)
    assert restored.state==State.CRUISE
    for i in range(32,37):
        time=i*.1
        restored=controller.step(time,0.,2.,Perception(time-.1,True,False,()),lambda _:0.)
    assert restored.throttle>0.


def test_stop_analysis_preserves_frame_bounds_and_does_not_infer_hazard():
    row=dict(frame='1',speed_mps='0',reason='corridor_object_without_fresh_range',state='CAUTION',
             target_speed='0',applied_throttle='0',applied_brake='.24',measurement_age='.1',gap='',
             eval_gap_m='',lead_id='')
    rows=[dict(row,frame=str(i)) for i in range(1,21)]
    rows.append(dict(row,frame='21',speed_mps='.11',state='CRUISE'))
    assert [(a,b) for a,b,_ in stop_runs(rows)]==[(0,19)]
    episodes, frames=summarize_stops('test',rows)
    assert episodes[0]['duration_s']==2 and episodes[0]['post_state']=='CRUISE'
    assert episodes[0]['actual_hazard_relation']=='UNVERIFIED'
    assert not frames

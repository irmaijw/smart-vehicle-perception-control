# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Regression coverage for Phase 7 configuration, missing metrics and live gates."""
from scripts.phase_7_report import assess, gate, mean_absolute
from scripts.phase_7_validation import Evaluation, manifest


def test_frozen_scenario_matrix_has_three_unique_runs_per_case():
    matrix = manifest()
    assert matrix == manifest()
    assert len(matrix) == len({row['run'] for row in matrix}) == 27
    for i in range(1,10):
        assert {row['seed'] for row in matrix if row['category']==i} == {42,43,47}


def test_camera_and_lidar_faults_are_independent_and_bounded():
    audit = object.__new__(Evaluation)
    for category,channel in [(6,'rgb'),(7,'lidar')]:
        audit.spec = {'category':category}
        assert [audit.injection(i) for i in (39,40,47,48)] == [None,channel,channel,None]


def test_missing_samples_never_pass_metric_gate():
    assert mean_absolute([{'x':''},{}],'x') is None
    assert mean_absolute([{'x':'-1'},{'x':'2'}],'x') == 1.5
    assert gate(1.5,lambda x:x<=1.5)
    assert not gate(None,lambda x:x<=1.5)


def test_unexecuted_and_blocked_runs_are_distinct():
    spec = manifest()[0]
    assert assess(spec,{},[],[])[0]['status'] == 'NOT RUN'
    result, checks = assess(spec,{'status':'BLOCKED','error':'cleanup timeout'},[],[])
    assert result['status'] == 'BLOCKED' and result['error'] == 'cleanup timeout'
    assert not checks

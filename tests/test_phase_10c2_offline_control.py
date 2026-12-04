# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
import pytest

from scripts.phase_10c2_offline_control import (
    DEVELOPMENT, HOLDOUT, ROOT, Body, applied_conflict, run, simulate,
)
from src.control import controller
from src.simulation.vehicle_manager import Actuators

SETTINGS = controller.Settings.load(ROOT / 'configs/control.yaml')


def test_plant_stops_within_step_without_reversing():
    body = Body(0., 1.)
    body.advance(-2., 1.)
    assert body.speed == 0.
    assert body.position == pytest.approx(.25)


def test_cruise_and_following_holdout_use_production_controller():
    cases = tuple(case for case in DEVELOPMENT + HOLDOUT if case.name in ('cruise', 'rolling_cruise', 'slower_holdout'))
    metrics, traces = run(SETTINGS, controller, cases)
    assert all(row['status'] == 'PASS' for row in metrics)
    assert all(row['overshoot_pct'] <= 10 for row in metrics if row['overshoot_pct'] is not None)
    assert traces['cruise'] == simulate(cases[0], SETTINGS, controller)
    assert next(row for row in metrics if row['scenario'] == 'slower_holdout')['tail_headway_error_m'] < .5


def test_fault_and_aeb_paths_keep_safety_arbitration_and_actuator_delay():
    cases = tuple(case for case in DEVELOPMENT + HOLDOUT if case.name in
                  ('old_corridor_range', 'camera_interruption', 'stationary_inside_envelope'))
    metrics, _ = run(SETTINGS, controller, cases)
    assert all(row['status'] == 'PASS' and row['collisions'] == 0 for row in metrics)
    stale, aeb, interruption = (next(row for row in metrics if row['scenario'] == name) for name in
                                ('old_corridor_range', 'stationary_inside_envelope', 'camera_interruption'))
    assert stale['invalid_states'] == {'CAUTION': 39}
    assert interruption['invalid_states']['SAFE_STOP'] > 0
    assert aeb['full_brake_delay_s'] == pytest.approx(.1)
    assert aeb['modeled_stop_margin_m'] > 0.


def test_stale_adjacent_range_does_not_block_cruise_or_supersede_fresh_aeb():
    adjacent = controller.Obstacle(1, 'car', 5., 4., 4., .1, .5, True)
    stale_in_lane = controller.Obstacle(2, 'car', 5., 0., 4., .1, .5, True)
    fresh = controller.Obstacle(3, 'car', 4., 0., 5., .1, 1., True)
    for obstacles, state in (((adjacent,), controller.State.CRUISE),
                             ((stale_in_lane, fresh), controller.State.EMERGENCY),
                             ((stale_in_lane,), controller.State.CAUTION)):
        result = controller.Controller(SETTINGS).step(
            1., 4., 2.2, controller.Perception(1., True, False, obstacles), lambda _: 0.)
        assert result.state == state


def test_actuator_boundary_preserves_brake_and_drops_conflicting_throttle():
    result = applied_conflict(Actuators)
    assert result['passed']
    assert result['applied_throttle'] == 0
    assert result['applied_brake'] == pytest.approx(.6)

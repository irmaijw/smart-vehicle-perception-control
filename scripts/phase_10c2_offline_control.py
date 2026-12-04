# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Deterministic longitudinal plant and frozen Phase 10C.2 evaluation."""
import argparse
import csv
import json
import subprocess
import sys
from collections import Counter, deque
from dataclasses import asdict, dataclass
from pathlib import Path
from types import ModuleType

from src.control.controller import Settings, clip

ROOT = Path(__file__).resolve().parents[1]
BASE = '281d3b4030323fc32b6473828af657f87bc29766'
NAME = 'phase_10c2'
FRONT = 2.2
SPEED_LIMIT = 2 / 3.6
OVERSHOOT_LIMIT = .10


@dataclass(frozen=True)
class Scenario:
    name: str
    split: str = 'development'
    duration: float = 24.
    dt: float = .1
    ego_speed: float = 0.
    lead_speed: float = 0.
    gap: float | None = None
    maneuver: tuple[float, float, float] | None = None  # start, acceleration, end
    fault: tuple[float, float, str] | None = None
    latency: float = .1
    actuator_delay: float = .1
    brake_limit: float = 5.
    require_aeb: bool = False


DEVELOPMENT = (
    Scenario('cruise'),
    Scenario('follow', ego_speed=4., lead_speed=2.5, gap=13.),
    Scenario('lead_accelerates', ego_speed=3., lead_speed=2., gap=8., maneuver=(5., .65, 9.)),
    Scenario('lead_brakes', ego_speed=5., lead_speed=4.8, gap=8.5, maneuver=(3., -7., 5.), require_aeb=True),
    Scenario('stationary', ego_speed=5., gap=11., require_aeb=True),
    Scenario('stationary_inside_envelope', ego_speed=5., gap=4.8, require_aeb=True),
    Scenario('lidar_interruption', ego_speed=4., fault=(5., 9., 'lidar')),
    Scenario('stale_packet', ego_speed=4., fault=(5., 9., 'stale')),
    Scenario('old_corridor_range', ego_speed=4., lead_speed=2.8, gap=12., fault=(5., 9., 'old_range')),
)
HOLDOUT = (
    Scenario('rolling_cruise', 'holdout', dt=.08, ego_speed=2.2, latency=.14, actuator_delay=.14),
    Scenario('slower_holdout', 'holdout', ego_speed=4.3, lead_speed=2.9, gap=14., brake_limit=4.5),
    Scenario('braking_holdout', 'holdout', ego_speed=5., lead_speed=4.4, gap=10., maneuver=(2.5, -6., 4.),
             latency=.14, actuator_delay=.14, brake_limit=4.5, require_aeb=True),
    Scenario('stationary_holdout', 'holdout', ego_speed=4.6, gap=13., latency=.14, actuator_delay=.14,
             brake_limit=4.5, require_aeb=True),
    Scenario('camera_interruption', 'holdout', ego_speed=4.6, fault=(6., 10., 'camera'), latency=.14),
    Scenario('old_range_holdout', 'holdout', ego_speed=4.2, lead_speed=3.1, gap=13.,
             fault=(6., 10., 'old_range'), latency=.14, brake_limit=4.5),
)


@dataclass
class Body:
    position: float
    speed: float

    def advance(self, acceleration, dt):
        moving = min(dt, -self.speed / acceleration) if acceleration < 0 else dt
        self.position += self.speed * moving + .5 * acceleration * moving**2
        self.speed = max(0., self.speed + acceleration * dt)


class Sensor:
    """Sample bumper coordinates, then release synthetic packets after transport delay."""

    def __init__(self, types, delay):
        self.types = types
        self.delay = delay
        self.pending = deque()
        self.last = types.Perception(None, False, False)
        self.last_range = None

    def sample(self, time, ego, lead, fault):
        if fault == 'stale':
            return
        if fault in ('camera', 'lidar'):
            packet = self.types.Perception(time, False, False)
        else:
            obstacles = ()
            if lead is not None:
                if fault != 'old_range':
                    self.last_range = self.types.Obstacle(
                        1, 'car', round(lead.position - ego.position + FRONT, 2), 0.,
                        round(ego.speed - lead.speed, 2), .05, time, True)
                if self.last_range is not None:
                    obstacles = (self.last_range,)
            packet = self.types.Perception(time, True, False, obstacles)
        self.pending.append((time + self.delay, packet))

    def read(self, time):
        while self.pending and self.pending[0][0] <= time + 1e-9:
            _, self.last = self.pending.popleft()
        return self.last


def simulate(scenario, settings, types):
    if not .02 <= scenario.dt <= .1 or not 0 < scenario.duration <= 60:
        raise ValueError('Scenario must fit the bounded offline step and duration')
    ctrl = types.Controller(settings)
    sensor = Sensor(types, scenario.latency)
    ego = Body(0., scenario.ego_speed)
    lead = None if scenario.gap is None else Body(scenario.gap, scenario.lead_speed)
    commands = deque()
    applied = (0., 0.)
    history = []
    for step in range(round(scenario.duration / scenario.dt) + 1):
        now = round(step * scenario.dt, 9)
        fault = (scenario.fault[2] if scenario.fault and scenario.fault[0] <= now < scenario.fault[1]
                 else None)
        sensor.sample(now, ego, lead, fault)
        data = sensor.read(now)
        decision = ctrl.step(now, ego.speed, FRONT, data, lambda _: 0.)
        commands.append((now + scenario.actuator_delay, (decision.throttle, decision.brake)))
        while commands and commands[0][0] <= now + 1e-9:
            _, applied = commands.popleft()
        throttle, brake = applied
        acceleration = settings.accel_limit * clip(throttle, 0., 1.) - scenario.brake_limit * clip(brake, 0., 1.)
        gap = None if lead is None else lead.position - ego.position
        stale = data.captured_at is None or now - data.captured_at > settings.max_age_s
        old_range = any(now - obstacle.measured_at > settings.max_age_s for obstacle in data.obstacles)
        history.append(dict(time=now, speed=ego.speed, position=ego.position,
                            lead_speed=lead.speed if lead else None, gap=gap,
                            relative_velocity=ego.speed - lead.speed if lead else None,
                            desired_gap=decision.desired_gap, target=decision.target_speed,
                            state=decision.state.value, reason=decision.reason,
                            throttle=decision.throttle, brake=decision.brake,
                            applied_throttle=throttle, applied_brake=brake, acceleration=acceleration,
                            invalid_input=not data.healthy or stale or old_range, sensor_fault=fault))
        if gap is not None and gap <= 0:
            break
        ego.advance(acceleration, scenario.dt)
        if lead is not None:
            a = (scenario.maneuver[1] if scenario.maneuver and scenario.maneuver[0] <= now < scenario.maneuver[2]
                 else 0.)
            lead.advance(a, scenario.dt)
    return history


def summarize(scenario, settings, rows):
    gaps = [r['gap'] for r in rows if r['gap'] is not None]
    tail = [r for r in rows if r['time'] >= scenario.duration - 4]
    cruise = scenario.gap is None and scenario.fault is None
    emergency = [r for r in rows if r['state'] == 'EMERGENCY_BRAKING']
    invalid = [r for r in rows if r['invalid_input']]
    first_brake = next((r['time'] for r in rows if emergency and r['time'] >= emergency[0]['time']
                        and r['applied_brake'] == 1.), None)
    recovery = next((r['time'] - scenario.fault[1] for r in rows
                     if scenario.fault and r['time'] >= scenario.fault[1] and not r['invalid_input']
                     and r['state'] in ('CRUISE', 'FOLLOWING')), None)
    speed_error = abs(sum(r['speed'] for r in tail) / len(tail) - settings.cruise_mps) if cruise and tail else None
    overshoot = max(0., max(r['speed'] for r in rows) / settings.cruise_mps - 1.) if cruise else None
    steady_gap = [r['gap'] - r['desired_gap'] for r in tail if r['gap'] is not None
                  and r['state'] == 'FOLLOWING']
    fault_invalid = [r for r in invalid if scenario.fault and r['time'] >= scenario.fault[0]]
    violations = sum(not (0 <= r['throttle'] <= 1 and 0 <= r['brake'] <= 1) for r in rows)
    conflicts = sum(r['throttle'] > 0 and r['brake'] > 0 for r in rows)
    unsafe = sum(r['throttle'] > 0 or r['brake'] <= 0 for r in invalid)
    collision = int(bool(gaps and min(gaps) <= 0))
    hazard_time = scenario.maneuver[0] if scenario.maneuver else scenario.fault[0] if scenario.fault else 0.
    hazard = next((r for r in rows if r['time'] >= hazard_time), rows[-1])
    # Demonstrate that an immediate commanded stop can fit even if the lead freezes.
    request_delay = scenario.latency + scenario.actuator_delay + scenario.dt
    speed = hazard['speed']
    stop = (speed * request_delay + .5 * settings.accel_limit * request_delay**2
            + (speed + settings.accel_limit * request_delay)**2 / (2 * scenario.brake_limit))
    passed = (not (violations or conflicts or unsafe or collision)
              and (not cruise or (speed_error is not None and speed_error <= SPEED_LIMIT
                                  and overshoot <= OVERSHOOT_LIMIT))
              and (not scenario.require_aeb or bool(emergency) and first_brake is not None)
              and (scenario.fault is None or bool(fault_invalid) and recovery is not None))
    return dict(scenario=scenario.name, split=scenario.split, status='PASS' if passed else 'FAIL',
                speed_error_kmh=speed_error * 3.6 if speed_error is not None else None,
                overshoot_pct=overshoot * 100 if overshoot is not None else None,
                min_gap_m=min(gaps) if gaps else None,
                tail_headway_error_m=sum(steady_gap) / len(steady_gap) if steady_gap else None,
                aeb_first_s=emergency[0]['time'] if emergency else None, aeb_full_brake_s=first_brake,
                full_brake_delay_s=first_brake - emergency[0]['time'] if first_brake is not None else None,
                modeled_stop_margin_m=hazard['gap'] - stop if hazard['gap'] is not None else None,
                peak_deceleration_mps2=max(-r['acceleration'] for r in rows),
                collisions=collision, conflicts=conflicts, bound_violations=violations,
                unsafe_invalid_commands=unsafe, invalid_states=dict(Counter(r['state'] for r in fault_invalid)),
                recovery_after_fault_s=recovery)


def baseline_module(path='src/control/controller.py'):
    source = subprocess.check_output(
        ['git', 'show', f'{BASE}:{path}'], cwd=ROOT, text=True)
    name = 'src.simulation._phase_10c2_baseline_actuators' if path.endswith('vehicle_manager.py') else (
        '_phase_10c2_baseline_controller')
    module = ModuleType(name)
    sys.modules[name] = module
    exec(compile(source, f'{BASE}:{path}', 'exec'), module.__dict__)
    return module


def run(settings, types, cases):
    traces = {scenario.name: simulate(scenario, settings, types) for scenario in cases}
    return [summarize(scenario, settings, traces[scenario.name]) for scenario in cases], traces


def applied_conflict(actuators):
    from types import SimpleNamespace

    commands = []
    actuators(.4, .6).apply(SimpleNamespace(apply_control=commands.append))
    command, = commands
    return dict(requested_throttle=.4, requested_brake=.6, applied_throttle=command.throttle,
                applied_brake=command.brake,
                passed=command.throttle == 0 and abs(command.brake - .6) <= 1e-6)


def write_evidence(cases, baseline, candidate, baseline_traces, candidate_traces):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from src.simulation.vehicle_manager import Actuators

    root = ROOT / 'results'
    base_actuators = baseline_module('src/simulation/vehicle_manager.py').Actuators
    arbitration = {'baseline': applied_conflict(base_actuators), 'candidate': applied_conflict(Actuators)}
    evidence = {
        'baseline_commit': BASE, 'fixtures': [asdict(case) for case in cases],
        'limits': {'steady_state_error_kmh': SPEED_LIMIT * 3.6, 'overshoot_pct': OVERSHOOT_LIMIT * 100,
                   'conflicts': 0, 'boundary_violations': 0, 'collisions': 0, 'unsafe_invalid_commands': 0},
        'baseline': baseline, 'candidate': candidate, 'actuator_conflict_probe': arbitration,
    }
    (ROOT / 'reports' / f'{NAME}_offline_control_validation.json').write_text(
        json.dumps(evidence, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    rows = [dict(implementation=name, **row) for name, values in (
        ('baseline', baseline), ('candidate', candidate)) for row in values]
    rows.extend(dict(implementation=name, scenario='actuator_conflict', split='boundary',
                     status='PASS' if result['passed'] else 'FAIL', **result)
                for name, result in arbitration.items())
    with (root / f'{NAME}_scenario_validation.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(key for row in rows for key in row)))
        writer.writeheader()
        writer.writerows(dict(row, **({'invalid_states': json.dumps(row['invalid_states'])}
                                       if 'invalid_states' in row else {})) for row in rows)

    plots = (
        ('speed_tracking', 'cruise', 'Empty-road cruise', [('speed', 'Ego speed (m/s)')]),
        ('acc_following', 'follow', 'Following a slower vehicle', [('gap', 'Bumper gap (m)')]),
        ('aeb_response', 'stationary_inside_envelope', 'Stationary obstacle inside the AEB envelope',
         [('speed', 'Ego speed (m/s)'), ('applied_brake', 'Applied brake'), ('gap', 'Bumper gap (m)')]),
        ('sensor_interruption', 'lidar_interruption', 'LiDAR interruption and recovery',
         [('throttle', 'Requested throttle'), ('brake', 'Requested brake'), ('speed', 'Ego speed (m/s)')]),
    )
    for name, scenario, title, metrics in plots:
        fig, axes = plt.subplots(len(metrics), 1, figsize=(8, 2.3 * len(metrics) + 1),
                                 sharex=True, squeeze=False, layout='constrained')
        for axis, (key, label) in zip(axes[:, 0], metrics, strict=True):
            for group, source, color, style in (
                    ('Baseline', baseline_traces, '#687580', '--'),
                    ('Candidate', candidate_traces, '#005f82', '-')):
                trace = source[scenario]
                axis.plot([r['time'] for r in trace], [r[key] for r in trace],
                          color=color, linestyle=style, label=group)
            trace = candidate_traces[scenario]
            if name == 'speed_tracking':
                axis.axhline(trace[-1]['target'], color='#5e8125', alpha=.8, label='Target speed')
            if name == 'acc_following':
                axis.plot([r['time'] for r in trace], [r['desired_gap'] for r in trace],
                          color='#5e8125', alpha=.8, label='Candidate desired headway gap')
            if name == 'sensor_interruption':
                fault = next(case.fault for case in cases if case.name == scenario)
                axis.axvspan(fault[0], fault[1], color='#bd652c', alpha=.13, label='LiDAR interruption')
            axis.set_ylabel(label)
            axis.grid(alpha=.2)
        axes[0, 0].legend(loc='best', fontsize=8)
        axes[-1, 0].set_xlabel('Simulation time (s)')
        fig.suptitle(title)
        fig.savefig(root / f'{NAME}_{name}.png', dpi=150)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline-development', action='store_true')
    args = parser.parse_args()
    from src.control import controller

    settings = Settings.load(ROOT / 'configs/control.yaml')
    cases = DEVELOPMENT if args.baseline_development else DEVELOPMENT + HOLDOUT
    base, baseline_traces = run(settings, baseline_module(), cases)
    if args.baseline_development:
        print(json.dumps(base, indent=2))
        return
    candidate, candidate_traces = run(settings, controller, cases)
    write_evidence(cases, base, candidate, baseline_traces, candidate_traces)


if __name__ == '__main__':
    main()

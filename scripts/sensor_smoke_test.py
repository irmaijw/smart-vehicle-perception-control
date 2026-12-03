# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Execute resource-gated Phase 2 CARLA stages and save validation evidence."""

import argparse
from collections import Counter, deque
import csv
from dataclasses import replace
from datetime import datetime, timezone
import json
import logging
from pathlib import Path
import sys
from time import monotonic, perf_counter

from scripts.replay_sensor_data import validate_recording
from scripts.smoke_test import ROOT, resources
from src.sensors.config import PERIODIC, SensorConfig
from src.sensors.measurement import vector
from src.sensors.recorder import Recorder, RecordingLimit
from src.sensors.sensor_manager import SensorManager
from src.sensors.synchronizer import Synchronizer
from src.simulation.carla_client import connect
from src.simulation.config import SimulationConfig
from src.simulation.vehicle_manager import Actuators, VehicleManager
from src.simulation.world_manager import WorldManager

DATA_ROOT = Path(r'C:\Simulators\smart_vehicle_data\phase_2')
STAGES = ('ego', 'rgb', 'lidar', 'gnss_imu', 'combined', 'interruption')
CHANNELS = {
    'ego': (), 'rgb': ('rgb',), 'lidar': ('lidar',), 'gnss_imu': ('gnss', 'imu'),
    'combined': (*PERIODIC, 'collision'), 'interruption': (*PERIODIC, 'collision'),
}
RESOURCE_INTERVAL = 1.0
GIB = 1024**3


class ResourcePressure(RuntimeError):
    """Stop before taking on more simulator work."""


class ResourceGuard:
    def __init__(self, rows: list[dict]) -> None:
        self.rows = rows
        self.start = perf_counter()
        self.last = float('-inf')
        self.low = 0

    def check(self, stage: str, point: str, force: bool = False) -> None:
        if not force and perf_counter() - self.last < RESOURCE_INTERVAL:
            return
        row = resources(self.start, point)
        row['point'] = row.pop('stage')
        row['stage'] = stage
        row['warn_ram'] = row['ram_available_bytes'] < 2 * GIB
        row['warn_vram'] = row['vram_free_mib'] < 512
        self.rows.append(row)
        self.last = perf_counter()
        if row['warn_ram'] or row['warn_vram']:
            logging.warning('%s/%s headroom: %.2f GiB RAM, %d MiB VRAM', stage, point,
                            row['ram_available_bytes'] / GIB, row['vram_free_mib'])
        critical = row['ram_available_bytes'] < GIB or row['vram_free_mib'] < 256
        self.low = self.low + 1 if critical else 0
        if critical and self.low == 1:
            # Pause the workload and confirm pressure without advancing the world.
            from time import sleep
            sleep(RESOURCE_INTERVAL)
            self.check(stage, 'critical_confirmation', True)
        elif self.low >= 2:
            raise ResourcePressure(f'{stage}: sustained RAM or VRAM pressure')


def run_stage(stage, client, sim, config, guard, samples, evidence, *, record_combined=True) -> None:
    names = CHANNELS[stage]
    required = tuple(name for name in names if name in PERIODIC)
    count = config.evaluated_frames if stage == 'combined' else 16
    warmup, pipeline = config.warmup_frames, config.pipeline_frames
    manager = WorldManager(client, replace(sim, max_ticks=max(sim.max_ticks, warmup + count + pipeline + 2)))
    stage_start = perf_counter()
    recorder = None
    sync = None
    remaining = deque()
    missing: Counter = Counter()
    invalid: Counter = Counter()
    stream_counts: Counter = Counter()
    lidar_counts = []
    complete = 0
    encode_time = 0.0
    wait_time = 0.0
    tick_time = 0.0
    first = last = None
    elapsed = None
    injected_frame = None
    evidence.update(status='FAIL', evaluated_frames=0, requested_evaluated_frames=count, warmup_frames=warmup,
                    pipeline_frames=pipeline, sensor_cleanup={}, attached={}, ego={})
    guard.check(stage, 'before_world', True)
    try:
        with manager.session() as world:
            if names and world.get_settings().no_rendering_mode and 'rgb' in names:
                raise RuntimeError('CARLA rendering is disabled')
            vehicles = VehicleManager(world, sim)
            evidence['ego'] = vehicles.evidence
            with vehicles.ego() as ego:
                Actuators(brake=1).apply(ego)
                anchor = manager.tick(world)
                box = ego.bounding_box
                top = box.location.z + box.extent.z
                evidence['ego_geometry_m'] = {'center': vector(box.location), 'extent': vector(box.extent), 'top_z': top}
                for name in ('rgb', 'lidar', 'gnss'):
                    if name in names and config.sensors[name].transform['z'] <= top:
                        raise ValueError(f'{name} mount is not above the ego bounding box')
                guard.check(stage, 'before_attachment', True)
                sync = Synchronizer(required, config.buffer_frames, anchor.frame + 1)
                sensors = SensorManager(world, config, sync, manager)
                evidence['attached'] = sensors.applied
                evidence['sensor_cleanup'] = sensors.cleanup
                if stage == 'interruption':
                    injected_frame = anchor.frame + 1 + warmup + count // 2
                with sensors.attach(ego, names, injected_frame):
                    guard.check(stage, 'after_attachment', True)
                    if stage == 'combined' and record_combined:
                        recorder = Recorder(DATA_ROOT, config, sim.fixed_delta_seconds, sensors.applied,
                                            {'map': world.get_map().name, 'ego': ego.type_id,
                                             'ego_actor_id': ego.id, 'world_id': world.id,
                                             'ego_geometry_m': evidence['ego_geometry_m']})
                        evidence['recording_path'] = str(recorder.path)
                    for index in range(warmup + count + pipeline):
                        before_tick = perf_counter()
                        snapshot = manager.tick(world)
                        returned = monotonic()
                        tick_time += perf_counter() - before_tick
                        expected = anchor.frame + 1 + index
                        if snapshot.frame != expected:
                            raise RuntimeError(f'Nonconsecutive world ticks: {snapshot.frame} != {expected}')
                        if index < warmup + count:
                            remaining.append((index, snapshot.frame, snapshot.timestamp.elapsed_seconds, returned))
                        if index >= pipeline:
                            packet_index, frame, timestamp, tick_returned = remaining.popleft()
                            before_wait = perf_counter()
                            packet = sync.collect(frame, timestamp, tick_returned, config.timeout_seconds,
                                                  config.timestamp_tolerance_seconds)
                            wait_time += perf_counter() - before_wait
                            if packet_index >= warmup:
                                if first is None:
                                    first = (packet.timestamp, tick_returned)
                                last = (packet.timestamp, tick_returned)
                                evidence['evaluated_frames'] += 1
                                complete += packet.valid
                                missing.update(packet.missing)
                                invalid.update(packet.invalid)
                                stream_counts.update(packet.measurements.keys())
                                point_count = len(packet.measurements['lidar'].data) if 'lidar' in packet.measurements else None
                                if point_count is not None:
                                    lidar_counts.append(point_count)
                                samples.append({
                                    'stage': stage, 'frame': frame, 'simulation_timestamp_s': timestamp,
                                    'complete': packet.valid, 'missing': ' '.join(packet.missing),
                                    'invalid': ' '.join(packet.invalid), 'lidar_points': point_count,
                                    **{f'{name}_timestamp_s': packet.measurements[name].timestamp if name in packet.measurements else None
                                       for name in PERIODIC},
                                })
                                if recorder is not None:
                                    before_encode = perf_counter()
                                    recorder.record(packet)
                                    encode_time += perf_counter() - before_encode
                        guard.check(stage, 'sampling')
                    elapsed = perf_counter() - stage_start
                    guard.check(stage, 'end_of_capture', True)
    finally:
        evidence['world'] = manager.evidence
        evidence['wall_total_s'] = perf_counter() - stage_start
        evidence['complete'] = complete
        evidence['incomplete'] = evidence['evaluated_frames'] - complete
        evidence['success_rate'] = complete / evidence['evaluated_frames'] if evidence['evaluated_frames'] else None
        evidence['missing_per_sensor'] = dict.fromkeys(required, 0) | dict(missing)
        evidence['invalid_per_sensor'] = dict.fromkeys(required, 0) | dict(invalid)
        evidence['valid_measurements_per_sensor'] = dict.fromkeys(required, 0) | dict(stream_counts)
        evidence['injected_frame'] = injected_frame
        evidence['capture_through_drain_wall_s'] = elapsed
        evidence['world_tick_call_wall_s'] = tick_time
        evidence['packet_collection_wall_s'] = wait_time
        evidence['record_frame_wall_s'] = encode_time
        if lidar_counts:
            evidence['lidar_points_min'] = min(lidar_counts)
            evidence['lidar_points_max'] = max(lidar_counts)
        if first and last:
            evidence['simulated_elapsed_s'] = last[0] - first[0]
            evidence['tick_window_wall_s'] = last[1] - first[1]
            if last[1] > first[1]:
                evidence['real_time_factor'] = (last[0] - first[0]) / (last[1] - first[1])
        if sync is not None:
            evidence['synchronization'] = sync.summary()
            evidence['collision_events'] = len(sync.events)
            if recorder is not None:
                recorder.finish(sync.events, evidence['synchronization'])
                evidence['recording_bytes'] = recorder.used
                evidence['recorded_frames'] = recorder.frames
    stats = evidence['synchronization']
    checks = dict(
        frame_count=evidence['evaluated_frames'] == count,
        attached=set(evidence['attached']) == set(names),
        cleanup=(evidence['ego'].get('actor_cleanup_verified') is True
                 and evidence['world'].get('settings_restored') is True
                 and set(evidence['sensor_cleanup']) == set(names)
                 and all(item['actor_absent'] and item['callback_stopped']
                         for item in evidence['sensor_cleanup'].values())),
        bounded=stats['max_occupancy_frames'] <= config.buffer_frames and stats['overflow'] == 0,
        decode=stats['decode_errors'] == 0 and all(stream_counts[name] > 0 for name in required),
        timestamp=stats['max_timestamp_error_s'] <= config.timestamp_tolerance_seconds,
        lidar_points='lidar' not in names or bool(lidar_counts and min(lidar_counts) > 0),
        synchronization=(complete >= count * (0.99 if stage == 'combined' else 1)),
    )
    if stage == 'interruption':
        injected = [row for row in samples if row['stage'] == stage and row['frame'] == injected_frame]
        checks['synchronization'] = (complete == count - 1 and missing == {'lidar': 1}
                                     and len(injected) == 1 and injected[0]['missing'] == 'lidar'
                                     and stats['injected_drops'] == 1 and stats['timeouts'] >= 1)
    if stage == 'combined' and record_combined:
        checks['recording'] = recorder.frames == count and recorder.used <= recorder.limit
    evidence['checks'] = checks
    evidence['status'] = 'PASS' if all(checks.values()) else 'FAIL'


def csv_report(path: Path, rows: list[dict], fallback: tuple[str, ...]) -> None:
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]) if rows else fallback)
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensors', type=Path, default=ROOT / 'configs/sensors.yaml')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    report_path = ROOT / 'reports/phase_2_validation.json'
    history = []
    if report_path.is_file():
        prior = json.loads(report_path.read_text(encoding='utf-8'))
        history = [*prior.get('previous_attempts', []),
                   {key: value for key, value in prior.items() if key != 'previous_attempts'}]
    frames: list[dict] = []
    resource_rows: list[dict] = []
    report = {'captured_at_utc': datetime.now(timezone.utc).isoformat(), 'status': 'BLOCKED',
              'resource_interval_s': RESOURCE_INTERVAL, 'stages': {}, 'previous_attempts': history,
              'resource_samples': resource_rows, 'replay': {'status': 'NOT RUN'}}
    stage = 'preflight'
    try:
        if Path.cwd() != ROOT or Path(sys.prefix).name != 'smart_vehicle' or not (Path(sys.prefix) / 'conda-meta').is_dir():
            raise RuntimeError('Run from the project root using the smart_vehicle Conda interpreter')
        sim = SimulationConfig.load(ROOT / 'configs/simulation.yaml')
        config = SensorConfig.load(args.sensors, sim.fixed_delta_seconds)
        client, client_version, server_version = connect(sim)
        report['connection'] = {'client': client_version, 'server': server_version,
                                'initial_map': client.get_world().get_map().name}
        guard = ResourceGuard(resource_rows)
        for stage in STAGES:
            evidence = report['stages'][stage] = {}
            run_stage(stage, client, sim, config, guard, frames, evidence)
            logging.info('%s: %s (%s/%s complete)', stage, evidence['status'],
                         evidence['complete'], evidence['evaluated_frames'])
            if evidence['status'] != 'PASS':
                report['status'] = 'FAIL'
                break
        else:
            stage = 'replay'
            nominal = report['stages']['combined']
            replay = validate_recording(Path(nominal['recording_path']), ROOT / 'results')
            replay['status'] = ('PASS' if not replay['errors'] and replay['frames'] == config.evaluated_frames
                                and replay['complete'] == nominal['complete'] else 'FAIL')
            report['replay'] = replay
            report['status'] = replay['status']
    except Exception as exc:
        logging.exception('Phase 2 stopped at %s', stage)
        report['error'] = {'stage': stage, 'message': f'{type(exc).__name__}: {exc}'}
        report['status'] = 'BLOCKED' if stage == 'preflight' or isinstance(exc, (PermissionError, ResourcePressure, RecordingLimit)) else 'FAIL'
        if stage in report['stages']:
            report['stages'][stage]['status'] = report['status']
        if stage == 'replay':
            report['replay']['status'] = report['status']
    for name in STAGES:
        report['stages'].setdefault(name, {'status': 'NOT RUN'})
    if resource_rows:
        report['peak_sampled_ram_used_bytes'] = max(row['ram_used_bytes'] for row in resource_rows)
        report['peak_sampled_vram_used_mib'] = max(row['vram_used_mib'] for row in resource_rows)
    report_path.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    csv_report(ROOT / 'results/phase_2_synchronization.csv', frames, ('stage', 'frame'))
    csv_report(ROOT / 'results/phase_2_sensor_metrics.csv', resource_rows, ('stage', 'point'))
    print(json.dumps({key: report[key] for key in ('status', 'replay')}, indent=2))
    return int(report['status'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Run the Phase 1 simulator test and save measured validation evidence."""

import argparse
import csv
import ctypes
import importlib
import importlib.metadata as metadata
import json
import logging
from pathlib import Path
import platform
import struct
import subprocess
import sys
from datetime import datetime, timezone
from math import hypot, isclose
from time import perf_counter

import carla

from src.simulation.carla_client import connect
from src.simulation.config import SimulationConfig
from src.simulation.vehicle_manager import Actuators, VehicleManager, motion, position_spectator
from src.simulation.world_manager import WorldManager

ROOT = Path(__file__).resolve().parents[1]
SIMULATOR = Path(r'C:\Simulators\CARLA_0.9.16\CarlaUE4.exe')
PACKAGES = {
    'carla': 'carla', 'numpy': 'numpy', 'opencv-python': 'cv2', 'scipy': 'scipy',
    'pandas': 'pandas', 'matplotlib': 'matplotlib', 'PyYAML': 'yaml', 'pytest': 'pytest',
}
PHASES = (
    ('settle', 10, Actuators(brake=1)),
    ('throttle', 35, Actuators(throttle=0.35)),
    ('brake', 21, Actuators(brake=0.9)),
)
SAMPLE_INTERVAL = 1.0
MIN_RAM_BYTES = 1024**3
MIN_VRAM_MIB = 256
CSV_FIELDS = (
    'phase', 'frame_id', 'simulation_timestamp_s', 'wall_elapsed_s',
    'x_m', 'y_m', 'z_m', 'speed_mps', 'speed_kmh', 'throttle', 'brake', 'steering',
)


def resources(start: float, stage: str) -> dict:
    """Measure system-wide physical RAM and NVIDIA framebuffer counters."""
    memory = (ctypes.c_uint64 * 8)()
    memory[0] = ctypes.sizeof(memory)
    if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(memory)):
        raise ctypes.WinError()
    result = subprocess.run(
        ['nvidia-smi', '--query-gpu=name,memory.total,memory.used,memory.free',
         '--format=csv,noheader,nounits'],
        check=True, capture_output=True, text=True, timeout=5,
    )
    rows = list(csv.reader(result.stdout.splitlines(), skipinitialspace=True))
    name, total, used, free = next(row for row in rows if 'RTX 5060' in row[0])
    return {
        'stage': stage, 'wall_elapsed_s': perf_counter() - start,
        'ram_total_bytes': memory[1], 'ram_available_bytes': memory[2],
        'ram_used_bytes': memory[1] - memory[2], 'gpu_name': name,
        'vram_total_mib': int(total), 'vram_used_mib': int(used), 'vram_free_mib': int(free),
    }


def sample(samples: list[dict], start: float, stage: str) -> None:
    measurement = resources(start, stage)
    samples.append(measurement)
    if measurement['ram_available_bytes'] < MIN_RAM_BYTES or measurement['vram_free_mib'] < MIN_VRAM_MIB:
        raise ResourceWarning(f'Resource safety threshold reached at {stage}: {measurement}')


def preflight(config: SimulationConfig, evidence: dict) -> carla.Client:
    """Check the dedicated interpreter, installed packages, and running server."""
    evidence['environment'] = environment = {
        'working_directory': str(Path.cwd()), 'conda_environment': Path(sys.prefix).name,
        'python_version': platform.python_version(), 'python_bits': struct.calcsize('P') * 8,
        'simulator_executable': str(SIMULATOR), 'simulator_executable_exists': SIMULATOR.is_file(),
    }
    if Path.cwd() != ROOT or Path(sys.prefix).name != 'smart_vehicle' or not (Path(sys.prefix) / 'conda-meta').is_dir():
        raise RuntimeError('Run from the project root with the smart_vehicle Conda interpreter')
    if sys.version_info[:2] != (3, 11) or environment['python_bits'] != 64 or not SIMULATOR.is_file():
        raise RuntimeError('Expected Python 3.11 x64 and the specified CARLA executable')
    environment['packages'] = versions = {}
    for distribution, module in PACKAGES.items():
        if distribution == 'opencv-python':
            distribution = next(
                (name for name in ('opencv-python', 'opencv-contrib-python', 'opencv-python-headless',
                                   'opencv-contrib-python-headless') if name in metadata.packages_distributions().get('cv2', [])),
                distribution,
            )
        importlib.import_module(module)
        versions[distribution] = metadata.version(distribution)
    client, client_version, server_version = connect(config)
    evidence['connection'] = {
        'host': config.host, 'port': config.port, 'client_version': client_version,
        'server_version': server_version, 'initial_map': client.get_world().get_map().name,
    }
    return client


def record_frames(
    manager: WorldManager, world: carla.World, vehicle: carla.Vehicle,
    rows: list[dict], samples: list[dict], start: float,
) -> float:
    """Drive the bounded, open-loop settle, throttle, and brake sequence."""
    start_frame = perf_counter()
    last_sample = start_frame
    spectator = world.get_spectator()
    original_camera = spectator.get_transform()
    try:
        for phase, count, command in PHASES:
            command.apply(vehicle)
            for index in range(count):
                snapshot = manager.tick(world)
                actor = snapshot.find(vehicle.id)
                if actor is None:
                    raise RuntimeError('Ego missing from frame snapshot')
                position, speed = motion(actor)
                rows.append(dict(zip(CSV_FIELDS, (
                    phase, snapshot.frame, snapshot.timestamp.elapsed_seconds, perf_counter() - start_frame,
                    position.x, position.y, position.z, speed, speed * 3.6,
                    command.throttle, command.brake, command.steering,
                ))))
                if index % 5 == 0:
                    position_spectator(spectator, actor.get_transform())
                if perf_counter() - last_sample >= SAMPLE_INTERVAL or index == count - 1:
                    sample(samples, start, phase)
                    last_sample = perf_counter()
    finally:
        spectator.set_transform(original_camera)
    return rows[-1]['wall_elapsed_s'] - rows[0]['wall_elapsed_s']


def assess(rows: list[dict], step: float) -> tuple[dict, dict]:
    """Check consecutive frames, fixed timestep, horizontal movement, and braking."""
    settle = [row for row in rows if row['phase'] == 'settle'][-1]
    throttle = [row for row in rows if row['phase'] == 'throttle'][-1]
    brake = rows[-1]
    displacement = hypot(throttle['x_m'] - settle['x_m'], throttle['y_m'] - settle['y_m'])
    speed_gain = throttle['speed_mps'] - settle['speed_mps']
    speed_drop = throttle['speed_mps'] - brake['speed_mps']
    pairs = list(zip(rows, rows[1:]))
    errors = [abs(b['simulation_timestamp_s'] - a['simulation_timestamp_s'] - step) for a, b in pairs]
    metrics = {
        'frames': len(rows), 'first_frame': rows[0]['frame_id'], 'last_frame': brake['frame_id'],
        'first_timestamp_s': rows[0]['simulation_timestamp_s'], 'last_timestamp_s': brake['simulation_timestamp_s'],
        'max_timestep_error_s': max(errors), 'horizontal_displacement_m': displacement,
        'settled_speed_mps': settle['speed_mps'], 'prebrake_speed_mps': throttle['speed_mps'],
        'final_speed_mps': brake['speed_mps'], 'speed_gain_mps': speed_gain, 'speed_drop_mps': speed_drop,
    }
    checks = {
        'frames': len(rows) == sum(count for _, count, _ in PHASES)
        and all(b['frame_id'] - a['frame_id'] == 1 for a, b in pairs),
        'timestep': all(isclose(error, 0, abs_tol=1e-4) for error in errors),
        'movement': settle['speed_mps'] <= 0.2 and displacement >= 1.0 and speed_gain >= 0.5,
        'braking': speed_drop >= 0.5 and brake['speed_mps'] <= 0.5 * throttle['speed_mps'],
    }
    return metrics, checks


def output_path(relative: str) -> Path:
    path = (ROOT / relative).resolve()
    if not path.is_relative_to(ROOT):
        raise ValueError(f'Output path resolves outside the project: {relative}')
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'configs/simulation.yaml')
    parser.add_argument('--preflight', action='store_true', help='Inspect without changing the simulator')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    config = SimulationConfig.load(args.config)
    start = perf_counter()
    evidence = {'captured_at_utc': datetime.now(timezone.utc).isoformat(), 'status': 'BLOCKED'}
    rows: list[dict] = []
    samples: list[dict] = []
    evidence['resources'] = {
        'scope': 'system-wide RAM and GPU framebuffer, CARLA already running',
        'nominal_sampling_interval_s': SAMPLE_INTERVAL,
        'minimum_available_ram_bytes': MIN_RAM_BYTES, 'minimum_free_vram_mib': MIN_VRAM_MIB,
        'samples': samples,
    }
    try:
        client = preflight(config, evidence)
        if args.preflight:
            samples.append(resources(start, 'preflight'))
            evidence['status'] = 'PASS'
        else:
            sample(samples, start, 'before_map_change')
            manager = WorldManager(client, config)
            try:
                with manager.session() as world:
                    sample(samples, start, 'after_map_change')
                    vehicles = VehicleManager(world, config)
                    evidence['vehicle'] = vehicles.evidence
                    with vehicles.ego() as vehicle:
                        frame_wall = record_frames(manager, world, vehicle, rows, samples, start)
            finally:
                evidence['world'] = manager.evidence
            metrics, checks = assess(rows, config.fixed_delta_seconds)
            simulated = metrics['last_timestamp_s'] - metrics['first_timestamp_s']
            evidence['performance'] = {
                'frame_window_wall_s': frame_wall, 'simulated_elapsed_s': simulated,
                'real_time_factor': simulated / frame_wall,
            }
            evidence['measurements'] = metrics
            evidence['checks'] = checks
            evidence['status'] = 'PASS' if all(checks.values()) else 'FAIL'
    except Exception as exc:
        if evidence.get('world') and not isinstance(exc, ResourceWarning):
            evidence['status'] = 'FAIL'
        evidence['error'] = f'{type(exc).__name__}: {exc}'
        logging.exception('Validation stopped')
    evidence['total_wall_s'] = perf_counter() - start
    if samples:
        evidence['resources'].update(
            peak_sampled_ram_used_bytes=max(s['ram_used_bytes'] for s in samples),
            peak_sampled_vram_used_mib=max(s['vram_used_mib'] for s in samples),
        )
    if not args.preflight:
        with output_path(config.output_csv).open('w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        output_path(config.output_json).write_text(json.dumps(evidence, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(evidence, indent=2))
    return 0 if evidence['status'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())

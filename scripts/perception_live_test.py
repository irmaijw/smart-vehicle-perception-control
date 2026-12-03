# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Validate the live perception workload and capture independent CARLA annotations."""

import argparse
import json
from collections import deque
from contextlib import contextmanager, nullcontext
from dataclasses import asdict, replace
from pathlib import Path
from time import monotonic, perf_counter
from uuid import uuid4

import carla
import cv2
import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_csv, save_json
from scripts.detection_demo import require_env, quantiles
from scripts.sensor_smoke_test import ResourceGuard
from src.calibration.intrinsics import Intrinsics
from src.perception.config import Config
from src.perception.detector import Detector
from src.perception.ground_truth import annotate, masks_from_bgra, project_actor
from src.perception.preprocessing import detector_image
from src.sensors.config import PERIODIC, SensorConfig
from src.sensors.measurement import Measurement, transform_values
from src.sensors.sensor_manager import SensorManager
from src.sensors.synchronizer import Synchronizer
from src.simulation.carla_client import connect
from src.simulation.config import SimulationConfig
from src.simulation.vehicle_manager import Actuators, VehicleManager
from src.simulation.world_manager import WorldManager

DATA_ROOT = Path(r'C:\Simulators\smart_vehicle_data\phase_4')
# Each road user tuple is class, blueprint, longitudinal and lateral offset, relative yaw,
# and metres of forward and lateral movement per simulated second.
CAR = 'vehicle.audi.a2'
LEAD = 'vehicle.tesla.model3'
WALKER = 'walker.pedestrian.0001'
SCENARIOS = (
    ('stationary', 'nominal', (('car', CAR, 12, 0, 0, 0, 0),)),
    ('moving_lead', 'nominal', (('car', LEAD, 10, 0, 0, 4, 0),)),
    ('multiple', 'nominal', (('car', CAR, 13, -2, 0, 0, 0), ('car', LEAD, 22, 3, 0, 0, 0))),
    ('pedestrian', 'nominal', (('person', WALKER, 10, 2, 90, 0, 0),)),
    ('crossing', 'nominal', (('person', WALKER, 12, -3, 90, 0, 2.5),)),
    ('side_entry', 'nominal', (('car', LEAD, 17, 6, -90, 0, -4),)),
    ('occlusion', 'stress', (('car', CAR, 11, 0, 0, 0, 0), ('person', WALKER, 19, 2, 90, 0, -1))),
    ('empty', 'negative', ()),
    ('fog', 'stress', (('car', LEAD, 28, 0, 0, 0, 0), ('person', WALKER, 20, -2, 90, 0, 0))),
)


class Capture:
    """Append RGB and annotations under one unique, byte-limited C: run."""

    def __init__(self, budget: int):
        self.path = DATA_ROOT / f'run_{uuid4().hex}'
        (self.path / 'rgb').mkdir(parents=True)
        self.used = 0
        self.budget = budget

    def frame(self, rgb: Measurement, labels: list, scenario: str, subset: str) -> None:
        ok, encoded = cv2.imencode('.png', detector_image(rgb.data), [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise OSError('PNG encoding failed')
        relative = f'rgb/{rgb.frame}.png'
        row = dict(frame=rgb.frame, timestamp=rgb.timestamp, scenario=scenario, subset=subset, image=relative,
                   width=rgb.data.shape[1], height=rgb.data.shape[0], camera_world_transform=rgb.transform,
                   labels=[asdict(label) for label in labels])
        line = (json.dumps(row, allow_nan=False) + '\n').encode()
        if self.used + len(line) + encoded.nbytes > self.budget - 512*1024:
            raise RuntimeError('Phase 4 recording byte budget reached')
        (self.path / relative).write_bytes(encoded.tobytes())
        with (self.path / 'annotations.jsonl').open('ab') as stream:
            stream.write(line)
        self.used += len(line) + encoded.nbytes

    def finish(self, metadata: dict) -> None:
        data = (json.dumps(metadata, indent=2, allow_nan=False)+'\n').encode()
        if self.used + len(data) > self.budget:
            raise RuntimeError('Phase 4 metadata exceeds recording budget')
        (self.path / 'metadata.json').write_bytes(data)
        self.used += len(data)


@contextmanager
def instance_camera(world, ego, spec, sync, manager, evidence):
    """Attach a matched-render-geometry annotation camera, outside detector input."""
    blueprint = world.get_blueprint_library().find('sensor.camera.instance_segmentation')
    for key, value in spec.attributes.items():
        blueprint.set_attribute(key, str(value))
    for key, value in (('lens_k', '-1.0'), ('lens_kcube', '0.0'), ('lens_x_size', '0.08'), ('lens_y_size', '0.08')):
        if blueprint.has_attribute(key):
            blueprint.set_attribute(key, value)
    pose = spec.transform
    mount = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                            carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
    actor = world.spawn_actor(blueprint, mount, attach_to=ego, attachment_type=carla.AttachmentType.Rigid)
    evidence.update(actor_id=actor.id, attributes=dict(actor.attributes), mount=transform_values(mount))

    def callback(sample):
        try:
            mask = masks_from_bgra(sample.raw_data, sample.width, sample.height)
            sync.push('instance', Measurement.from_carla(sample, mask))
        except Exception:
            sync.count('decode_errors')

    try:
        actor.listen(callback)
        yield
    finally:
        state = actor.is_listening
        if (state() if callable(state) else state):
            actor.stop()
        try:
            evidence['destroy_returned'] = actor.destroy()
        finally:
            evidence['actor_absent'] = manager.tick(world).find(actor.id) is None
        if not evidence['actor_absent']:
            raise RuntimeError('Instance-camera cleanup did not verify')


def target_transform(anchor, specification, age, height):
    _, _, forward, lateral, yaw, dx, dy = specification
    offset = carla.Location(x=forward+age*dx, y=lateral+age*dy, z=height)
    return carla.Transform(anchor.transform(offset), carla.Rotation(yaw=anchor.rotation.yaw+yaw))


@contextmanager
def road_users(world, anchor, specs, manager, evidence):
    """Own scripted road users and restore weather on scope exit."""
    actors = []
    weather = world.get_weather()
    try:
        if evidence['scenario'] == 'fog':
            conditions = carla.WeatherParameters(cloudiness=90, precipitation=25, wetness=65, fog_density=75,
                                                 fog_distance=4, fog_falloff=0.4, sun_altitude_angle=9)
        else:
            conditions = carla.WeatherParameters.ClearNoon
        world.set_weather(conditions)
        evidence['weather'] = {name: getattr(conditions, name) for name in (
            'cloudiness', 'precipitation', 'wetness', 'fog_density', 'fog_distance', 'fog_falloff', 'sun_altitude_angle')}
        for spec in specs:
            blueprint = world.get_blueprint_library().find(spec[1])
            if blueprint.has_attribute('is_invincible'):
                blueprint.set_attribute('is_invincible', 'false')
            actor = world.spawn_actor(blueprint, target_transform(anchor, spec, 0, 1.2))
            actors.append((actor, spec, 0.))
            actor.set_simulate_physics(False)
            box = actor.bounding_box
            grounded_height = .05 + box.extent.z - box.location.z
            actors[-1] = (actor, spec, grounded_height)
            grounded = target_transform(anchor, spec, 0, grounded_height)
            actor.set_transform(grounded)
            evidence.setdefault('road_users', []).append(
                dict(actor_id=actor.id, definition=spec, semantic_tags=list(actor.semantic_tags),
                     grounded_pose=transform_values(grounded)))
        yield actors
    finally:
        errors = []
        for actor, _, _ in reversed(actors):
            try:
                actor.destroy()
            except RuntimeError as exc:
                errors.append(str(exc))
        if actors:
            snapshot = manager.tick(world)
            evidence['road_users_absent'] = all(snapshot.find(actor.id) is None for actor, _, _ in actors)
        else:
            evidence['road_users_absent'] = True
        world.set_weather(weather)
        if errors or not evidence['road_users_absent']:
            raise RuntimeError(f'Road-user cleanup failed: {errors}')


def xyz(vertices):
    return np.array([(point.x, point.y, point.z) for point in vertices])


def workload(client, sim, sensor_config, config, guard, evidence, mode, detector=None, capture=None,
             scenario=None, seed_offset=0):
    names = (*PERIODIC, 'collision') if mode != 'ego' else ()
    expected = (*PERIODIC, 'instance') if mode == 'capture' else PERIODIC if names else ()
    frames = config.evaluation_frames_per_scenario if mode == 'capture' else config.live_frames if mode == 'live' else 16
    warm, ahead = sensor_config.warmup_frames, sensor_config.pipeline_frames
    sim = replace(sim, seed=config.seed+seed_offset, max_ticks=max(sim.max_ticks, warm+frames+ahead+10))
    manager = WorldManager(client, sim)
    stage = scenario[0] if scenario else mode
    evidence.update(scenario=stage, mode=mode, requested_frames=frames, seed=sim.seed, world=manager.evidence)
    guard.check(stage, 'before_world', True)
    timings = []
    start = perf_counter()
    with manager.session() as world:
        evidence['world'] = manager.evidence
        vehicles = VehicleManager(world, sim)
        evidence['ego'] = vehicles.evidence
        with vehicles.ego() as ego:
            Actuators(brake=1).apply(ego)
            for _ in range(3):
                anchor_frame = manager.tick(world)
            anchor = anchor_frame.find(ego.id).get_transform()
            anchor.rotation.pitch = anchor.rotation.roll = 0
            evidence['ego_pose'] = transform_values(anchor)
            guard.check(stage, 'before_attachment', True)
            sync = Synchronizer(expected, sensor_config.buffer_frames, anchor_frame.frame+1)
            sensors = SensorManager(world, sensor_config, sync, manager)
            evidence['sensors'] = sensors.applied
            evidence['sensor_cleanup'] = sensors.cleanup
            geometry = Intrinsics.from_attributes({key: str(value) for key, value in sensor_config.sensors['rgb'].attributes.items()})
            with road_users(world, anchor, scenario[2], manager, evidence) if scenario else nullcontext([]) as actors:
                with sensors.attach(ego, names):
                    evidence['instance'] = {}
                    with instance_camera(world, ego, sensor_config.sensors['rgb'], sync, manager, evidence['instance']) if scenario else nullcontext():
                        guard.check(stage, 'after_attachment', True)
                        if mode == 'live':
                            evidence['warmup'] = [detector.infer(np.zeros((geometry.height, geometry.width, 3), np.uint8),
                                                               0, 0.)[1] for _ in range(6)]
                        pending = deque()
                        elapsed_start = perf_counter()
                        for index in range(frames + warm + ahead):
                            for actor, spec, height in actors:
                                age = max(index-warm, 0)*sim.fixed_delta_seconds
                                if spec[5] or spec[6]:
                                    actor.set_transform(target_transform(anchor, spec, age, height))
                            tick = manager.tick(world)
                            wall = perf_counter()
                            if tick.frame != anchor_frame.frame+1+index:
                                raise RuntimeError('Frame discontinuity')
                            if index < warm+frames:
                                vertices = [(actor.id, spec[0], frozenset(actor.semantic_tags),
                                             xyz(actor.bounding_box.get_world_vertices(tick.find(actor.id).get_transform())))
                                            for actor, spec, _ in actors if tick.find(actor.id) is not None]
                                pending.append((index, tick.frame, tick.timestamp.elapsed_seconds, wall, monotonic(), vertices))
                            if index >= ahead:
                                number, frame, timestamp, tick_wall, tick_mono, vertices = pending.popleft()
                                packet = sync.collect(frame, timestamp, tick_mono, sensor_config.timeout_seconds,
                                                      sensor_config.timestamp_tolerance_seconds)
                                if number >= warm:
                                    row = dict(frame=frame, timestamp=timestamp, complete=packet.valid,
                                               missing=' '.join(packet.missing+packet.invalid), tick_wall_s=tick_wall-elapsed_start)
                                    if packet.valid and (detector or capture):
                                        rgb = packet.measurements['rgb']
                                        if rgb.frame != frame:
                                            raise RuntimeError('RGB and source frame differ')
                                        if detector:
                                            _, measured = detector.infer(rgb.data, frame, rgb.timestamp)
                                            row.update(measured, pipeline_latency_ms=1000*(perf_counter()-tick_wall))
                                        if capture:
                                            instance = packet.measurements['instance']
                                            if instance.data.shape != rgb.data.shape[:2] or any(abs(instance.transform[key]-rgb.transform[key]) > .001 for key in rgb.transform):
                                                raise RuntimeError('Instance and RGB camera geometry mismatch')
                                            candidates = [project_actor(actor_id, label, points, rgb.transform, geometry, tags)
                                                          for actor_id, label, tags, points in vertices]
                                            labels = annotate(frame, [candidate for candidate in candidates if candidate], instance.data)
                                            capture.frame(rgb, labels, stage, scenario[1])
                                            row['qualified_labels'] = sum(not label.ignored for label in labels)
                                    timings.append(row)
                            guard.check(stage, 'sampling')
                        evidence['capture_loop_wall_s'] = perf_counter()-elapsed_start
    evidence['sync'] = sync.summary()
    evidence['frames'] = len(timings)
    evidence['complete'] = sum(row['complete'] for row in timings)
    evidence['dropped'] = frames - evidence['complete']
    evidence['sync_rate'] = evidence['complete']/frames
    evidence['actor_cleanup_verified'] = (
        evidence['ego'].get('actor_cleanup_verified') is True
        and all(item['actor_absent'] and item['callback_stopped'] for item in evidence['sensor_cleanup'].values())
        and (not scenario or (evidence['instance'].get('actor_absent') is True and evidence.get('road_users_absent')))
    )
    evidence['wall_s'] = perf_counter()-start
    if timings:
        evidence['simulated_s'] = timings[-1]['timestamp']-timings[0]['timestamp']
        evidence['simulation_tick_fps'] = (len(timings)-1)/(timings[-1]['tick_wall_s']-timings[0]['tick_wall_s']) if len(timings)>1 else None
        evidence['pipeline_fps'] = evidence['complete']/evidence['capture_loop_wall_s']
        evidence['rtf'] = evidence['simulated_s']/evidence['capture_loop_wall_s']
    if detector:
        evidence['detector_fps_isolated_inference'] = (
            1000 * evidence['complete']/sum(row.get('inference_ms', 0.) for row in timings) if evidence['complete'] else None)
        evidence['latency_ms'] = {name: quantiles([row[name] for row in timings if name in row]) for name in (
            'preprocess_ms', 'inference_ms', 'postprocess_ms', 'elapsed_ms', 'pipeline_latency_ms')}
    if evidence['sync_rate'] < .99 or evidence['sync']['overflow'] or evidence['sync']['decode_errors'] or not evidence['actor_cleanup_verified'] or not evidence['world']['settings_restored']:
        raise RuntimeError(f'{stage} did not pass synchronization, bounds or cleanup')
    evidence['status'] = 'PASS'
    guard.check(stage, 'after_stage', True)
    return timings


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('benchmark', 'capture'))
    args = parser.parse_args()
    require_env()
    config = Config.load(ROOT / 'configs/perception.yaml')
    sim = SimulationConfig.load(ROOT / 'configs/simulation.yaml')
    sensors = SensorConfig.load(ROOT / 'configs/sensors.yaml', sim.fixed_delta_seconds)
    report = {'status': 'FAIL', 'stages': [], 'resources': []}
    guard = ResourceGuard(report['resources'])
    try:
        client, local, remote = connect(sim)
        report['server'] = {'client': local, 'server': remote, 'map': client.get_world().get_map().name}
        if args.mode == 'benchmark':
            for stage in ('ego', 'suite', 'live'):
                stage_info = {}
                report['stages'].append(stage_info)
                detector = Detector(config, ROOT) if stage == 'live' else None
                timing = workload(client, sim, sensors, config, guard, stage_info, stage, detector=detector)
                if stage == 'live':
                    save_csv(OUTPUT / 'phase_4_live_performance.csv', timing)
                print(stage, stage_info['status'], stage_info['complete'], flush=True)
        else:
            capture = Capture(config.max_recording_mib*1024**2)
            report['recording'] = str(capture.path)
            for i, scenario in enumerate(SCENARIOS):
                failed_setups = []
                for attempt in range(10):
                    stage_info = {}
                    previous_bytes = capture.used
                    try:
                        workload(client, sim, sensors, config, guard, stage_info, 'capture',
                                 capture=capture, scenario=scenario, seed_offset=i+100*attempt)
                    except RuntimeError as exc:
                        is_spawn_collision = 'collision at spawn position' in str(exc)
                        if (not is_spawn_collision or capture.used != previous_bytes
                                or stage_info.get('world', {}).get('settings_restored') is not True
                                or stage_info.get('ego', {}).get('actor_cleanup_verified') is not True
                                or stage_info.get('road_users_absent') is not True):
                            report['stages'].append(stage_info)
                            raise
                        failed_setups.append(dict(seed=stage_info['seed'], error=str(exc), evidence=stage_info))
                        print(scenario[0], 'spawn collision; trying another seeded site', flush=True)
                    else:
                        break
                else:
                    report['stages'].append(dict(scenario=scenario[0], failed_setups=failed_setups))
                    raise RuntimeError(f'{scenario[0]} could not find a collision-free spawn after ten sites')
                stage_info['failed_setups'] = failed_setups
                report['stages'].append(stage_info)
                print(scenario[0], stage_info['status'], stage_info['complete'], flush=True)
            capture.finish(dict(seed=config.seed, scenario_definitions=SCENARIOS, frames_per_scenario=config.evaluation_frames_per_scenario,
                                fixed_delta_seconds=sim.fixed_delta_seconds, camera=sensors.sensors['rgb'].attributes,
                                scenarios=report['stages']))
            report['recording_bytes'] = capture.used
        report['status'] = 'PASS'
    except Exception as exc:
        import traceback
        traceback.print_exc()
        report['error'] = f'{type(exc).__name__}: {exc}'
    save_json(OUTPUT / f'phase_4_{args.mode}_evidence.json', report)
    return int(report['status'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())

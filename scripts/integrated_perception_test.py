# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Run Phase 5 perception with CARLA, capture separate evaluation references, or show a demo."""

import argparse
from collections import deque
from contextlib import contextmanager
from dataclasses import asdict, replace
import json
from pathlib import Path
from math import ceil, isfinite
from time import monotonic, perf_counter, sleep
from uuid import uuid4

import carla
import cv2
import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.detection_demo import preflight, quantiles, require_env
from scripts.perception_live_test import CAR, LEAD, WALKER, instance_camera, road_users, target_transform, xyz
from scripts.sensor_smoke_test import ResourceGuard
from src.calibration.extrinsics import camera_from_lidar
from src.calibration.intrinsics import Intrinsics
from src.calibration.transforms import apply, from_carla_pose, inverse
from src.fusion.association import associate, fuse
from src.fusion.config import FusionConfig, TrackingConfig
from src.perception.config import Config
from src.perception.detector import Detector
from src.perception.ground_truth import annotate, project_actor
from src.sensors.config import PERIODIC, SensorConfig
from src.sensors.camera import decode as decode_rgb
from src.sensors.measurement import transform_values
from src.sensors.recorder import Recorder, RecordingLimit
from src.sensors.sensor_manager import SensorManager, is_listening
from src.sensors.synchronizer import Packet, Synchronizer
from src.simulation.carla_client import connect
from src.simulation.config import SimulationConfig
from src.simulation.vehicle_manager import Actuators, VehicleManager, position_spectator
from src.simulation.world_manager import WorldManager
from src.tracking.multi_object_tracker import MultiObjectTracker

DATA_ROOT = Path(r'C:\Simulators\smart_vehicle_data\phase_5')
def lead(speed, distance=12, lateral=0):
    return ('car', LEAD, distance, lateral, 0, speed, 0)


# name, subset, seed, ego speed, count, scripted road users
SCENARIOS = (
    ('stationary_a', 'nominal', 42, 0., 30, (lead(0., 11),)),
    ('stationary_b', 'nominal', 43, 0., 30, (lead(0., 18),)),
    ('constant_a', 'nominal', 42, 1., 34, (lead(1., 12),)),
    ('constant_b', 'nominal', 43, 1., 34, (lead(1., 22),)),
    ('slower_a', 'nominal', 42, 2., 34, (lead(.5, 16),)),
    ('slower_b', 'nominal', 43, 2., 34, (lead(.5, 19),)),
    ('faster_a', 'nominal', 42, .5, 34, (lead(2., 10),)),
    ('faster_b', 'nominal', 43, .5, 34, (lead(2., 16),)),
    ('multiple', 'stress', 44, .5, 28, (lead(.5, 13, -2), ('car', CAR, 21, 2, 0, .8, 0))),
    ('side_entry', 'stress', 47, 0., 24, (('car', LEAD, 17, 6, -90, 0, -4),)),
    ('occlusion', 'stress', 48, 0., 24, (lead(0, 12), ('car', CAR, 18, 2, 0, 0, -.4))),
    ('pedestrian', 'stress', 45, 0., 24, (('person', WALKER, 10, 2, 90, 0, 0),)),
    ('crossing', 'stress', 46, 0., 24, (('person', WALKER, 12, -3, 90, 0, 2.5),)),
    ('empty', 'negative', 49, 0., 20, ()),
    ('fog', 'stress', 50, 0., 20, (lead(0, 23),)),
)


def setup():
    require_env()
    project = ROOT / 'configs'
    simulation = SimulationConfig.load(project / 'simulation.yaml')
    sensors = SensorConfig.load(project / 'sensors.yaml', simulation.fixed_delta_seconds)
    detector = Config.load(project / 'perception.yaml')
    fusion = FusionConfig.load(project / 'fusion.yaml')
    tracking = TrackingConfig.load(project / 'tracking.yaml')
    calibration = json.loads((OUTPUT / 'phase_3_nominal_calibration.json').read_text(encoding='utf-8'))
    camera = Intrinsics(calibration['width'], calibration['height'], calibration['horizontal_fov_deg'])
    transform = np.array(calibration['T_camera_from_lidar_mount'])
    mounts = sensors.sensors
    if not np.allclose(transform, camera_from_lidar(mounts['rgb'].transform, mounts['lidar'].transform), atol=1e-6):
        raise ValueError('Phase 3 calibration disagrees with the active mounts')
    if not np.allclose(camera.matrix, calibration['camera_matrix'], atol=1e-6):
        raise ValueError('Phase 3 intrinsic matrix is inconsistent')
    return simulation, sensors, detector, fusion, tracking, camera, transform, from_carla_pose(mounts['lidar'].transform)


def capture_reference(vertices: list, rgb, instance, camera, ego_pose):
    """Derive independent visible boxes and longitudinal cuboid support plane."""
    candidates = [project_actor(actor, cls, points, rgb.transform, camera, tags)
                  for actor, cls, tags, points in vertices]
    labels = annotate(rgb.frame, [candidate for candidate in candidates if candidate], instance.data)
    points_by_actor = {actor: apply(inverse(ego_pose), points) for actor, _, _, points in vertices}
    return [dict(annotation=asdict(label), surface_x_m=float(points_by_actor[label.actor_id][:, 0].min()),
                 surface_y_m=float(points_by_actor[label.actor_id][:, 1].mean()),
                 actor_corners_ego_m=points_by_actor[label.actor_id].tolist()) for label in labels]


@contextmanager
def chase_camera(world, ego, manager, evidence):
    """Collect one real CARLA view behind the ego and verify its actor removal."""
    blueprint = world.get_blueprint_library().find('sensor.camera.rgb')
    for key, value in (('image_size_x','640'),('image_size_y','480'),('fov','90'),('sensor_tick','0.2')):
        blueprint.set_attribute(key,value)
    transform = carla.Transform(carla.Location(x=-7.,z=3.5),carla.Rotation(pitch=-16.))
    camera = world.spawn_actor(blueprint,transform,attach_to=ego,attachment_type=carla.AttachmentType.Rigid)
    latest = deque(maxlen=1)
    evidence['actor_id'] = camera.id
    try:
        camera.listen(lambda sample: latest.append(decode_rgb(sample,640,480)))
        yield latest
    finally:
        try:
            if is_listening(camera):
                camera.stop()
        finally:
            camera.destroy()
            evidence['actor_absent'] = manager.tick(world).find(camera.id) is None
        if not evidence['actor_absent']:
            raise RuntimeError('Chase camera cleanup did not verify')


def run_scene(client, settings, scene, detector, guard, evidence, data_root=None, display=False, pace=0.,
              headless=False, real_time=False, paced=False, inference_only=False):
    sim, sensors, _, fusion, tracking, camera, extrinsic, mount = settings
    name, subset, seed, ego_speed, count, actors = scene
    warm, lag = sensors.warmup_frames, sensors.pipeline_frames
    sim = replace(sim, seed=seed, max_ticks=max(sim.max_ticks,count+warm+lag+20))
    manager = WorldManager(client, sim)
    tracker = MultiObjectTracker(tracking)
    evidence.update(scenario=name, subset=subset, seed=seed, world=manager.evidence, requested=count,
                    ego_scripted_speed_mps=ego_speed, actor_cleanup=False)
    guard.check(name, 'before_world', True)
    rows, records, fused_rows, tracked_rows = [], [], [], []
    recorder = None
    cutoff = False
    raw_budget = None
    with manager.session() as world:
        evidence['world'] = manager.evidence
        vehicles = VehicleManager(world, sim)
        evidence['ego'] = vehicles.evidence
        with vehicles.ego() as ego:
            Actuators(brake=1).apply(ego)
            for _ in range(3):
                anchor_frame = manager.tick(world)
            anchor = anchor_frame.find(ego.id).get_transform()
            if real_time:
                start_waypoint = world.get_map().get_waypoint(anchor.location)
                route = [start_waypoint]
                lead_steps = ceil(12 / (ego_speed * sim.fixed_delta_seconds))
                for _ in range(count + lag + lead_steps):
                    options = route[-1].next(ego_speed * sim.fixed_delta_seconds)
                    if not options:
                        raise RuntimeError('Demo route ended before the requested duration')
                    route.append(min(options, key=lambda item: abs(
                        (item.transform.rotation.yaw - route[-1].transform.rotation.yaw + 180) % 360 - 180)))
                road_height_offset = anchor.location.z - start_waypoint.transform.location.z

                def demo_pose(step, height):
                    roadway = route[step].transform
                    p = roadway.location
                    return carla.Transform(carla.Location(x=p.x, y=p.y, z=p.z + road_height_offset + height),
                                           roadway.rotation)
            if ego_speed:
                ego.set_simulate_physics(False)
            channels = (*PERIODIC, 'instance') if data_root else PERIODIC
            sync = Synchronizer(channels, sensors.buffer_frames, anchor_frame.frame+1)
            stage_sensors = SensorManager(world, sensors, sync, manager)
            evidence.update(sensors=stage_sensors.applied, sensor_cleanup=stage_sensors.cleanup, instance={})
            from contextlib import nullcontext
            before_capture = perf_counter()
            spectator = world.get_spectator()
            prior_view = spectator.get_transform()
            with road_users(world, anchor, actors, manager, evidence) as road:
                with stage_sensors.attach(ego, (*PERIODIC, 'collision')):
                    context = instance_camera(world, ego, sensors.sensors['rgb'], sync, manager, evidence['instance']) if data_root else nullcontext()
                    evidence['chase_camera'] = {}
                    chase_context = chase_camera(world,ego,manager,evidence['chase_camera']) if display else nullcontext(None)
                    with context, chase_context as chase:
                        if data_root:
                            used = sum(path.stat().st_size for path in data_root.rglob('*') if path.is_file())
                            raw_budget = 500*1024**2-used
                            if raw_budget < 2*1024**2:
                                raise RecordingLimit('Phase 5 run cap reached')
                            recorder = Recorder(data_root, replace(sensors, max_recording_mib=min(500, (raw_budget-1024**2)//1024**2)),
                                                sim.fixed_delta_seconds, stage_sensors.applied,
                                                {'scenario':name, 'seed':seed, 'map':world.get_map().name})
                            evidence['recording'] = str(recorder.path)
                        guard.check(name, 'after_attachment', True)
                        pending = deque()
                        last_pose = None
                        before_capture = perf_counter()
                        next_tick = before_capture
                        try:
                            for index in range(warm+count+lag):
                                if real_time or paced:
                                    sleep(max(0., next_tick - perf_counter()))
                                    next_tick = perf_counter() + sim.fixed_delta_seconds
                                elapsed = max(0, index-warm)*sim.fixed_delta_seconds
                                if real_time:
                                    step = max(0, index-warm)
                                    ego.set_transform(demo_pose(step, 0.))
                                elif ego_speed:
                                    ego.set_transform(target_transform(anchor, ('car','',0,0,0,ego_speed,0), elapsed, 0))
                                for actor, spec, height in road:
                                    if real_time:
                                        actor.set_transform(demo_pose(step + lead_steps, height))
                                    elif spec[5] or spec[6]:
                                        actor.set_transform(target_transform(anchor, spec, elapsed, height))
                                snap = manager.tick(world)
                                tick_time = perf_counter()
                                transform = snap.find(ego.id).get_transform()
                                pose = from_carla_pose(transform_values(transform))
                                stamp = snap.timestamp.elapsed_seconds
                                vel = (pose[:2, 3]-last_pose[1][:2, 3])/(stamp-last_pose[0]) if last_pose else np.zeros(2)
                                yaw_rate = (np.arctan2((last_pose[1][:3,:3].T@pose[:3,:3])[1,0],
                                            (last_pose[1][:3,:3].T@pose[:3,:3])[0,0])/(stamp-last_pose[0])) if last_pose else 0.
                                last_pose = stamp, pose
                                if index < warm+count:
                                    vertices = [(actor.id, spec[0], frozenset(actor.semantic_tags),
                                                xyz(actor.bounding_box.get_world_vertices(snap.find(actor.id).get_transform())))
                                                for actor, spec, _ in road] if data_root else []
                                    pending.append((index, snap.frame, stamp, tick_time, monotonic(), pose, vel, yaw_rate, vertices))
                                if display and index % 3 == 0:
                                    position_spectator(spectator, transform)
                                if index < lag:
                                    continue
                                j, frame, timestamp, returned, arrived, pose, vel, yaw_rate, vertices = pending.popleft()
                                queue_ready = perf_counter()
                                packet = sync.collect(frame, timestamp, arrived, sensors.timeout_seconds, sensors.timestamp_tolerance_seconds)
                                if j < warm:
                                    continue
                                rgb, lidar = [packet.measurements.get(k) for k in ('rgb','lidar')]
                                start = perf_counter()
                                detections, timing = detector.infer(rgb.data, frame, rgb.timestamp) if rgb is not None else ([], {})
                                detector_done = perf_counter()
                                projection_start = perf_counter()
                                breakdown = {'projection_ms': None, 'association_ms': None}
                                fused, projection = (([], None) if inference_only else
                                    fuse(detections, rgb, lidar, camera, extrinsic, mount, fusion, timing=breakdown))
                                fusion_done = perf_counter()
                                health = tuple(sorted((*packet.missing, *packet.invalid)))
                                tracks = [] if inference_only else tracker.update(frame, timestamp, fused, pose, vel, yaw_rate, health)
                                tracker_done = perf_counter()
                                rows.append(dict(frame=frame, timestamp=timestamp, complete=packet.valid, detections=len(detections),
                                                 fused=sum(obj.valid for obj in fused), tracks=len(tracks),
                                                 returns=len(lidar.data) if lidar is not None else 0,
                                                 projected=len(projection.indices) if projection is not None else 0,
                                                 queue_ms=1000*(queue_ready-returned),
                                                 join_ms=1000*(start-queue_ready),
                                                 preprocess_ms=timing.get('preprocess_ms'),
                                                 postprocess_ms=timing.get('postprocess_ms'),
                                                 recording_ms=0.,
                                                 detector_ms=(detector_done-start)*1000, inference_ms=timing.get('inference_ms'),
                                                 fusion_including_projection_ms=(fusion_done-projection_start)*1000,
                                                 **breakdown,
                                                 tracking_ms=(tracker_done-fusion_done)*1000, end_to_end_ms=(tracker_done-returned)*1000,
                                                 detector_completion_wall_s=detector_done-before_capture,
                                                 fusion_completion_wall_s=fusion_done-before_capture,
                                                 tracker_completion_wall_s=tracker_done-before_capture,
                                                 maximum_measurement_age_s=max((t.measurement_age_s for t in tracks), default=0)))
                                fused_rows.extend(dict(scenario=name, valid=x.valid, selected_count=len(x.selected_indices),
                                                       rejected_count=x.candidate_count-len(x.selected_indices),
                                                       **asdict(x)) for x in fused)
                                tracked_rows.extend(dict(scenario=name, **asdict(x)) for x in tracks)
                                if recorder and packet.valid:
                                    recording_start = perf_counter()
                                    periodic = {key: packet.measurements[key] for key in PERIODIC}
                                    recorder.record(Packet(frame, timestamp, periodic))
                                    records.append(dict(frame=frame, timestamp=timestamp, ego_pose=pose.tolist(),
                                                        ego_velocity=vel.tolist(), yaw_rate=yaw_rate,
                                                        detections=[asdict(d) for d in detections],
                                                        references=capture_reference(vertices,rgb,packet.measurements['instance'],camera,pose)))
                                    rows[-1]['recording_ms'] = 1000*(perf_counter()-recording_start)
                                if display and rgb is not None:
                                    from scripts.fusion_demo import panels
                                    rgb_view, bev = panels(rgb.data, lidar.data if lidar else None, fused, tracks, projection,
                                                           health, rows[-1], len(rows)/(perf_counter()-before_capture))
                                    if not headless:
                                        cv2.imshow('Phase 5 | RGB fusion and tracks', rgb_view)
                                        cv2.imshow('Phase 5 | LiDAR bird eye', bev)
                                        delay = 1 if real_time else max(1, int(pace*1000))
                                        if cv2.waitKey(delay) & 0xff in (27, ord('q'), ord('Q')):
                                            cutoff = True
                                            break
                                guard.check(name, 'capture')
                        finally:
                            if display:
                                spectator.set_transform(prior_view)
                                if chase and not real_time:
                                    screenshot = chase[-1]
                                    if not cv2.imwrite(str(OUTPUT/'phase_5_carla_ego.png'),cv2.cvtColor(screenshot.data,cv2.COLOR_RGB2BGR)):
                                        raise OSError('Could not save actual CARLA chase camera image')
                                    evidence['chase_frame'] = screenshot.frame
    evidence['sync'] = sync.summary()
    evidence['synchronized'] = sum(row['complete'] for row in rows)
    evidence['dropped'] = len(rows)-evidence['synchronized']
    evidence['actor_cleanup'] = (evidence['ego']['actor_cleanup_verified'] and evidence['road_users_absent']
                                 and all(item['actor_absent'] and item['callback_stopped'] for item in evidence['sensor_cleanup'].values())
                                 and (not data_root or evidence['instance']['actor_absent'])
                                 and (not display or evidence['chase_camera']['actor_absent']))
    elapsed = perf_counter()-before_capture
    evidence['frames'] = len(rows)
    evidence['wall_s'] = elapsed
    evidence['fps'] = len(rows)/elapsed
    evidence['rtf'] = (rows[-1]['timestamp']-rows[0]['timestamp'])/elapsed if rows else 0.
    evidence['latency_ms'] = {key: quantiles([row[key] for row in rows if row[key] is not None]) for key in (
        'inference_ms','detector_ms','projection_ms','association_ms','fusion_including_projection_ms','tracking_ms','end_to_end_ms')}
    evidence['valid_fused'] = sum(row['fused'] for row in rows)
    if recorder:
        recorder.finish(sync.events, evidence['sync'])
        raw = '\n'.join(json.dumps(record, allow_nan=False) for record in records).encode() + b'\n'
        if recorder.used+len(raw) > raw_budget:
            raise RecordingLimit('Phase 5 reference sidecar exceeds the cap')
        (recorder.path / 'evaluation.jsonl').write_bytes(raw)
    if not (evidence['actor_cleanup'] and evidence['world']['settings_restored']) or evidence['sync']['overflow']:
        raise RuntimeError('Cleanup, restoration, or synchronization bounds failed')
    if not cutoff and (len(rows) != count or evidence['synchronized'] < .99*count):
        raise RuntimeError('Insufficient complete evaluated frames')
    evidence['status'] = 'PASS'
    return rows, fused_rows, tracked_rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('capture','benchmark','long','demo'))
    parser.add_argument('--seconds', type=float, default=25)
    parser.add_argument('--pace', type=float, default=.08)
    parser.add_argument('--headless', action='store_true', help='Exercise demo renderers without native windows')
    parser.add_argument('--real-time', action='store_true', help='Pace demo ticks to the simulation timestep')
    args = parser.parse_args()
    if args.real_time and (args.mode != 'demo' or args.headless):
        parser.error('--real-time requires the interactive demo')
    if not isfinite(args.seconds) or not 1 <= args.seconds <= 600:
        parser.error('--seconds must be between 1 and 600')
    settings = setup()
    resources = []
    report = dict(status='FAIL', scenes=[], resources=resources)
    guard = ResourceGuard(resources)
    try:
        guard.check(args.mode,'before_cuda',True)
        report['preflight'] = preflight(settings[2])
        detector = Detector(settings[2],ROOT)
        report['warmup'] = [detector.infer(np.zeros((480,640,3),np.uint8),0,0.)[1] for _ in range(6)]
        sim = settings[0]
        client, local, remote = connect(sim)
        if args.real_time:
            current = client.get_world()
            if current.get_settings().synchronous_mode or current.get_map().name.rsplit('/', 1)[-1] != sim.map_name:
                raise RuntimeError('Real-time demo requires an idle asynchronous Town01 instance')
        report['server'] = {'client':local,'server':remote,'map':client.get_world().get_map().name}
        root = None
        if args.mode == 'capture':
            root = DATA_ROOT/f'run_{uuid4().hex}'
            root.mkdir(parents=True)
            report['recording_root'] = str(root)
            scenes = SCENARIOS
        else:
            count = 110 if args.mode=='benchmark' else 220 if args.mode=='long' else (
                ceil(args.seconds/sim.fixed_delta_seconds)+1 if args.real_time
                else max(10,min(600,int(args.seconds/sim.fixed_delta_seconds))))
            scenes = (('moving_live', 'nominal', 42, .55, count, (lead(.55, 12),)),)
        timing, fused_all, tracks_all = [], [], []
        for scene in scenes:
            evidence = {}
            report['scenes'].append(evidence)
            rows, objects, tracks = run_scene(client,settings,scene,detector,guard,evidence,root,args.mode=='demo',
                                               args.pace,args.headless,args.real_time)
            timing.extend(rows)
            fused_all.extend(objects)
            tracks_all.extend(tracks)
            print(scene[0],evidence['status'],evidence['frames'],evidence['valid_fused'],flush=True)
        if root:
            report['bytes'] = sum(path.stat().st_size for path in root.rglob('*') if path.is_file())
        if args.mode!='demo':
            save_csv(OUTPUT/f'phase_5_{args.mode}_timing.csv',timing)
        if args.mode=='capture':
            save_csv(OUTPUT/'phase_5_fused_objects.csv',fused_all)
            save_csv(OUTPUT/'phase_5_tracks.csv',tracks_all)
        if args.mode=='benchmark':
            save_csv(OUTPUT/'phase_5_live_performance.csv',timing)
        report['status'] = 'PASS'
    except Exception as exc:
        import traceback
        traceback.print_exc()
        report['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        if args.mode=='demo' and not args.headless:
            cv2.destroyAllWindows()
        if args.real_time:
            print(json.dumps({'status': report['status'], 'error': report.get('error')}))
        else:
            save_json(OUTPUT/f'phase_5_{args.mode}_evidence.json',report)
    return int(report['status']!='PASS')


if __name__ == '__main__':
    raise SystemExit(main())

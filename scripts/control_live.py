# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Phase 6 single-owner live control and separate full-screen demonstration."""

import argparse
import json
import msvcrt
from collections import deque
from contextlib import contextmanager, nullcontext
from dataclasses import asdict, replace
from math import ceil
from time import monotonic, perf_counter, sleep

import carla
import cv2
import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_csv, save_json
from scripts.detection_demo import preflight
from scripts.fusion_demo import panels
from scripts.fusion_optimization import configuration
from scripts.integrated_perception_test import chase_camera, lead, setup
from scripts.perception_live_test import WALKER, road_users, target_transform
from scripts.sensor_smoke_test import ResourceGuard
from src.calibration.transforms import from_carla_pose
from src.control.controller import Controller, Obstacle, Perception, Settings, stopping_distance
from src.control.route import continuous_steering, cross_track_distance, lateral_at, route_view, steering
from src.fusion.association import fuse
from src.perception.detector import Detector
from src.sensors.config import PERIODIC
from src.sensors.measurement import transform_values
from src.sensors.sensor_manager import SensorManager
from src.sensors.synchronizer import Synchronizer
from src.simulation.carla_client import connect
from src.simulation.vehicle_manager import Actuators, VehicleManager, position_spectator
from src.simulation.world_manager import WorldManager
from src.tracking.multi_object_tracker import MultiObjectTracker


@contextmanager
def claim(client, allow_town10=False):
    """Require an idle world and exclude other cooperating control runners."""
    directory=ROOT/'.cache'
    directory.mkdir(exist_ok=True)
    with (directory/'phase_6_simulator.lock').open('a+b') as lock:
        lock.seek(0)
        msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
        try:
            world=client.get_world()
            before=world.get_snapshot().frame
            for _ in range(2):
                settings=world.get_settings()
                actors=[a.id for a in world.get_actors() if a.type_id.startswith(('vehicle.','walker.','sensor.'))]
                current_map=world.get_map().name.rsplit('/',1)[-1]
                allowed_map=current_map=='Town01' or allow_town10 and current_map=='Town10HD_Opt'
                if settings.synchronous_mode or actors or not allowed_map:
                    raise RuntimeError('Ownership blocked: requires idle asynchronous Town01 without existing dynamic actors')
                sleep(.15)
            if world.get_snapshot().frame<=before:
                raise RuntimeError('Ownership blocked: idle asynchronous observation did not advance')
            yield
        finally:
            lock.seek(0)
            msvcrt.locking(lock.fileno(),msvcrt.LK_UNLCK,1)


def waypoints(world, anchor, count, step=2.):
    path=[world.get_map().get_waypoint(anchor.location, lane_type=carla.LaneType.Driving)]
    for _ in range(count):
        options=path[-1].next(step)
        if not options:
            break
        yaw=path[-1].transform.rotation.yaw
        path.append(min(options,key=lambda w:abs((w.transform.rotation.yaw-yaw+180)%360-180)))
    return np.array([(w.transform.location.x,w.transform.location.y,w.transform.location.z) for w in path])


def scenario(name, count, detector, settings, client, cfg, guard, report, gui=False, verify_display=False,
             artifact_name=None, with_chase=True, display_hz=10, warm_aeb=False,
             aeb_initial_speed=4.5, aeb_lead_distance=9.5, validation=None):
    sim,sensors,_,fusion,tracking,camera,extrinsic,mount=settings
    manager=WorldManager(client,replace(sim,max_ticks=max(sim.max_ticks,count+25)))
    controller=Controller(cfg)
    tracker=MultiObjectTracker(tracking)
    statuses=[]
    report.update(scenario='phase6', name=name, requested=count)
    guard.check(name,'before',True)
    from src.control.dashboard import Dashboard, front_view
    dashboard=None
    try:
        with manager.session() as world:
            report['world']=manager.evidence
            vehicles=VehicleManager(world,sim)
            report['ego']=vehicles.evidence
            with vehicles.ego() as ego:
                Actuators(brake=1).apply(ego)
                for _ in range(3):
                    anchor=manager.tick(world)
                pose=anchor.find(ego.id).get_transform()
                if validation:
                    validation.record_site(world, pose, report)
                corrected=bool(validation and getattr(validation,'correct_steering',False))
                spacing=.75 if corrected else 2.
                route=waypoints(world,pose,ceil((count*.1*cfg.cruise_mps+48)/spacing),spacing)
                if len(route)<12:
                    raise RuntimeError('Insufficient route waypoints')
                front=ego.bounding_box.location.x+ego.bounding_box.extent.x
                route_distances=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(route,axis=0),axis=1))]
                sync=Synchronizer(PERIODIC,sensors.buffer_frames,anchor.frame+1)
                decode_profile={channel:deque(maxlen=4096) for channel in ('rgb','lidar')}
                manager_sensors=SensorManager(world,sensors,sync,manager,profile=decode_profile)
                report['sensors']=manager_sensors.applied
                report['sensor_cleanup']=manager_sensors.cleanup
                report['chase']={}
                traffic={
                    'stationary': (lead(0.,19),),
                    'following': (lead(1.7,17),),
                    'demo': (lead(1.7,17),),
                    'interruption': (lead(1.7,17),),
                    'aeb': (lead(1.5,10),),
                    'aeb_validation': (lead(0.,aeb_lead_distance),),
                    'cut_in': (('car',lead(0)[1],16,4.5,0,0,-2.5),),
                    'pedestrian': (('person',WALKER,16,-5,90,0,2),),
                    'collision_fixture': (lead(0.,5),),
                }.get(name,())
                stopping_trial=bool(validation and getattr(validation,'stopping_trial',False))
                if stopping_trial:
                    traffic=(lead(1.5,10.5),)
                if validation and validation.fog:
                    report['scenario']='fog'
                spectator=world.get_spectator()
                old_spectator=spectator.get_transform()
                with road_users(world,pose,traffic,manager,report) as targets, manager_sensors.attach(ego,(*PERIODIC,'collision')):
                    context=chase_camera(world,ego,manager,report['chase']) if gui and with_chase else nullcontext(None)
                    evaluation = validation.camera_context(world, ego, sensors, manager, report) if validation else nullcontext()
                    with context as chase, evaluation:
                        dashboard=Dashboard() if gui else None
                        if dashboard:
                            report['display']={'fullscreen_at_start':bool(dashboard.root.attributes('-fullscreen')),
                                               'width':dashboard.root.winfo_width(),'height':dashboard.root.winfo_height()}
                        guard.check(name,'after_attach',True)
                        if name=='aeb_validation' or stopping_trial:
                            if warm_aeb:
                                previous=None
                                for _ in range(9):
                                    warm_snapshot=manager.tick(world)
                                    if previous:
                                        sync.collect(*previous,sensors.timeout_seconds,sensors.timestamp_tolerance_seconds)
                                    previous=(warm_snapshot.frame,warm_snapshot.timestamp.elapsed_seconds,monotonic())
                                # Consume the final warm-up frame after one more exact tick.
                                last_warm=manager.tick(world)
                                sync.collect(*previous,sensors.timeout_seconds,sensors.timestamp_tolerance_seconds)
                                sync.collect(last_warm.frame,last_warm.timestamp.elapsed_seconds,monotonic(),0.,sensors.timestamp_tolerance_seconds)
                                report['aeb_sensor_warmup_ticks']=10
                            # Initial condition only. All subsequent inputs are controller commands.
                            forward=pose.get_forward_vector()
                            ego.apply_control(carla.VehicleControl())
                            seeded_velocity=bool(validation and getattr(validation,'initialize_velocity_once',False))
                            if seeded_velocity:
                                ego.enable_constant_velocity(carla.Vector3D(x=aeb_initial_speed))
                            else:
                                ego.set_target_velocity(carla.Vector3D(x=aeb_initial_speed*forward.x,y=aeb_initial_speed*forward.y))
                            report['initial_speed_requested_mps']=aeb_initial_speed
                            report['lead_offset_requested_m']=10.5 if stopping_trial else aeb_lead_distance
                        pending=deque()
                        previous_steer=0.
                        previous_pose=None
                        next_display=0.
                        started=deadline=perf_counter()
                        try:
                            for tick in range(count+1):
                                if dashboard:
                                    dashboard.root.update()
                                    if dashboard.closed:
                                        break
                                sleep(max(0.,deadline-perf_counter()))
                                deadline=perf_counter()+.1
                                for actor,spec,height in targets:
                                    if name=='demo':
                                        clock=tick*.1
                                        distance=19+2.1*(min(clock,14.)+max(0.,clock-23.))
                                        index=min(max(1,int(np.searchsorted(route_distances,distance))),len(route)-1)
                                        fraction=np.clip((distance-route_distances[index-1])/
                                                         max(.01,route_distances[index]-route_distances[index-1]),0.,1.)
                                        path=route[index-1]*(1.-fraction)+route[index]*fraction
                                        step=route[index]-route[index-1]
                                        yaw=np.degrees(np.arctan2(step[1],step[0]))
                                        actor.set_transform(carla.Transform(carla.Location(x=float(path[0]),y=float(path[1]),
                                                           z=float(path[2]+height-.3)),carla.Rotation(yaw=float(yaw))))
                                    elif spec[5] or spec[6]:
                                        # Scenario traffic is scripted independently of the ego controller.
                                        age=tick*.1
                                        if stopping_trial:
                                            # Integrate a scripted target deceleration of 3.75 m/s² for 0.4 s.
                                            clock=min(age,.4)
                                            age=clock-1.25*clock**2
                                        elif name=='aeb':
                                            age=min(age,4.)
                                        elif name=='cut_in':
                                            age=min(1.8,max(0.,age-3.))
                                        elif name=='pedestrian':
                                            age=min(4.,max(0.,age-2.))
                                        actor.set_transform(target_transform(pose,spec,age,height))
                                snapshot=manager.tick(world)
                                if tick==0 and (name=='aeb_validation' or stopping_trial) and seeded_velocity:
                                    ego.disable_constant_velocity()
                                    v0=snapshot.find(ego.id).get_velocity()
                                    report['initialization_tick_speed_mps']=float(np.hypot(v0.x,v0.y))
                                returned=perf_counter()
                                now=snapshot.timestamp.elapsed_seconds
                                actor=snapshot.find(ego.id)
                                transform=actor.get_transform()
                                ego_pose=from_carla_pose(transform_values(transform))
                                v=actor.get_velocity()
                                speed=float(np.hypot(v.x,v.y))
                                ego_velocity=np.array([v.x,v.y])
                                yaw_rate=0.
                                if previous_pose is not None:
                                    delta=previous_pose[:3,:3].T@ego_pose[:3,:3]
                                    yaw_rate=float(np.arctan2(delta[1,0],delta[0,0])/.1)
                                previous_pose=ego_pose
                                if validation:
                                    validation.capture(snapshot, targets)
                                pending.append((snapshot.frame,now,returned,monotonic(),ego_pose,ego_velocity,yaw_rate))
                                if gui and tick%3==0:
                                    position_spectator(spectator,transform)
                                if tick==0:
                                    continue
                                frame,stamp,tick_wall,arrival,source_pose,source_velocity,source_yaw=pending.popleft()
                                if snapshot.frame!=frame+1:
                                    raise RuntimeError('Nonconsecutive ticks or competing tick owner')
                                join_start=perf_counter()
                                packet=sync.collect(frame,stamp,arrival,sensors.timeout_seconds,sensors.timestamp_tolerance_seconds)
                                detector_start=perf_counter()
                                injection=('rgb' if 40<=tick<48 else 'lidar' if 85<=tick<93 else None) if name=='interruption' else (
                                    'lidar' if name=='demo' and 520<=tick<528 else None)
                                if validation and name!='demo':
                                    injection=validation.injection(tick)
                                rgb,lidar=[None if injection==key else packet.measurements.get(key) for key in ('rgb','lidar')]
                                detections,inference=detector.infer(rgb.data,frame,rgb.timestamp) if rgb else ([],{})
                                fusion_timing={}
                                audit=getattr(validation,'fusion_audit',None)
                                if audit is not None:
                                    audit.clear()
                                fused,projection=fuse(detections,rgb,lidar,camera,extrinsic,mount,fusion,
                                                      timing=fusion_timing,audit=audit)
                                health=tuple(sorted(set((*packet.missing,*packet.invalid,*([injection] if injection else [])))))
                                tracking_start=perf_counter()
                                tracks=tracker.update(frame,stamp,fused,source_pose,source_velocity,source_yaw,health)
                                completed=perf_counter()
                                obstacles=tuple(Obstacle(t.track_id,t.class_name,*t.ego_xy_m,t.closing_speed_mps,
                                                         max(t.position_std_m),t.timestamp-t.measurement_age_s,
                                                         t.measurement_valid and not t.predicted_only) for t in tracks)
                                # An invalid projected range near the image center blocks clear-road acceleration.
                                local=route_view(route,ego_pose)
                                unresolved=any(not f.valid and f.box[0]<=camera.width*.61 and f.box[2]>=camera.width*.39 for f in fused)
                                unresolved |= any(t.predicted_only and 0<t.ego_xy_m[0]<35
                                                  and abs(t.ego_xy_m[1]-lateral_at(local,t.ego_xy_m[0]))<=cfg.corridor_half_width
                                                  for t in tracks)
                                control_start=perf_counter()
                                decision=controller.step(now,speed,front,Perception(stamp,packet.valid and rgb is not None and lidar is not None,
                                                                                   unresolved,obstacles),
                                                         lambda x:lateral_at(local,x))
                                cross_track=cross_track_distance(route,ego_pose[:3,3])
                                if corrected:
                                    previous_steer=continuous_steering(route,ego_pose,speed,previous_steer,.1,cfg)
                                else:
                                    previous_steer=steering(local,previous_steer,.1,cfg)
                                fixture=name=='collision_fixture'
                                applied_throttle, applied_brake=(.22,0.) if fixture and speed<1.2 else (
                                    (0.,.12) if fixture else (decision.throttle,decision.brake))
                                application_start=perf_counter()
                                Actuators(applied_throttle,applied_brake,previous_steer).apply(ego)
                                applied=perf_counter()
                                eval_gap=None
                                if targets:
                                    from src.calibration.transforms import apply,inverse
                                    from scripts.perception_live_test import xyz
                                    eval_gap=min(float(apply(inverse(ego_pose),xyz(target.bounding_box.get_world_vertices(
                                        snapshot.find(target.id).get_transform())))[:,0].min())-front for target,_,_ in targets)
                                row=dict(frame=snapshot.frame,source_frame=frame,source_timestamp_s=stamp,
                                         application_timestamp_s=now,elapsed_wall_s=applied-started,
                                         latency_ms=1000*(applied-tick_wall),completion_to_actuation_ms=1000*(applied-completed),
                                         inference_ms=inference.get('inference_ms'),speed_mps=speed,steering=previous_steer,
                                         queue_ms=1000*(join_start-tick_wall),join_ms=1000*(detector_start-join_start),
                                         rgb_conversion_ms=inference.get('conversion_ms'),
                                         yolo_preprocess_ms=inference.get('preprocess_ms'),
                                         yolo_postprocess_ms=inference.get('postprocess_ms'),
                                         projection_ms=fusion_timing.get('projection_ms'),
                                         association_ms=fusion_timing.get('association_ms'),
                                         tracking_ms=1000*(completed-tracking_start),
                                         control_ms=1000*(application_start-control_start),
                                         actuator_ms=1000*(applied-application_start),
                                         ego_x_m=transform.location.x,ego_y_m=transform.location.y,ego_yaw_deg=transform.rotation.yaw,
                                         cross_track_m=cross_track,health=' '.join(health),sync=packet.valid,
                                         eval_gap_m=eval_gap,applied_throttle=applied_throttle,applied_brake=applied_brake,
                                         braking_distance_m=stopping_distance(max(0.,min(speed,decision.closing)),
                                             cfg.reaction_s+decision.measurement_age,cfg.emergency_brake)
                                         if decision.closing is not None and decision.measurement_age is not None else None,
                                         **asdict(decision))
                                statuses.append(row)
                                if validation:
                                    if hasattr(validation, 'record_lane'):
                                        validation.record_lane(row, world, ego, transform, route)
                                    validation.evaluate(row, packet, rgb, lidar, detections, fused, tracks, projection, source_pose)
                                    if hasattr(validation, 'observe_corridor'):
                                        validation.observe_corridor(row, detections, fused, tracks, local, cfg)
                                if not gui and name=='aeb_validation' and rgb and decision.state.value=='EMERGENCY_BRAKING':
                                    snapshot_path=OUTPUT/f'phase_6_{artifact_name or name}_activation.png'
                                    if not snapshot_path.exists():
                                        view=front_view(rgb.data,fused,tracks,projection)
                                        cv2.putText(view,f'EMERGENCY BRAKING | frame {snapshot.frame} | brake {applied_brake:.2f}',
                                                    (12,26),cv2.FONT_HERSHEY_SIMPLEX,.54,(30,70,245),2,cv2.LINE_AA)
                                        cv2.imwrite(str(snapshot_path),view)
                                if dashboard and rgb and (applied>=next_display or verify_display and tick in (16,24,count)):
                                    next_display=applied+1/display_hz
                                    render_started=perf_counter()
                                    _,bird=panels(rgb.data,lidar.data if lidar else None,fused,tracks,projection,health,
                                                  {'end_to_end_ms':row['latency_ms']},len(statuses)/(applied-started))
                                    overlay=front_view(rgb.data,fused,tracks,projection)
                                    for offset in (-cfg.corridor_half_width,cfg.corridor_half_width):
                                        line=np.rint(np.column_stack((320+10*(local[:,1]+offset),440-10*local[:,0]))).astype(np.int32)
                                        cv2.polylines(bird,[line],False,(190,140,50),1)
                                    selected=next((track for track in tracks if track.track_id==decision.lead_id),None)
                                    if selected is not None:
                                        tx,ty=selected.ego_xy_m
                                        cv2.circle(bird,(round(320+10*ty),round(440-10*tx)),10,(90,215,245),2)
                                    chase_view=cv2.cvtColor(chase[-1].data,cv2.COLOR_RGB2BGR) if chase else None
                                    gap='unavailable' if decision.gap is None else f'{decision.gap:.2f} m'
                                    ttc='unavailable' if decision.ttc is None else f'{decision.ttc:.2f} s'
                                    close='unavailable' if decision.closing is None else f'{decision.closing:+.2f} m/s'
                                    lines=[f'{decision.state}  |  {speed*3.6:.1f} km/h  |  target {decision.target_speed*3.6:.1f} km/h',
                                           f'Lead #{decision.lead_id or "none"}   |   Gap {gap}   |   desired {decision.desired_gap:.1f} m   |   TTC {ttc}   |   closing {close}',
                                           f'Throttle {decision.throttle:.2f}   Brake {decision.brake:.2f}   Steering {previous_steer:+.2f}',
                                           f'Sensors {row["health"] or "OK"}   |   age {decision.measurement_age:.2f} s   |   '
                                           f'{len(statuses)/(applied-started):.1f} FPS   |   {row["latency_ms"]:.0f} ms   |   '
                                           f'predicted {sum(t.predicted_only for t in tracks)}   |   F11 / Q / Esc']
                                    rendered=dashboard.present(overlay,bird,chase_view,lines)
                                    row['gui_render_ms']=1000*(perf_counter()-render_started)
                                    if verify_display and tick in (16,24):
                                        dashboard.root.focus_force()
                                        dashboard.root.event_generate('<F11>',when='tail')
                                        dashboard.root.update()
                                        report['display'].setdefault('programmatic_f11',[]).append(
                                            bool(dashboard.root.attributes('-fullscreen')))
                                    if verify_display and tick==count:
                                        dashboard.root.focus_force()
                                        dashboard.root.event_generate('<Escape>',when='tail')
                                        dashboard.root.update()
                                        report['display']['programmatic_escape']=dashboard.closed
                                    state=decision.state.value.lower()
                                    screenshot=OUTPUT/f'phase_6_{artifact_name or name}_dashboard_{state}.png'
                                    if not screenshot.exists() and tick>=2 and rendered is not None:
                                        cv2.imwrite(str(screenshot),rendered)
                                    if corrected and rendered is not None and speed>.5 and row.get('footprint_margin_m',0)>0:
                                        phase_view = ('curved_road' if row.get('map_lane_junction') else
                                                      'lane_centered_cruise' if state=='cruise' and
                                                      abs(row.get('lateral_m',1))<=.15 else None)
                                        if phase_view:
                                            view_path=OUTPUT/f'phase_6_{artifact_name or name}_{phase_view}.png'
                                            if not view_path.exists():
                                                cv2.imwrite(str(view_path),rendered)
                                    chase_screenshot=OUTPUT/f'phase_6_{artifact_name or name}_third_person.png'
                                    if chase_view is not None and tick>=20 and not chase_screenshot.exists():
                                        cv2.imwrite(str(chase_screenshot),chase_view)
                                    if dashboard.closed:
                                        break
                                guard.check(name,'loop')
                                if gui and len(statuses)%100==0:
                                    save_csv(OUTPUT/f'phase_6_{artifact_name or name}_partial.csv',statuses)
                                if fixture and sync.events:
                                    break
                        finally:
                            if gui:
                                spectator.set_transform(old_spectator)
                            Actuators(brake=1).apply(ego)
    finally:
        if dashboard:
            dashboard.destroy()
        report['collisions']=len(sync.events) if 'sync' in locals() else None
        report['sync']=sync.summary() if 'sync' in locals() else {}
        if 'decode_profile' in locals():
            report['decode_profile']={channel:list(samples) for channel,samples in decode_profile.items()}
        report['frames']=len(statuses)
        if statuses:
            save_csv(OUTPUT/f'phase_6_{artifact_name or name}.csv',statuses)
    return statuses


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('speed_control','steering','stationary','following','aeb','aeb_validation','cut_in','pedestrian',
                                       'interruption','collision_fixture','demo'))
    parser.add_argument('--seconds',type=float,default=None)
    parser.add_argument('--verify-display',action='store_true')
    parser.add_argument('--holdout',action='store_true',help='Use alternate seed and separate evidence')
    parser.add_argument('--seed',type=int, choices=(42,43,47),help='Select a documented scenario site')
    parser.add_argument('--load-town01',action='store_true',help='Transition idle Town10HD_Opt to Town01 under the local lock')
    parser.add_argument('--tag', help='Suffix for separate validation evidence')
    parser.add_argument('--no-chase',action='store_true',help='Omit the chase sensor in a GUI comparison run')
    parser.add_argument('--display-hz',type=int,choices=(5,10),default=10)
    parser.add_argument('--warm-aeb',action='store_true',help='Settle periodic sensors before the initial-speed AEB trial')
    parser.add_argument('--aeb-initial-speed',type=float,default=4.5,choices=(4.5,5.))
    parser.add_argument('--aeb-lead-distance',type=float,default=9.5,choices=(9.5,10.3))
    args=parser.parse_args()
    if args.warm_aeb and (args.mode!='aeb_validation' or not args.tag):
        parser.error('--warm-aeb requires an AEB validation run with a unique tag')
    if (args.aeb_initial_speed,args.aeb_lead_distance)!=(4.5,9.5) and (args.mode!='aeb_validation' or not args.tag):
        parser.error('Alternate AEB initial conditions require a uniquely tagged AEB trial')
    phase5b=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    settings=configuration(setup(),phase5b['selected'],phase5b['validated_paced_lag'])
    artifact_name=args.mode+'_holdout' if args.holdout else args.mode
    if args.tag:
        if not args.tag.isascii() or not args.tag.isalnum():
            parser.error('--tag must be ASCII alphanumeric')
        artifact_name+='_'+args.tag
    if args.holdout:
        settings=(replace(settings[0],seed=args.seed or 47),*settings[1:])
    elif args.seed is not None:
        if not args.tag:
            parser.error('--seed requires a unique --tag to preserve prior evidence')
        settings=(replace(settings[0],seed=args.seed),*settings[1:])
    cfg=Settings.load(ROOT/'configs/control.yaml')
    count=ceil((args.seconds if args.seconds is not None else 120 if args.mode=='demo' else 12)*10)
    if not 10<=count<=3000:
        parser.error('Duration must be 1–300 seconds')
    report=dict(status='FAIL',resources=[],seed=settings[0].seed,display_hz=args.display_hz,
                with_chase=args.mode=='demo' and not args.no_chase)
    try:
        sim=settings[0]
        client,local,remote=connect(sim)
        report['server']=[local,remote]
        with claim(client,args.load_town01):
            report['ownership']='local lock and observed idle asynchronous world'
            guard=ResourceGuard(report['resources'])
            if args.load_town01:
                world=client.get_world()
                original_map=world.get_map().name
                guard.check(args.mode,'before_map_transition',True)
                if not original_map.endswith('/Town01'):
                    client.load_world('Town01',reset_settings=False)
                world=client.get_world()
                if not world.get_map().name.endswith('/Town01') or world.get_settings().synchronous_mode:
                    raise RuntimeError('Town01 transition did not produce an asynchronous world')
                report['map_transition']={'from':original_map,'to':world.get_map().name}
                guard.check(args.mode,'after_map_transition',True)
                save_json(OUTPUT/f'phase_6_{artifact_name}_map_checkpoint.json',report)
                # Keep subsequent tick and cleanup RPCs bounded during recovery.
                client.set_timeout(8.)
                settings=(replace(settings[0],timeout=8.),*settings[1:])
            guard.check(args.mode,'before_gpu',True)
            report['preflight']=preflight(settings[2])
            detector=Detector(settings[2],ROOT)
            for _ in range(6):
                detector.infer(np.zeros((480,640,3),np.uint8),0,0.)
            scenario(args.mode,count,detector,settings,client,cfg,guard,report,args.mode=='demo',
                     args.verify_display,artifact_name,not args.no_chase,args.display_hz,args.warm_aeb,
                     args.aeb_initial_speed,args.aeb_lead_distance)
            report['status']='PASS' if report['world']['settings_restored'] and report['ego']['actor_cleanup_verified'] else 'FAIL'
    except Exception as exc:
        import traceback
        traceback.print_exc()
        report['error']=f'{type(exc).__name__}: {exc}'
    finally:
        save_json(OUTPUT/f'phase_6_{artifact_name}_evidence.json',report)
    return int(report['status']!='PASS')


if __name__=='__main__':
    raise SystemExit(main())

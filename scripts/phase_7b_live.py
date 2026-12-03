# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Independent lane diagnostics and separately tagged corrective live runs."""
import argparse
from contextlib import nullcontext
from dataclasses import replace
import json
from math import cos, radians, sin

import carla
import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_json
from scripts.control_live import claim, scenario
from scripts.detection_demo import preflight
from scripts.fusion_optimization import configuration
from scripts.integrated_perception_test import setup
from scripts.sensor_smoke_test import ResourceGuard
from src.control.controller import Settings
from src.perception.detector import Detector
from src.simulation.carla_client import connect

BATCH = OUTPUT / 'phase_7b_runs'


def local_coordinates(point, lane_pose):
    yaw = radians(lane_pose.rotation.yaw)
    dx = point.x-lane_pose.location.x
    dy = point.y-lane_pose.location.y
    return dx*cos(yaw)+dy*sin(yaw), -dx*sin(yaw)+dy*cos(yaw)


class LaneAudit:
    fog = False

    def __init__(self, fault=None, correct_steering=False, stopping_trial=False):
        self.fault = fault
        self.lane = None
        self.correct_steering = correct_steering
        self.stopping_trial = stopping_trial
        self.initialize_velocity_once = stopping_trial

    def record_site(self, world, pose, report):
        self.map = world.get_map()
        self.lane = self.map.get_waypoint(pose.location, lane_type=carla.LaneType.Driving)
        self.evidence = report
        report['site'] = dict(road=self.lane.road_id, lane=self.lane.lane_id,
                              width=self.lane.lane_width, yaw=self.lane.transform.rotation.yaw,
                              x=pose.location.x, y=pose.location.y, z=pose.location.z)

    def camera_context(self, world, ego, sensors, manager, report):
        self.events = []
        self.ego_box = ego.bounding_box
        from contextlib import contextmanager

        @contextmanager
        def invasion():
            bp = world.get_blueprint_library().find('sensor.other.lane_invasion')
            actor = world.spawn_actor(bp, carla.Transform(), attach_to=ego)
            actor.listen(lambda event: self.events.append(event.frame))
            try:
                yield
            finally:
                actor.stop()
                actor.destroy()
                report['lane_sensor_absent'] = manager.tick(world).find(actor.id) is None
                report['lane_invasion_frames'] = self.events
        return invasion()

    def injection(self, tick):
        return self.fault if 40 <= tick < 48 else None

    def capture(self, snapshot, targets):
        pass

    def record_lane(self, row, world, ego, pose, route):
        lane = self.map.get_waypoint(pose.location, lane_type=carla.LaneType.Driving)
        _, lateral = local_coordinates(pose.location, lane.transform)
        heading = (pose.rotation.yaw-lane.transform.rotation.yaw+180)%360-180
        pose_z = pose.location.z
        # Four ground-plane corners plus the four edge midpoints and center.
        margin = float('inf')
        sidewalk = False
        corners = []
        for a,b in [(-1,-1),(-1,1),(1,1),(1,-1),(-1,0),(1,0),(0,-1),(0,1),(0,0)]:
            p = self.ego_box.location
            local = carla.Location(x=p.x+a*self.ego_box.extent.x,
                                   y=p.y+b*self.ego_box.extent.y,z=p.z)
            point = pose.transform(local)
            point.z = pose_z
            # Query the intended lane on the same road, including adjacent sections.
            other = self.map.get_waypoint(point, lane_type=carla.LaneType.Driving)
            boundary = other if (other.road_id,other.lane_id)==(lane.road_id,lane.lane_id) else lane
            clearance = boundary.lane_width/2-abs(local_coordinates(point,boundary.transform)[1])
            margin = min(margin, clearance)
            actual = self.map.get_waypoint(point, project_to_road=False, lane_type=carla.LaneType.Sidewalk)
            sidewalk |= actual is not None
            corners.append((point.x,point.y))
        yaw = radians(lane.transform.rotation.yaw)
        half = lane.lane_width/2
        center = lane.transform.location
        row.update(lane_road=lane.road_id,lane_id=lane.lane_id,lane_width=lane.lane_width,
                   lane_x=center.x,lane_y=center.y,
                   left_x=center.x+half*sin(yaw),left_y=center.y-half*cos(yaw),
                   right_x=center.x-half*sin(yaw),right_y=center.y+half*cos(yaw),
                   lateral_m=lateral,heading_error_deg=heading,
                   footprint_margin_m=margin,sidewalk=sidewalk,footprint=corners[:4],
                   map_lane_junction=lane.is_junction, lane_invasion_seen=len(self.events))

    def evaluate(self, row, packet, rgb, lidar, detections, fused, tracks, projection, pose):
        row['packet_missing'] = ' '.join((*packet.missing,*packet.invalid))
        row['predicted_only_tracks'] = sum(t.predicted_only for t in tracks)
        row['fresh_tracks'] = sum(t.measurement_valid and not t.predicted_only for t in tracks)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('batch')
    p.add_argument('--mode', choices=('probe','geometry','topology','lane','fault','aeb','aebstopdev','demo'),default='lane')
    p.add_argument('--correct-steering',action='store_true')
    p.add_argument('--demo-seed',type=int,choices=(42,43,47),default=42)
    a = p.parse_args()
    if not a.batch.isascii() or not a.batch.isalnum():
        p.error('Batch name must be ASCII alphanumeric')
    target = BATCH/a.batch
    target.mkdir(parents=True,exist_ok=False)
    prior=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    settings=configuration(setup(),prior['selected'],prior['validated_paced_lag'])
    client,local,remote=connect(replace(settings[0],timeout=8.))
    with claim(client):
        if a.mode=='topology':
            road=client.get_world().get_map()
            counts={}
            samples=road.generate_waypoints(2.)
            for lane in samples:
                if lane.lane_type!=carla.LaneType.Driving or lane.is_junction:
                    continue
                for other in (lane.get_left_lane(),lane.get_right_lane()):
                    if other and other.lane_type==carla.LaneType.Driving and lane.lane_id*other.lane_id>0:
                        key=f'{lane.road_id}/{lane.lane_id}/{other.lane_id}'
                        counts[key]=counts.get(key,0)+1
            save_json(target/'topology.json',dict(map=road.name,spacing_m=2,waypoints=len(samples),
                                                    adjacent_same_direction_pairs=counts))
            return
        if a.mode=='geometry':
            from scripts.phase_7_report import read_csv
            world=client.get_world()
            road=world.get_map()
            probes=[]
            for seed in (42,43,47):
                data=read_csv(OUTPUT/f'phase_6_p7baccepttc001s{seed}.csv')[0]
                pose=carla.Transform(carla.Location(x=float(data['ego_x_m']),y=float(data['ego_y_m'])),
                                     carla.Rotation(yaw=float(data['ego_yaw_deg'])))
                lane=road.get_waypoint(pose.location,lane_type=carla.LaneType.Driving)
                pose.location.z=lane.transform.location.z
                spawn=pose.transform(carla.Location(x=16.,y=4.5))
                exact=road.get_waypoint(spawn,project_to_road=False,lane_type=carla.LaneType.Any)
                nearest=road.get_waypoint(spawn,lane_type=carla.LaneType.Driving)
                probes.append(dict(seed=seed,x=spawn.x,y=spawn.y,exact_surface=str(exact.lane_type) if exact else None,
                                   nearest_driving_road=nearest.road_id,nearest_driving_lane=nearest.lane_id,
                                   nearest_driving_offset_m=local_coordinates(spawn,nearest.transform)[1]))
            save_json(target/'cutin_geometry.json', dict(probes=probes))
            return
        if a.mode=='probe':
            world=client.get_world()
            first=world.wait_for_tick(5).frame
            last=world.wait_for_tick(5).frame
            settings=world.get_settings()
            dynamic=[a.id for a in world.get_actors() if a.type_id.startswith(('vehicle.','walker.','sensor.'))]
            save_json(target/'probe.json',dict(client=local,server=remote,frames=[first,last],
                                               map=world.get_map().name,synchronous=settings.synchronous_mode,
                                               fixed_delta_seconds=settings.fixed_delta_seconds,dynamic=dynamic))
            assert last>first and not dynamic and not settings.synchronous_mode
            return
        samples=[]
        ResourceGuard(samples).check('phase7b','preflight',True)
        save_json(target/'preflight.json',dict(client=local,server=remote,resources=samples,gpu=preflight(settings[2])))
        detector=Detector(settings[2],ROOT)
        for _ in range(6):
            detector.infer(np.zeros((480,640,3),np.uint8),0,0.)
    controller=Settings.load(ROOT/'configs/control.yaml')
    runs = {
        'lane': [('speed_control',seed,180,None) for seed in (42,43,47)],
        'fault': [('interruption',seed,85,fault) for fault in ('rgb','lidar') for seed in (42,43,47)],
        'aeb': [('aeb_validation',seed,80,None) for seed in (42,43,47)],
        'aebstopdev': [('aeb',seed,80,None) for seed in (42,43,47)],
        'demo': [('demo',a.demo_seed,1200,None)],
    }[a.mode]
    for mode,seed,frames,fault in runs:
        name=f'{a.batch}{mode}{seed}{fault or ""}'
        report=dict(resources=[],seed=seed,mode=mode,fault=fault,status='BLOCKED')
        with claim(client):
            try:
                run_settings=(replace(settings[0],seed=seed,timeout=8.),*settings[1:])
                scenario(mode,frames,detector,run_settings,client,controller,
                         ResourceGuard(report['resources']),report,gui=mode=='demo',
                         verify_display=mode=='demo',artifact_name=name,display_hz=5,
                         warm_aeb=a.mode=='aebstopdev',
                         validation=LaneAudit(fault,a.correct_steering,a.mode=='aebstopdev'))
                world=client.get_world()
                first=world.wait_for_tick(5).frame
                last=world.wait_for_tick(5).frame
                report['postcheck']=dict(frames=[first,last],asynchronous=not world.get_settings().synchronous_mode,
                                         dynamic=[x.id for x in world.get_actors() if x.type_id.startswith(('vehicle.','walker.','sensor.'))])
                report['status']='COMPLETE' if last>first and not report['postcheck']['dynamic'] and report['postcheck']['asynchronous'] else 'BLOCKED'
            except Exception as exc:
                report['error']=f'{type(exc).__name__}: {exc}'
            finally:
                report['telemetry']=f'results/phase_6_{name}.csv'
                save_json(target/f'{name}.json',report)
        print(name,report['status'],report.get('error',''),flush=True)
        if report['status']!='COMPLETE':
            break


if __name__=='__main__':
    main()

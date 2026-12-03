# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Town01-only road geometry audit and short pedestrian occupancy validation."""
import ast
from collections import deque
from dataclasses import replace
import json

import carla
import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.control_live import claim, scenario
from scripts.detection_demo import preflight
from scripts.fusion_optimization import configuration
from scripts.integrated_perception_test import setup
from scripts.perception_live_test import xyz
from scripts.phase_7_report import read_csv
from scripts.phase_7b_live import LaneAudit
from scripts.phase_7d_replay import result_row, target_label
from scripts.sensor_smoke_test import ResourceGuard
from src.calibration.transforms import apply, inverse
from src.control.controller import Settings
from src.perception.detector import Detector
from src.simulation.carla_client import connect


def heading_delta(first,second):
    return (first-second+180)%360-180


class Route:
    def __init__(self, waypoints):
        self.xy=np.array([(w.transform.location.x,w.transform.location.y) for w in waypoints])
        self.steps=np.diff(self.xy,axis=0)
        self.length=np.linalg.norm(self.steps,axis=1)
        self.progress=np.r_[0.,np.cumsum(self.length)]
        self.heading=np.degrees(np.arctan2(self.steps[:,1],self.steps[:,0]))
        self.waypoints=waypoints

    def nearest(self, xy, yaw, previous, behind, ahead):
        window=(self.progress[:-1]>=previous-behind)&(self.progress[:-1]<=previous+ahead)
        good=np.flatnonzero(window&(np.abs(heading_delta(self.heading,yaw))<=60)&(self.length>1e-6))
        if not len(good):
            return None
        steps=self.steps[good]
        delta=np.asarray(xy)-self.xy[good]
        fraction=np.clip(np.sum(delta*steps,axis=1)/self.length[good]**2,0,1)
        distance=np.linalg.norm(delta-steps*fraction[:,None],axis=1)
        pick=int(np.argmin(distance))
        i=int(good[pick])
        direction=self.steps[i]/self.length[i]
        lateral=float(direction[0]*delta[pick,1]-direction[1]*delta[pick,0])
        anchor=self.waypoints[i]
        next_anchor=self.waypoints[i+1]
        half=(anchor.lane_width+(next_anchor.lane_width-anchor.lane_width)*fraction[pick])/2
        return self.progress[i]+fraction[pick]*self.length[i],lateral,half,anchor,self.heading[i],distance[pick]


def reconstruct(road, site, initial_yaw):
    location=carla.Location(x=site['x'],y=site['y'],z=site['z'])
    anchor=road.get_waypoint(location,lane_type=carla.LaneType.Driving)
    if (anchor.road_id,anchor.lane_id)!=(site['road'],site['lane']):
        raise ValueError('Archived anchor road/lane differs from the live map')
    if abs(heading_delta(initial_yaw,anchor.transform.rotation.yaw))>30:
        raise ValueError('Archived spawn heading is incompatible with the route')
    path=[anchor]
    for _ in range(264):
        options=path[-1].next(.75)
        if not options:
            break
        yaw=path[-1].transform.rotation.yaw
        path.append(min(options,key=lambda w:abs(heading_delta(w.transform.rotation.yaw,yaw))))
    return Route(path)


def junction(world):
    road=world.get_map()
    output=[]
    for batch,seed in [('p7clanes',42),('p7clanes',43),('p7clanes',47),('p7clanedev43',43),('p7clanedev47',47)]:
        run=f'{batch}{seed}'
        path=OUTPUT/'phase_7c_runs'/batch/f'{run}.json'
        evidence=json.loads(path.read_text(encoding='utf-8'))
        rows=read_csv(ROOT/evidence['telemetry'])
        route=reconstruct(road,evidence['site'],float(rows[0]['ego_yaw_deg']))
        station=0.
        for row in rows:
            yaw=float(row['ego_yaw_deg'])
            center=route.nearest((float(row['ego_x_m']),float(row['ego_y_m'])),yaw,station,3,5)
            out=dict(run=run,seed=seed,frame=row['frame'],original_road=row['lane_road'],original_lane=row['lane_id'],
                     original_heading_error_deg=float(row['heading_error_deg']),original_lateral_m=float(row['lateral_m']),
                     original_margin_m=float(row['footprint_margin_m']),sidewalk=row['sidewalk']=='True',
                     junction=row['map_lane_junction']=='True',route_association='UNKNOWN')
            if center is not None:
                station,lat,half,lane,yaw_route,distance=center
                samples=np.asarray(ast.literal_eval(row['footprint']))
                samples=np.vstack([samples,(samples+np.roll(samples,1,axis=0))/2,samples.mean(axis=0)])
                hits=[route.nearest(point,yaw,station,5,5) for point in samples]
                margins=[float(hit[2]-hit[5]) for hit in hits if hit is not None]
                out.update(route_association='DIRECTION_COMPATIBLE',route_road=lane.road_id,
                           route_lane=lane.lane_id,route_heading_error_deg=float(heading_delta(yaw,yaw_route)),
                           route_lateral_m=lat,route_margin_m=min(margins) if len(margins)==len(samples) else None,
                           route_station_m=float(station),route_sample_half_width_m=float(half))
            output.append(out)
    save_csv(OUTPUT/'phase_7d_junction_evaluation.csv',output)


class PedestrianAudit(LaneAudit):
    def __init__(self,mount):
        super().__init__(correct_steering=True)
        self.mount=mount
        self.history=deque(maxlen=2)
        self.rows=[]

    def capture(self,snapshot,targets):
        actors=[(spec[0],xyz(actor.bounding_box.get_world_vertices(snapshot.find(actor.id).get_transform())))
                for actor,spec,_ in targets]
        self.history.append((snapshot.frame,actors))

    def evaluate(self,row,packet,rgb,lidar,detections,fused,tracks,projection,pose):
        frame,actors=self.history[0]
        if packet.frame!=frame:
            raise RuntimeError('Actor snapshot and LiDAR acquisition mismatch')
        ref=[dict(annotation=dict(class_name=kind),actor_corners_ego_m=apply(inverse(pose),cloud))
             for kind,cloud in actors]
        truth,kinds=target_label(ref,len(actors),False)
        self.rows.append(result_row('holdout','town01_pedestrian_fixture',frame,truth,kinds,'fresh',lidar,
                                    row['application_timestamp_s'],self.mount,
                                    dict(seed=43,reference_actors=len(actors),expected_actors=len(actors),
                                         unresolved_central_boxes=sum(not o.valid and o.box[0]<=390.4 and o.box[2]>=249.6 for o in fused),
                                         motion_geometry='straight_ego_volume')))


def main():
    output=OUTPUT/'phase_7d_live_occupancy.json'
    if output.exists():
        raise RuntimeError('Preserve prior live evidence')
    prior=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    settings=configuration(setup(),prior['selected'],prior['validated_paced_lag'])
    client,local,remote=connect(replace(settings[0],timeout=8.))
    evidence=dict(status='BLOCKED',resources=[],client=local,server=remote)
    audit=PedestrianAudit(settings[7])
    try:
        with claim(client):
            world=client.get_world()
            junction(world)
            guard=ResourceGuard(evidence['resources'])
            guard.check('phase7d','preflight',True)
            evidence['hardware']=preflight(settings[2])
            detector=Detector(settings[2],ROOT)
            for _ in range(6):
                detector.infer(np.zeros((480,640,3),dtype=np.uint8),0,0.)
            controller=Settings.load(ROOT/'configs/control.yaml')
            sim=replace(settings[0],seed=43,timeout=8.)
            scenario('pedestrian',65,detector,(sim,*settings[1:]),client,controller,guard,evidence,
                     artifact_name='p7dPedestrian',validation=audit)
            world=client.get_world()
            first=world.wait_for_tick(5).frame
            last=world.wait_for_tick(5).frame
            dynamics=[actor.id for actor in world.get_actors() if actor.type_id.startswith(('vehicle.','walker.','sensor.'))]
            state=world.get_settings()
            evidence['cleanup']=dict(map=world.get_map().name,frames=[first,last],asynchronous=not state.synchronous_mode,
                                     fixed_delta_seconds=state.fixed_delta_seconds,dynamic=dynamics)
            if last>first and not dynamics and not state.synchronous_mode and evidence['world']['settings_restored']:
                evidence['status']='COMPLETE'
    finally:
        evidence['rows']=audit.rows
        save_json(output,evidence)


if __name__=='__main__':
    main()

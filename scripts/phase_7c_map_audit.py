# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Owned, read-only adjacent-lane geometry survey across optimized maps."""
import sys
from dataclasses import replace

import carla

from scripts.calibration_demo import OUTPUT, save_json
from scripts.control_live import claim
from scripts.integrated_perception_test import setup
from scripts.sensor_smoke_test import ResourceGuard
from src.simulation.carla_client import connect


def survey(world):
    road=world.get_map()
    samples=road.generate_waypoints(2.)
    pairs={}
    for lane in samples:
        if lane.lane_type!=carla.LaneType.Driving or lane.is_junction or lane.lane_width<3.:
            continue
        for neighbor in (lane.get_left_lane(),lane.get_right_lane()):
            if (neighbor is None or neighbor.lane_type!=carla.LaneType.Driving
                    or neighbor.is_junction or neighbor.lane_width<3. or lane.lane_id*neighbor.lane_id<=0):
                continue
            yaw=(lane.transform.rotation.yaw-neighbor.transform.rotation.yaw+180)%360-180
            if abs(yaw)>10:
                continue
            key=f'{lane.road_id}/{lane.section_id}/{lane.lane_id}/{neighbor.lane_id}'
            if key not in pairs:
                p=lane.transform.location
                pairs[key]=dict(road=lane.road_id,section=lane.section_id,lane=lane.lane_id,neighbor=neighbor.lane_id,
                                lane_width=lane.lane_width,neighbor_width=neighbor.lane_width,
                                x=p.x,y=p.y,s=lane.s,samples=0)
            pairs[key]['samples']+=1
    return dict(map=road.name,waypoints=len(samples),pairs=list(pairs.values()))


def main():
    report=dict(status='BLOCKED',resources=[])
    path=OUTPUT/'phase_7c_map_audit.json'
    if path.exists():
        raise RuntimeError('Preserve the existing geometry audit')
    client,local,remote=connect(replace(setup()[0],timeout=40.))
    guard=ResourceGuard(report['resources'])
    with claim(client):
        world=client.get_world()
        report.update(client=local,server=remote,town01=survey(world))
        original=str(world.get_map().name).rsplit('/',1)[-1]
        available={entry.rsplit('/',1)[-1] for entry in client.get_available_maps()}
        if 'Town04_Opt' not in available:
            report['error']='Town04_Opt unavailable'
            save_json(path,report)
            return 1
        try:
            guard.check('geometry','before_map_transition',True)
            alternative=client.load_world('Town04_Opt',reset_settings=False)
            guard.check('geometry','after_map_transition',True)
            first=alternative.wait_for_tick(8).frame
            last=alternative.wait_for_tick(8).frame
            if last<=first or alternative.get_settings().synchronous_mode:
                raise RuntimeError('Alternative map failed asynchronous responsiveness')
            report['alternative']=survey(alternative)
            report['alternative_frames']=[first,last]
        except RuntimeError as exc:
            report['error']=str(exc)
        finally:
            try:
                current=client.get_world()
                if current.get_map().name.rsplit('/',1)[-1]!=original:
                    current=client.load_world(original,reset_settings=False)
                first=current.wait_for_tick(8).frame
                last=current.wait_for_tick(8).frame
                state=current.get_settings()
                remaining=[actor.id for actor in current.get_actors() if actor.type_id.startswith(('vehicle.','walker.','sensor.'))]
                report['restoration']=dict(map=current.get_map().name,asynchronous=not state.synchronous_mode,
                                           fixed_delta_seconds=state.fixed_delta_seconds,frames=[first,last],dynamic=remaining)
                report['status']='PASS' if 'alternative' in report and last>first and not remaining and not state.synchronous_mode else 'BLOCKED'
            finally:
                save_json(path,report)
    print(report['status'],flush=True)
    return int(report['status']!='PASS')


if __name__=='__main__':
    sys.exit(main())

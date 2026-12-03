# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Evaluate saved real sensor data and separately captured actor references."""

from collections import Counter, defaultdict
from dataclasses import replace
import json
import os
from pathlib import Path

import cv2
import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json, successful_recording
from scripts.fusion_demo import panels
from scripts.integrated_perception_test import DATA_ROOT, setup
from src.calibration.extrinsics import perturb
from src.calibration.transforms import apply
from src.fusion.association import fuse
from src.fusion.distance_estimation import error_metrics
from src.perception.detection_types import Detection
from src.perception.evaluation import Annotation, match
from src.sensors.replay import Replay
from src.tracking.metrics import continuity
from src.tracking.multi_object_tracker import MultiObjectTracker


def scenarios():
    return [('nominal',(0,0,0),(0,0,0))]+[
        (f'yaw_{value:g}_deg',(0,0,value),(0,0,0)) for value in (.5,1,2,5)
    ]+[(f'lateral_{value:g}_m',(0,0,0),(0,value,0)) for value in (.02,.05,.1,.2)]


def track_summary(samples, tracker_history, name, subset):
    histories = [continuity(ids) for (condition, group, _),ids in tracker_history.items() if condition==name and group==subset]
    total = sum(row['eligible'] for row in histories)
    supported = [row for row in samples if row['scenario']==name and row['subset']==subset]
    fresh = [row for row in supported if row['track_id'] is not None]
    return dict(calibration_id=name, subset=subset, eligible=total, covered=sum(x['covered'] for x in histories),
                coverage=sum(x['covered'] for x in histories)/total if total else None,
                identity_switches=sum(x['identity_switches'] for x in histories),
                fragmentation=sum(x['fragments'] for x in histories),
                mean_initialization_s=float(np.mean([x['initialization_s'] for x in fresh if x['initialization_s'] is not None]))
                if any(x['initialization_s'] is not None for x in fresh) else None)


def fault_run(records, setting, fault):
    _,_,_,fusion,tracking,camera,extrinsic,mount=setting
    tracker=MultiObjectTracker(tracking)
    rows=[]
    for index,(packet, row) in enumerate(records):
        missing = 10 <= index < 14 or index >= 20
        rgb=packet.measurements['rgb'] if not (missing and fault=='rgb') else None
        lidar=packet.measurements['lidar'] if not (missing and fault=='lidar') else None
        detections=[Detection(**item) for item in row['detections']] if rgb else []
        fused,_=fuse(detections,rgb,lidar,camera,extrinsic,mount,fusion)
        tracked=tracker.update(packet.frame,packet.timestamp,fused,np.array(row['ego_pose']),
                               np.array(row['ego_velocity']),row['yaw_rate'],(fault,) if missing else ())
        target=next(iter(tracked),None)
        rows.append(dict(fault=fault,index=index,frame=packet.frame,missing=missing,
                         measurement_count=sum(item.valid for item in fused),camera_only=sum(not item.valid for item in fused),
                         explicit_health=bool(missing and (not target or fault in target.sensor_health)),
                         track_id=target.track_id if target else None,predicted_only=target.predicted_only if target else None,
                         age_s=target.measurement_age_s if target else None,
                         uncertainty=target.position_std_m[0] if target else None))
    recovery=(rows[9]['track_id'] is not None and rows[14]['track_id']==rows[9]['track_id']
              and rows[14]['predicted_only'] is False)
    short=rows[10:14]
    good=(all(x['measurement_count']==0 and x['explicit_health'] for x in rows if x['missing'])
          and all(x['predicted_only'] for x in short)
          and all(b['age_s']>a['age_s'] and b['uncertainty']>a['uncertainty'] for a,b in zip(short,short[1:]))
          and recovery and rows[-1]['track_id'] is None)
    return rows, bool(good)


def plot_metrics(rows, velocity):
    os.environ['MPLCONFIGDIR']=str(ROOT/'.cache/matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for filename, values, ylabel in (
        ('distance_error',[(r['method'],r['mae']) for r in rows if r['subset']=='nominal' and r['bin']=='all'],'Longitudinal MAE (m)'),
        ('velocity_comparison',[(r['method'],r['mae']) for r in velocity if r['subset']=='nominal' and r['axis']=='longitudinal' and r['interval']=='post_init'],'Relative velocity MAE (m/s)'),
    ):
        fig,ax=plt.subplots(figsize=(7,4.2),layout='constrained')
        values=[(label,value) for label,value in values if value is not None]
        ax.bar([x[0] for x in values],[x[1] for x in values])
        ax.set(ylabel=ylabel,title='Phase 5 | recorded CARLA nominal evaluation')
        ax.grid(axis='y',alpha=.25)
        fig.savefig(OUTPUT/f'phase_5_{filename}.png',dpi=140)
        plt.close(fig)


def run(evidence, *, settings=None, capture=None, data_root=DATA_ROOT, output_prefix='phase_5',
        save_artifacts=True, sensitivity_enabled=True, fault_enabled=True):
    settings=setup() if settings is None else settings
    _,_,detector,fusion,tracking,camera,extrinsic,mount=settings
    if capture is None:
        capture=json.loads((OUTPUT/'phase_5_capture_evidence.json').read_text(encoding='utf-8'))
    phase4=json.loads((ROOT/'reports/phase_4_validation.json').read_text(encoding='utf-8-sig'))
    root4=Path(phase4['capture']['recording'])
    evidence['phase4_recording_check']=dict(path=str(root4),contents=sorted(x.name for x in root4.iterdir()),
                                           synchronized_lidar_available=(root4/'lidar').is_dir())
    if capture['status']!='PASS':
        raise RuntimeError('Phase 5 capture is incomplete')
    outcomes=[]
    history=defaultdict(list)
    interruptions=[]
    faults={}
    representative=False
    negative = Replay(successful_recording())
    evidence['phase2_negative_frames']=0
    for packet in negative.packets():
        objects,_=fuse([],packet.measurements['rgb'],packet.measurements['lidar'],camera,extrinsic,mount,fusion)
        if objects or not packet.valid:
            raise RuntimeError('Phase 2 negative control failed')
        evidence['phase2_negative_frames']+=1
    for scene in capture['scenes']:
        name, subset=scene['scenario'],scene['subset']
        path=Path(scene['recording']).resolve(strict=True)
        if not path.is_relative_to(data_root):
            raise ValueError('Capture path outside Phase 5 data root')
        rows=[json.loads(line) for line in (path/'evaluation.jsonl').read_text(encoding='utf-8').splitlines()]
        cases=scenarios() if subset=='nominal' and sensitivity_enabled else scenarios()[:1]
        trackers={key:MultiObjectTracker(tracking) for key,_,_ in cases}
        transforms={key:perturb(extrinsic,angle,offset) for key,angle,offset in cases}
        replay=Replay(path)
        last_truth={}
        first_seen={}
        fault_records=[]
        for packet, row in zip(replay.packets(),rows,strict=True):
            if not packet.valid or packet.frame!=row['frame'] or abs(packet.timestamp-row['timestamp'])>1e-4:
                raise ValueError('Evaluation references do not align with replay')
            pose=np.array(row['ego_pose'])
            vel=np.array(row['ego_velocity'])
            yaw=row['yaw_rate']
            labels=[Annotation(**ref['annotation']) for ref in row['references']]
            refs={ref['annotation']['actor_id']:ref for ref in row['references']}
            eligible=[a for a in labels if not a.ignored and 5<=refs[a.actor_id]['surface_x_m']<=30]
            detections=[Detection(**item) for item in row['detections']]
            good,_,_,_=match(detections,eligible,detector.confidence,detector.evaluation_iou)
            matched={a.actor_id:d for d,a in good}
            rgb,lidar=[packet.measurements[key] for key in ('rgb','lidar')]
            if name=='stationary_a' and fault_enabled:
                fault_records.append((packet,row))
            for condition,_,_ in cases:
                fused,projection=fuse(detections,rgb,lidar,camera,transforms[condition],mount,fusion,condition)
                objects={x.detection_id:x for x in fused}
                tracks=trackers[condition].update(packet.frame,packet.timestamp,fused,pose,vel,yaw)
                updates={x.detection_id:x for x in tracks if x.measurement_valid}
                fresh={key:x for key,x in updates.items() if x.state=='confirmed'}
                if save_artifacts and condition=='nominal' and not representative and name=='faster_a' and any(t.state=='confirmed' for t in tracks):
                    image,bev=panels(rgb.data,lidar.data,fused,tracks,projection,(),{},None)
                    for filename,pixels in (('fusion_overlay',image),('bird_eye_view',bev),
                                            ('tracking_visualization',np.hstack((image,bev)))):
                        if not cv2.imwrite(str(OUTPUT/f'{output_prefix}_{filename}.png'),pixels):
                            raise OSError('Could not write actual CARLA visualization')
                    evidence['representative_frame']=packet.frame
                    representative=True
                for a in eligible:
                    reference=refs[a.actor_id]
                    position=reference['surface_x_m']
                    lateral=reference['surface_y_m']
                    prev=last_truth.get(a.actor_id)
                    rate=None if prev is None else (position-prev[0])/(packet.timestamp-prev[2])
                    lateral_rate=None if prev is None else (lateral-prev[1])/(packet.timestamp-prev[2])
                    d=matched.get(a.actor_id)
                    obj=objects[d.detection_id] if d else None
                    track=fresh.get(d.detection_id) if d else None
                    update=updates.get(d.detection_id) if d else None
                    history[condition,subset,(name,a.actor_id)].append(track.track_id if track else None)
                    key=(condition,a.actor_id)
                    first_seen.setdefault(key,packet.timestamp)
                    init=packet.timestamp-first_seen[key] if track and not any(
                        old is not None for old in history[condition,subset,(name,a.actor_id)][:-1]) else None
                    outside=None
                    if obj and obj.valid:
                        corners=np.asarray(reference['actor_corners_ego_m'])
                        points=apply(mount,lidar.data[list(obj.selected_indices),:3])
                        outside=float(np.mean(np.any((points<corners.min(0)-.35)|(points>corners.max(0)+.35),axis=1)))
                    forward_world=pose[:2,0]
                    world_reference=rate+float(vel@forward_world)-yaw*lateral if rate is not None else None
                    outcomes.append(dict(scenario=condition,scene=name,subset=subset,actor_id=a.actor_id,frame=packet.frame,
                                         class_name=a.class_name,distance=position,matched=d is not None,
                                         candidates=obj.candidate_count if obj else 0, selected=len(obj.selected_indices) if obj else 0,
                                         robust=obj.ego_xyz_m[0]-position if obj and obj.valid else None,
                                         mean=obj.naive_mean_x_m-position if obj and obj.naive_mean_x_m is not None else None,
                                         median=obj.median_x_m-position if obj and obj.median_x_m is not None else None,
                                         track_id=track.track_id if track else None, initialization_s=init,
                                         track_age_s=update.track_age_s if update else None, foreground_outside_fraction=outside,
                                         position_error_m=track.ego_xy_m[0]-position if track else None,
                                         longitudinal=update.relative_velocity_mps[0]-rate if update and rate is not None else None,
                                         lateral=update.relative_velocity_mps[1]-lateral_rate if update and lateral_rate is not None else None,
                                         raw_longitudinal=update.raw_relative_velocity_mps[0]-rate if update and rate is not None and update.raw_relative_velocity_mps else None,
                                         raw_lateral=update.raw_relative_velocity_mps[1]-lateral_rate if update and lateral_rate is not None and update.raw_relative_velocity_mps else None,
                                         world_longitudinal=float(np.asarray(update.world_velocity_mps)@forward_world)-world_reference
                                         if update and world_reference is not None else None,
                                         raw_world_longitudinal=update.raw_relative_velocity_mps[0]+float(vel@forward_world)
                                         -yaw*update.ego_xy_m[1]-world_reference if update and update.raw_relative_velocity_mps
                                         and world_reference is not None else None,
                                         position_std_m=track.position_std_m[0] if track else None))
            last_truth={a.actor_id:(refs[a.actor_id]['surface_x_m'],refs[a.actor_id]['surface_y_m'],packet.timestamp) for a in eligible}
        if replay.errors:
            raise ValueError(f'Replay error: {replay.errors}')
        if fault_records:
            for fault in ('rgb','lidar'):
                rows,passed=fault_run(fault_records,settings,fault)
                interruptions.extend(rows)
                faults[fault]=passed
    distance=[]
    velocity=[]
    track_rows=[]
    for subset in ('nominal','stress'):
        selected=[row for row in outcomes if row['scenario']=='nominal' and row['subset']==subset]
        for bin_label, group in [('all', selected), *[
            (f'range_{low}_{high}',[r for r in selected if low<=r['distance']<high]) for low,high in ((5,10),(10,20),(20,31))
        ], *[(f'points_{low}_{high}',[r for r in selected if low<=r['candidates']<high]) for low,high in ((0,3),(3,8),(8,100000))],
           *[(cls,[r for r in selected if r['class_name']==cls]) for cls in ('car','person')]]:
            matched_count=sum(row['matched'] for row in group)
            valid=sum(row['robust'] is not None for row in group)
            for method in ('mean','median','robust'):
                distance.append(dict(subset=subset,bin=bin_label,method=method,eligible=len(group),matched=matched_count,
                                     valid=valid,valid_rate=valid/matched_count if matched_count else None,
                                     end_to_end=valid/len(group) if group else None,
                                     **error_metrics([r[method] for r in group if r['robust'] is not None])))
        for interval in ('all','post_init'):
            group=selected if interval=='all' else [r for r in selected if r['track_age_s'] is not None and r['track_age_s']>=1.]
            for axis in ('longitudinal','lateral','world_longitudinal'):
                comparable=[r for r in group if r[axis] is not None and r['raw_'+axis] is not None]
                for method,key in (('raw', 'raw_'+axis),('Kalman',axis)):
                    velocity.append(dict(subset=subset,interval=interval,axis=axis,method=method,
                                         **error_metrics([r[key] for r in comparable])))
        tracked=track_summary(outcomes,history,'nominal',subset)
        tracked['position_rmse_m']=error_metrics([r['position_error_m'] for r in selected if r['position_error_m'] is not None])['rmse']
        track_rows.append(tracked)
    sensitivity=[]
    for case, _, _ in (scenarios() if sensitivity_enabled else scenarios()[:1]):
        group=[r for r in outcomes if r['scenario']==case and r['subset']=='nominal']
        count=sum(r['matched'] for r in group)
        valid=[r for r in group if r['robust'] is not None]
        sensitivity.append(dict(**track_summary(outcomes,history,case,'nominal'),matched=count,valid=len(valid),
                                valid_rate=len(valid)/count if count else None,
                                foreground_outside_fraction=float(np.mean([r['foreground_outside_fraction'] for r in valid])) if valid else None,
                                **error_metrics([r['robust'] for r in valid])))
    for name,rows in (('distance_metrics',distance),('velocity_metrics',velocity),('tracking_metrics',track_rows),
                      ('sensor_interruption',interruptions),('calibration_sensitivity',sensitivity),
                      ('evaluation_samples',outcomes)):
        if save_artifacts and rows:
            save_csv(OUTPUT/f'{output_prefix}_{name}.csv',rows)
    if save_artifacts and output_prefix == 'phase_5':
        plot_metrics(distance,velocity)
    primary=next(r for r in distance if r['subset']=='nominal' and r['bin']=='all' and r['method']=='robust')
    primary_vel=next(r for r in velocity if r['subset']=='nominal' and r['interval']=='post_init' and r['axis']=='longitudinal' and r['method']=='Kalman')
    evidence.update(distance=distance,velocity=velocity,tracking=track_rows,sensitivity=sensitivity,faults=faults,
                    primary_distance=primary,primary_velocity=primary_vel,
                    checks=dict(distance=primary['mae'] is not None and primary['mae']<=1.5,
                                valid_rate=primary['valid_rate'] is not None and primary['valid_rate']>=.90,
                                velocity=primary_vel['mae'] is not None and primary_vel['mae']<=1.5,
                                both_interruptions=not fault_enabled or (len(faults)==2 and all(faults.values())),
                                negative=evidence['phase2_negative_frames']==100))
    evidence['status']='PASS' if all(evidence['checks'].values()) else 'FAIL'


def main():
    report={'status':'FAIL'}
    try:
        run(report)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        report['error']=f'{type(exc).__name__}: {exc}'
    save_json(OUTPUT/'phase_5_evaluation_evidence.json',report)
    print(json.dumps({key:report[key] for key in ('status','checks','primary_distance','primary_velocity','error') if key in report},indent=2))
    return int(report['status']!='PASS')


if __name__=='__main__':
    raise SystemExit(main())

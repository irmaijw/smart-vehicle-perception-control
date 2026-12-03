# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Paired calibration sensitivity on immutable Phase 5B recorded sensor frames."""
import json
from collections import defaultdict
from dataclasses import replace
from pathlib import Path

import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.fusion_optimization import DATA_ROOT, configuration
from scripts.integrated_perception_test import setup
from src.calibration.extrinsics import perturb
from src.calibration.projection import project
from src.fusion.association import fuse
from src.perception.detection_types import Detection
from src.perception.evaluation import Annotation, match
from src.sensors.replay import Replay
from src.tracking.metrics import continuity
from src.tracking.multi_object_tracker import MultiObjectTracker


def conditions():
    yield 'nominal', 0., (0,0,0), (0,0,0)
    for axis, values in (('pitch',(-5,-3,-2,-1,1,2,3,5)),('yaw',(-5,-3,-2,-1,1,2,3,5))):
        for value in values:
            yield axis, value, (0,value,0) if axis=='pitch' else (0,0,value), (0,0,0)
    for value in (-.10,-.05,.05,.10):
        yield 'translation_y',value,(0,0,0),(0,value,0)


def classify(audit, minimum):
    for key, reason in (('full_box','too_few_projected_in_box'),('inset_box','box_inset'),
                        ('after_ownership','exclusive_association'),('after_height','height_filter')):
        if audit[key]<minimum:
            return reason
    return 'depth_cluster_or_quality'


def run(association_only=False):
    prior=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    capture=prior['experiment']['holdout']['capture']
    settings=configuration(setup(),prior['selected'],prior['validated_paced_lag'])
    _,_,detector,fusion,tracking,camera,extrinsic,mount=settings
    results=[]
    misses=[]
    for scene in capture['scenes']:
        path=Path(scene['recording']).resolve(strict=True)
        if not path.is_relative_to(DATA_ROOT):
            raise ValueError('Capture path escaped Phase 5B recording root')
        data=[json.loads(line) for line in (path/'evaluation.jsonl').read_text(encoding='utf-8').splitlines()]
        cases = list(conditions()) if not association_only else [
            ('nominal',0.,(0,0,0),(0,0,0)), ('full_box',0.,(0,0,0),(0,0,0)),
        ]
        plate={ (axis,v): (perturb(extrinsic,rot,xyz), MultiObjectTracker(tracking), defaultdict(list))
                for axis,v,rot,xyz in cases}
        last={}
        for packet,row in zip(Replay(path).packets(),data,strict=True):
            if not packet.valid or packet.frame!=row['frame'] or abs(packet.timestamp-row['timestamp'])>1e-4:
                raise ValueError('Reference did not match recorded sensor bundle')
            rgb,lidar=[packet.measurements[key] for key in ('rgb','lidar')]
            ref={r['annotation']['actor_id']:r['surface_x_m'] for r in row['references']}
            labels=[Annotation(**r['annotation']) for r in row['references']]
            eligible=[a for a in labels if not a.ignored and 5<=ref[a.actor_id]<=30]
            predictions=[Detection(**d) for d in row['detections']]
            good,_,_,_=match(predictions,eligible,detector.confidence,detector.evaluation_iou)
            matched={a.actor_id:d for d,a in good}
            base=project(lidar.data,extrinsic,camera,minimum_depth=fusion.minimum_depth_m)
            pose=np.asarray(row['ego_pose'])
            for (axis,v),(matrix,tracker,accum) in plate.items():
                audit={}
                fusion_config=replace(fusion,inset_fraction=0.) if axis=='full_box' else fusion
                fused,projection=fuse(predictions,rgb,lidar,camera,matrix,mount,fusion_config,audit=audit)
                tracks=tracker.update(packet.frame,packet.timestamp,fused,pose,np.asarray(row['ego_velocity']),row['yaw_rate'])
                tracked={t.detection_id:t for t in tracks if t.measurement_valid and t.state=='confirmed'}
                objects={obj.detection_id:obj for obj in fused}
                _, a, b=np.intersect1d(projection.indices,base.indices,return_indices=True)
                residual=np.sum((projection.pixels[a]-base.pixels[b])**2,axis=1)
                accum['projection_sum'].append(float(residual.sum()))
                accum['projection_n'].append(len(residual))
                accum['all_projected'].append(len(projection.indices))
                for label in eligible:
                    actor=label.actor_id
                    det=matched.get(actor)
                    obj=objects.get(det.detection_id) if det else None
                    tr=tracked.get(det.detection_id) if det else None
                    accum['eligible'].append(1)
                    accum['matched'].append(det is not None)
                    accum['valid'].append(bool(obj and obj.valid))
                    accum[('track',actor)].append(tr.track_id if tr else None)
                    if det:
                        accum['inside'].append(audit[det.detection_id]['full_box'])
                    if obj and obj.valid:
                        accum['distance'].append(abs(obj.ego_xyz_m[0]-ref[actor]))
                    elif axis=='nominal':
                        misses.append(dict(scene=scene['scenario'],frame=packet.frame,actor=actor,distance_m=ref[actor],
                                           cause=classify(audit[det.detection_id],3) if det else 'no_accepted_matching_detection'))
                    if tr and actor in last:
                        previous,time=last[actor]
                        speed=(ref[actor]-previous)/(packet.timestamp-time)
                        accum['velocity'].append(abs(tr.relative_velocity_mps[0]-speed))
            last={a.actor_id:(ref[a.actor_id],packet.timestamp) for a in eligible}
        for (axis,value),(_,_,d) in plate.items():
            eligible=sum(d['eligible'])
            matched=sum(d['matched'])
            valid=sum(d['valid'])
            tracks=[continuity(v) for k,v in d.items() if isinstance(k,tuple)]
            results.append(dict(scene=scene['scenario'],subset=scene['subset'],axis=axis,value=value,eligible=eligible,matched=matched,valid=valid,
                                matched_coverage=valid/matched if matched else None,
                                invalid_rate=1-valid/matched if matched else None,
                                end_to_end=valid/eligible if eligible else None,
                                projection_rmse_px=(sum(d['projection_sum'])/sum(d['projection_n']))**.5 if sum(d['projection_n']) else None,
                                common_projection_samples=sum(d['projection_n']),in_box_points=sum(d['inside']),
                                distance_mae=float(np.mean(d['distance'])) if d['distance'] else None,
                                velocity_mae=float(np.mean(d['velocity'])) if d['velocity'] else None,
                                track_coverage=sum(t['covered'] for t in tracks)/eligible if eligible else None,
                                id_switches=sum(t['identity_switches'] for t in tracks)))
        print(scene['scenario'],len(data),'paired frames',flush=True)
    if association_only:
        save_csv(OUTPUT/'phase_7b_association_candidate.csv',results)
        return
    save_csv(OUTPUT/'phase_7b_calibration_paired_sweep.csv',results)
    save_csv(OUTPUT/'phase_7b_fusion_failure_breakdown.csv',misses)
    save_json(OUTPUT/'phase_7b_calibration_replay.json',dict(sweep=results,misses=len(misses)))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes=plt.subplots(2,2,figsize=(10,7),layout='constrained')
    for idx,axis in enumerate(('pitch','yaw')):
        for scene in capture['scenes']:
            name=scene['scenario']
            rows=sorted([r for r in results if r['scene']==name and r['axis'] in ('nominal',axis)],key=lambda x:x['value'])
            axes[idx,0].plot([r['value'] for r in rows],[r['projection_rmse_px'] for r in rows],'.-',label=name)
            axes[idx,1].plot([r['value'] for r in rows],[r['matched_coverage'] for r in rows],'.-',label=name)
        axes[idx,0].set(ylabel='Projection RMSE (px)',xlabel=f'{axis} (deg)')
        axes[idx,1].set(ylabel='Matched range coverage',xlabel=f'{axis} (deg)')
    axes[0,0].legend(fontsize=7)
    fig.savefig(OUTPUT/'phase_7b_calibration_sensitivity.png',dpi=140)


def verify_established_holdout():
    from scripts.fusion_evaluation import run as evaluate

    prior=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    saved=prior['experiment']['holdout']
    settings=configuration(setup(),prior['selected'],prior['validated_paced_lag'])
    results={}
    evaluate(results,settings=settings,capture=saved['capture'],data_root=DATA_ROOT,
             save_artifacts=False,sensitivity_enabled=False,fault_enabled=False)
    keys=('primary_distance','primary_velocity','tracking')
    same=all(results[key]==saved['evaluation'][key] for key in keys)
    save_json(OUTPUT/'phase_7b_perception_regression.json',dict(status='PASS' if same else 'FAIL',
              exact_summary_match=same,**{key:results[key] for key in keys}))
    return int(not same)


if __name__=='__main__':
    import argparse

    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--association-candidate',action='store_true')
    parser.add_argument('--verify-established',action='store_true')
    args=parser.parse_args()
    if args.verify_established:
        raise SystemExit(verify_established_holdout())
    run(args.association_candidate)

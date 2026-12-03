# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Audit the preserved Phase 5 return funnel and summarize Phase 5B measurements."""

import json
import os
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_csv, save_json
from scripts.fusion_demo import panels
from scripts.integrated_perception_test import setup
from src.fusion.association import fuse
from src.perception.detection_types import Detection
from src.perception.evaluation import Annotation, match
from src.sensors.replay import Replay


def audit_recordings(scenes, settings, candidate):
    _,_,detector,fusion,_,camera,extrinsic,mount=settings
    rows=[]
    visual_saved=False
    for scene in scenes:
        path=Path(scene['recording'])
        references=(json.loads(line) for line in (path/'evaluation.jsonl').read_text(encoding='utf-8').splitlines())
        replay=Replay(path)
        for packet, entry in zip(replay.packets(),references,strict=True):
            if not packet.valid or packet.frame!=entry['frame'] or abs(packet.timestamp-entry['timestamp'])>fusion.timestamp_tolerance_s:
                raise ValueError('Invalid or misaligned forensic input')
            rgb,lidar = [packet.measurements[key] for key in ('rgb','lidar')]
            detections=[Detection(**item) for item in entry['detections']]
            audit={}
            objects,projection=fuse(detections,rgb,lidar,camera,extrinsic,mount,fusion,audit=audit)
            ref={item['annotation']['actor_id']:item for item in entry['references']}
            annotations=[Annotation(**item['annotation']) for item in ref.values()]
            eligible=[a for a in annotations if not a.ignored and 5 <= ref[a.actor_id]['surface_x_m'] <= 30]
            matched,_,_,_=match(detections,eligible,detector.confidence,detector.evaluation_iou)
            association={a.actor_id:d for d,a in matched}
            for label in annotations:
                detection=association.get(label.actor_id)
                stages=audit[detection.detection_id] if detection else {}
                distance=ref[label.actor_id]['surface_x_m']
                x1,y1,x2,y2=detection.box if detection else label.box
                outcome='valid'
                if label.ignored or not 5<=distance<=30:
                    outcome='ineligible'
                elif not detection:
                    outcome='unmatched'
                elif not projection.counts['in_image']:
                    outcome='projection_empty'
                else:
                    for key in ('full_box','inset_box','after_ownership','after_height','band_support','selected'):
                        if stages[key]<fusion.minimum_points:
                            outcome=key
                            break
                rows.append(dict(candidate=candidate, scenario=scene['scenario'], subset=scene['subset'], frame=packet.frame,
                                 target_class=label.class_name, eligibility_reason=label.reason, source_actor=label.actor_id,
                                 distance_m=distance, box_width_px=x2-x1,box_height_px=y2-y1, matched=detection is not None,
                                 actual_points=projection.counts['input'],finite_points=projection.counts['finite'],
                                 positive_depth=projection.counts['positive_depth'],projected_points=projection.counts['in_image'],
                                 outcome=outcome,**stages))
                if candidate=='phase5' and not visual_saved and detection and outcome in ('full_box','inset_box'):
                    view,_=panels(rgb.data,lidar.data,objects,[],projection,(),{},None)
                    cv2.putText(view,f'Baseline | frame {packet.frame} | full box {stages["full_box"]} returns',
                                (12,70),cv2.FONT_HERSHEY_SIMPLEX,.5,(40,200,255),1,cv2.LINE_AA)
                    if not cv2.imwrite(str(OUTPUT/'phase_5b_baseline_failure.png'),view):
                        raise OSError('Could not save baseline frame')
                    visual_saved=True
        if replay.errors:
            raise ValueError('Forensic replay encountered corrupt data')
    return rows


def summaries(experiment, forensic):
    density,latency,resource,distance=[],[],[],[]
    runs={**experiment['candidates']}
    if 'holdout' in experiment:
        runs['holdout']=experiment['holdout']
    for key,value in runs.items():
        cap,evaluation=value['capture'],value['evaluation']
        primary=evaluation.get('primary_distance',{})
        track=evaluation.get('tracking',[{}])[0]
        metric=density.append(dict(candidate=key,status=cap['status'],returns_mean=cap.get('returns',{}).get('mean'),
                            projected_mean=cap.get('projected',{}).get('mean'), storage_bytes=cap.get('bytes'),
                            relative_velocity_mae=evaluation.get('primary_velocity',{}).get('mae'),
                            track_coverage=track.get('coverage'),identity_switches=track.get('identity_switches'),
                            throughput=sum(s.get('frames',0) for s in cap['scenes'])/cap['wall_s'],**primary))
        diag=[r for r in forensic if r['candidate']==key and r['subset']=='nominal' and r['matched']]
        density[-1]['mean_inset_returns_per_match']=float(np.mean([r['after_ownership'] for r in diag])) if diag else None
        density[-1]['support_three_rate']=sum(r['after_ownership']>=3 for r in diag)/len(diag) if diag else None
        distance.extend(dict(candidate=key,**row) for row in evaluation.get('distance',[]))
    captures={key:val['capture'] for key,val in runs.items()}
    if 'throughput' in experiment:
        captures['throughput']=experiment['throughput']
    captures.update({f'paced_lag{key}':value for key,value in experiment.get('paced',{}).items()})
    for key,cap in captures.items():
        for metric,values in cap.get('timing',{}).items():
            latency.append(dict(run=key,metric=metric,**values))
        samples=cap['resources']
        resource.append(dict(run=key,samples=len(samples),peak_ram_bytes=max((s['ram_used_bytes'] for s in samples),default=None),
                             minimum_available_ram_bytes=min((s['ram_available_bytes'] for s in samples),default=None),
                             peak_vram_mib=max((s['vram_used_mib'] for s in samples),default=None),
                             minimum_available_vram_mib=min((s['vram_free_mib'] for s in samples),default=None)))
    return density,latency,resource,distance


def main():
    from scripts.fusion_optimization import configuration
    settings=setup()
    baseline=json.loads((OUTPUT/'phase_5_capture_evidence.json').read_text(encoding='utf-8'))
    rows=audit_recordings(baseline['scenes'],settings,'phase5')
    if not (OUTPUT/'phase_5b_experiment.json').is_file():
        save_csv(OUTPUT/'phase_5b_failure_breakdown.csv',rows)
        return
    experiment=json.loads((OUTPUT/'phase_5b_experiment.json').read_text(encoding='utf-8'))
    for name,value in experiment['candidates'].items():
        if value['capture']['status']=='PASS':
            rows.extend(audit_recordings(value['capture']['scenes'],configuration(settings,name),name))
    if experiment.get('holdout',{}).get('capture',{}).get('status')=='PASS':
        selected=experiment.get('selected') or experiment.get('diagnostic_candidate')
        rows.extend(audit_recordings(experiment['holdout']['capture']['scenes'],configuration(settings,selected),'holdout'))
    save_csv(OUTPUT/'phase_5b_failure_breakdown.csv',rows)
    baseline_nominal=[row for row in rows if row['candidate']=='phase5' and row['subset']=='nominal']
    density,latency,resource,distance=summaries(experiment,rows)
    for label,data in (('lidar_density_comparison',density),('latency_breakdown',latency),
                       ('resource_comparison',resource),('distance_metrics',distance)):
        if data:
            save_csv(OUTPUT/f'phase_5b_{label}.csv',data)
    os.environ['MPLCONFIGDIR']=str(ROOT/'.cache/matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for filename,data,key,label in (
        ('coverage_comparison',density,'valid_rate','Valid / matched'),
        ('point_density_comparison',density,'returns_mean','Mean actual returns per frame'),
        ('distance_error_comparison',density,'mae','Conditional distance MAE (m)'),
        ('latency_comparison',[dict(candidate=r['run'],p95=r['p95']) for r in latency if r['metric']=='end_to_end_ms'],
         'p95','End-to-end P95 (ms)')):
        chart=[row for row in data if row.get(key) is not None]
        if chart:
            fig,axis=plt.subplots(figsize=(9,4),layout='constrained')
            axis.bar([r['candidate'] for r in chart],[r[key] for r in chart])
            if key=='valid_rate':
                axis.axhline(.90,color='red',linestyle='--',label='Fixed 90% gate')
                axis.legend()
            axis.tick_params(axis='x',labelrotation=20)
            axis.set(title='Phase 5B | Actual CARLA measurements',ylabel=label)
            fig.savefig(OUTPUT/f'phase_5b_{filename}.png',dpi=140)
            plt.close(fig)
    save_json(OUTPUT/'phase_5b_diagnostic_summary.json',dict(
        nominal_phase5_funnel=dict(Counter(row['outcome'] for row in baseline_nominal)),
        original_lidar=baseline['scenes'][0]['sensors']['lidar'],
        density=density,latency=latency,resources=resource))


if __name__=='__main__':
    main()

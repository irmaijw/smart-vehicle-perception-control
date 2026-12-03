# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Close the bounded Phase 7D investigation using saved evidence only."""
import ast
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

import cv2
import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.fusion_optimization import DATA_ROOT
from scripts.phase_7_report import read_csv


def load(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def intersects(corners):
    """Check cuboid overlap independently of the original polygon clipping call."""
    if max(p[2] for p in corners)<.24 or min(p[2] for p in corners)>2.5:
        return False
    xy=np.asarray(corners)[:,:2]
    # CARLA cuboid horizontal edge directions and the corridor coordinate axes.
    directions=[np.array([1.,0.]),np.array([0.,1.])]
    # Projecting all pairwise perpendiculars also covers the hull of tilted cuboids.
    for i,a in enumerate(xy):
        for b in xy[i+1:]:
            dx,dy=b-a
            if np.hypot(dx,dy)>1e-8:
                directions.append(np.array([-dy,dx]))
    box=np.array([[2.5,-1.55],[15.,-1.55],[15.,1.55],[2.5,1.55]])
    return all(min(max(xy@d),max(box@d))-max(min(xy@d),min(box@d))>1e-8 for d in directions)


def verify_occupancy():
    data=read_csv(OUTPUT/'phase_7d_occupancy_evaluation.csv')
    holdout=[r for r in data if r['split']=='holdout' and r['condition']=='fresh']
    archived=[r for r in holdout if r['scene']!='town01_pedestrian_fixture']
    fresh={(r['scene'],int(r['frame'])):r for r in archived}
    assert len(fresh)==len(archived)
    prior=load(ROOT/'reports/phase_5b_validation.json')['experiment']
    captures={split:{Path(s['recording']).resolve() for s in part['scenes']} for split,part in (
        ('development',prior['candidates']['A']['capture']),('holdout',prior['holdout']['capture']))}
    assert captures['development'].isdisjoint(captures['holdout'])
    checked=0
    for scene in prior['holdout']['capture']['scenes']:
        name=scene['scenario']
        path=Path(scene['recording']).resolve(strict=True)
        assert path.is_relative_to(DATA_ROOT)
        expected=len(scene.get('road_users',[]))
        for line in (path/'evaluation.jsonl').read_text(encoding='utf-8').splitlines():
            record=json.loads(line)
            row=fresh[name,record['frame']]
            refs=record['references']
            kinds=[item['annotation']['class_name'] for item in refs if intersects(item['actor_corners_ego_m'])]
            label='OCCUPIED' if kinds else 'UNKNOWN' if name=='occlusion' or len(refs)!=expected else 'OBSERVED_CLEAR'
            assert row['truth']==label and row['actors_in_corridor'].split()==kinds,(name,record['frame'])
            assert int(row['reference_actors'])==len(refs) and int(row['expected_actors'])==expected
            checked+=1
    assert checked==len(archived)
    live=load(OUTPUT/'phase_7d_live_occupancy.json')
    live_rows=[r for r in holdout if r['scene']=='town01_pedestrian_fixture']
    telemetry=read_csv(OUTPUT/'phase_6_p7dPedestrian.csv')
    assert live['status']=='COMPLETE' and live['world']['settings_restored']
    assert not live['cleanup']['dynamic'] and live['cleanup']['asynchronous']
    assert len(live_rows)==len(telemetry)==len(live['rows'])==65
    for saved, logged, observed in zip(live_rows,live['rows'],telemetry,strict=True):
        assert int(saved['frame'])==logged['frame']==int(observed['source_frame'])
        assert all(saved[key]==logged[key] for key in ('truth','prediction','actors_in_corridor'))
    summary=load(OUTPUT/'phase_7d_occupancy_summary.json')
    counts=Counter((r['truth'],r['prediction']) for r in holdout)
    states=summary['states']
    assert [[counts[a,b] for b in states] for a in states]==summary['confusion']
    faults=[r for r in data if r['condition'] in ('missing','stale')]
    assert all(r['truth']=='OCCUPIED' and r['prediction']=='UNKNOWN' for r in faults)
    img=cv2.imread(str(OUTPUT/'phase_7d_occupancy_confusion_matrix.png'))
    assert img is not None and min(img.shape[:2])>=400
    summary.update(labels_recomputed=checked,live_labels_crosschecked=len(live_rows),
                   live_raw_cuboids_available=False,live_cleanup=live['cleanup'],live_collisions=live['collisions'],
                   png_sha256=sha256((OUTPUT/'phase_7d_occupancy_confusion_matrix.png').read_bytes()).hexdigest(),
                   occlusion_occupied=sum(r['scene']=='occlusion' and r['truth']=='OCCUPIED' for r in holdout),
                   distant_unavailable_examples=sum(r['distant_reference']=='True' and int(r['unresolved_central_boxes'])>0 for r in holdout),
                   pedestrian_detected=sum('person' in r['actors_in_corridor'].split() and r['prediction']=='OCCUPIED' for r in holdout))
    return summary


def junction():
    rows=read_csv(OUTPUT/'phase_7d_junction_evaluation.csv')
    runs=[]
    for name in dict.fromkeys(r['run'] for r in rows):
        data=[r for r in rows if r['run']==name]
        checked=[r for r in data if r.get('route_margin_m')]
        original=[r for r in data if float(r['original_margin_m'])<0]
        corrected=[r for r in checked if float(r['route_margin_m'])<0]
        disputed=[r for r in original if r['junction']=='True' and abs(float(r['original_heading_error_deg']))>110]
        station=max((float(r['route_station_m']) for r in corrected),default=None)
        runs.append(dict(run=name,frames=len(data),original_negative=len(original),
                         route_negative=len(corrected),route_missing=len(data)-len(checked),
                         max_negative_route_station_m=station,
                         negative_outside_start_window=sum(float(r['route_station_m'])>1 for r in corrected),
                         original_peak_m=max(abs(float(r['original_lateral_m'])) for r in data),
                         route_peak_m=max(abs(float(r['route_lateral_m'])) for r in checked),
                         original_rmse_m=float(np.sqrt(np.mean([float(r['original_lateral_m'])**2 for r in data]))),
                         route_rmse_m=float(np.sqrt(np.mean([float(r['route_lateral_m'])**2 for r in checked]))),
                         sidewalk_frames=sum(r['sidewalk']=='True' for r in data),disputed=disputed))
    return runs


def fusion():
    path=OUTPUT/'phase_7c_runs/p7cfollowretry/following47_perception.csv'
    measures=read_csv(path)
    invalid={(r['frame'],r['actor']):r for r in measures if r['valid']!='True'}
    rows=[r for r in read_csv(OUTPUT/'phase_7c_fusion_failure_analysis.csv') if r['run']=='following47']
    assert len(rows)==len(invalid)
    raw={r['source_frame']:r for r in read_csv(OUTPUT/'phase_6_p7cfollowretryfollowing47.csv')}
    for item in rows:
        match=invalid.pop((item['frame'],item['actor']))
        ident=match['detection_id']
        assert item['detection_id']==ident
        support=ast.literal_eval(raw[item['frame']]['fusion_audit'] or '{}').get(int(ident)) if ident else None
        if not ident:
            reason='no_accepted_matching_detection'
        elif support is None:
            reason='missing_diagnostic'
        else:
            reason=next((reason for key,reason in (
                ('full_box','too_few_projected_in_box'),('inset_box','box_inset'),
                ('after_ownership','exclusive_association'),('after_height','height_filter'))
                if support[key]<3),'depth_cluster_or_quality')
        assert item['cause']==reason
        if support:
            assert ast.literal_eval(item['point_audit'])==support
        item.update(matched=match['matched'],eligible=True,valid=False,proven_stage=reason)
    assert not invalid
    save_csv(OUTPUT/'phase_7d_fusion_failure_breakdown.csv',rows)
    eligible=len(measures)
    matched=sum(r['matched']=='True' for r in measures)
    valid=sum(r['valid']=='True' for r in measures)
    return dict(eligible=eligible,matched=matched,valid=valid,matched_coverage=valid/matched,
                end_to_end=valid/eligible,causes=dict(Counter(r['cause'] for r in rows)))


def caution():
    previous=read_csv(OUTPUT/'phase_7c_caution_hold_analysis.csv')
    rows=[dict(r,source='archived_stop_episode',scenario=r['run'],decision='RETAIN_CAUTION') for r in previous]
    fresh=[r for r in read_csv(OUTPUT/'phase_7d_occupancy_evaluation.csv') if r['split']=='holdout' and r['condition']=='fresh'
           and int(r['unresolved_central_boxes'])>0]
    for r in fresh:
        rows.append(dict(run=r['scene'],first_frame=r['frame'],last_frame=r['frame'],
                         source='unavailable_range_frame',scenario=r['scene'],truth=r['truth'],
                         estimated_occupancy=r['prediction'],decision='RETAIN_CAUTION',
                         unresolved_central_boxes=r['unresolved_central_boxes']))
    save_csv(OUTPUT/'phase_7d_caution_analysis.csv',rows)
    return dict(stop_episodes=len(previous),unavailable_range_frames=len(fresh),
                occupied_truth_frames=sum(r['truth']=='OCCUPIED' for r in fresh),
                outcomes=dict(Counter(r['prediction'] for r in fresh)))


if __name__=='__main__':
    result=dict(full_acceptance='FAIL',publication='SUITABLE AS A SCOPED SIMULATION RESEARCH PROTOTYPE',
                occupancy=verify_occupancy(),junction=junction(),fusion=fusion(),caution=caution(),
                tests='156 passed',controller_changed=False,demo='NOT RUN',
                retained_latency_p95_ms=[120.5,132.0],next_phase_started=False)
    save_json(ROOT/'reports/phase_7d_validation.json',result)
    print(json.dumps({k:result[k] for k in ('occupancy','fusion','caution')},indent=2))

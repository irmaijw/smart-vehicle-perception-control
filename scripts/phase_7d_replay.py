# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Replay independent actor geometry against the Phase 7D point experiment."""
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.fusion_optimization import DATA_ROOT, configuration
from scripts.integrated_perception_test import setup
from scripts.phase_7d_occupancy import Occupancy, estimate
from src.fusion.association import fuse
from src.perception.detection_types import Detection
from src.sensors.replay import Replay

RECT = np.array([[2.5,-1.55],[15.,-1.55],[15.,1.55],[2.5,1.55]],np.float32)


def target_label(references, expected, obscured):
    occupied=[]
    for item in references:
        points=np.asarray(item['actor_corners_ego_m'],np.float32)
        hull=cv2.convexHull(points[:,:2].copy())
        area,_=cv2.intersectConvexConvex(hull,RECT)
        if area>0 and points[:,2].max()>=.24 and points[:,2].min()<=2.5:
            occupied.append(item['annotation']['class_name'])
    if occupied:
        return Occupancy.OCCUPIED,occupied
    if obscured or len(references)!=expected:
        return Occupancy.UNKNOWN,occupied
    return Occupancy.OBSERVED_CLEAR,occupied


def result_row(split,scene,frame,label,kinds,condition,lidar,reference_stamp,mount,extras):
    start=perf_counter()
    result=estimate(lidar,frame,reference_stamp,mount)
    elapsed=(perf_counter()-start)*1000
    return dict(split=split,scene=scene,frame=frame,condition=condition,truth=label.value,prediction=result.state.value,
                actors_in_corridor=' '.join(kinds),reason=result.reason,eligible_points=result.eligible_points,
                cell_support=result.cell_support,decision_ms=elapsed,**extras)


def replay():
    prior=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    experiment=prior['experiment']
    _,_,_,fusion,_,camera,extrinsic,mount=configuration(setup(),prior['selected'],prior['validated_paced_lag'])
    rows=[]
    for split,capture in (('development',experiment['candidates']['A']['capture']),
                          ('holdout',experiment['holdout']['capture'])):
        for scene in capture['scenes']:
            name=scene['scenario']
            path=Path(scene['recording']).resolve(strict=True)
            if not path.is_relative_to(DATA_ROOT):
                raise ValueError('Unexpected recording root')
            references=[json.loads(line) for line in (path/'evaluation.jsonl').read_text(encoding='utf-8').splitlines()]
            packets=Replay(path)
            for i,(packet,ref) in enumerate(zip(packets.packets(),references,strict=True)):
                if not packet.valid or packet.frame!=ref['frame'] or abs(packet.timestamp-ref['timestamp'])>1e-4:
                    raise ValueError('Reference does not align')
                rgb,lidar=(packet.measurements[key] for key in ('rgb','lidar'))
                target,kinds=target_label(ref['references'],len(scene.get('road_users',[])),name=='occlusion')
                detections=[Detection(**item) for item in ref['detections']]
                objects,_=fuse(detections,rgb,lidar,camera,extrinsic,mount,fusion)
                movie=ref['references']
                distant=any(obj['surface_x_m']>15 for obj in movie)
                central_unknown=sum(not o.valid and o.box[0]<=camera.width*.61 and o.box[2]>=camera.width*.39
                                    for o in objects)
                extra=dict(seed=scene['seed'],reference_actors=len(movie),expected_actors=len(scene.get('road_users',[])),
                           distant_reference=distant,unresolved_central_boxes=central_unknown,
                           motion_geometry='straight_ego_volume')
                rows.append(result_row(split,name,packet.frame,target,kinds,'fresh',lidar,packet.timestamp+.1,mount,extra))
                if split=='holdout' and target==Occupancy.OCCUPIED and i%5==0:
                    rows.append(result_row(split,name,packet.frame,target,kinds,'missing',None,packet.timestamp+.1,mount,extra))
                    rows.append(result_row(split,name,packet.frame,target,kinds,'stale',
                                           replace(lidar,timestamp=packet.timestamp-.3),packet.timestamp+.1,mount,extra))
    return rows


def summarize(rows):
    holdout=[r for r in rows if r['split']=='holdout' and r['condition']=='fresh']
    states=[state.value for state in Occupancy]
    index=Counter((row['truth'],row['prediction']) for row in holdout)
    matrix=[[index[t,p] for p in states] for t in states]
    occupied=sum(r['truth']=='OCCUPIED' for r in holdout)
    unknown=sum(r['prediction']=='UNKNOWN' for r in holdout)
    faults=[r for r in rows if r['condition'] in ('missing','stale')]
    clocks=[r['decision_ms'] for r in holdout]
    summary=dict(states=states,confusion=matrix,n=len(holdout),occupied=occupied,genuine_hazard_recall=matrix[0][0]/occupied if occupied else None,
                 false_clears=matrix[0][1],false_occupied_scripted_clear=matrix[1][0],unknown_count=unknown,
                 predicted_clear=sum(r['prediction']=='OBSERVED_CLEAR' for r in holdout),fault_examples=len(faults),
                 faults_unknown=sum(r['prediction']=='UNKNOWN' for r in faults),
                 unknown_rate=unknown/len(holdout),decision_p50_ms=float(np.percentile(clocks,50)),
                 decision_p95_ms=float(np.percentile(clocks,95)),decision_p99_ms=float(np.percentile(clocks,99)),
                 occupied_pedestrian_frames=sum('person' in r['actors_in_corridor'].split() for r in holdout),
                 distinct_fresh_captures=len({(r['scene'],r['seed']) for r in holdout}),
                 corridor_release_eligible=False)
    save_csv(OUTPUT/'phase_7d_occupancy_evaluation.csv',rows)
    save_json(OUTPUT/'phase_7d_occupancy_summary.json',summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(7,5),layout='constrained')
    plot=ax.imshow(matrix,cmap='Blues')
    fig.colorbar(plot,ax=ax,label='Fresh holdout frames')
    ax.set(xticks=range(3),yticks=range(3),xticklabels=states,yticklabels=states,
           xlabel='Estimator result',ylabel='Scripted-actor reference')
    for i in range(3):
        for j in range(3):
            ax.text(j,i,str(matrix[i][j]),ha='center',va='center',color='white' if matrix[i][j]>max(map(max,matrix))*.5 else 'black')
    fig.savefig(OUTPUT/'phase_7d_occupancy_confusion_matrix.png',dpi=145)
    plt.close(fig)
    print(summary)


if __name__=='__main__':
    rows=replay()
    live=OUTPUT/'phase_7d_live_occupancy.json'
    if live.exists():
        rows.extend(json.loads(live.read_text(encoding='utf-8'))['rows'])
    summarize(rows)

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Phase 7C observational diagnostics and focused clear-road tests."""
import argparse
import json
from dataclasses import replace

import cv2
import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_json
from scripts.control_live import claim, scenario
from scripts.detection_demo import preflight
from scripts.fusion_optimization import configuration
from scripts.integrated_perception_test import setup
from scripts.phase_7b_live import LaneAudit
from scripts.phase_7b_matrix import CorrectiveEvaluation
from scripts.phase_7_validation import run_one
from scripts.sensor_smoke_test import ResourceGuard
from src.control.controller import Settings
from src.control.dashboard import front_view
from src.control.route import lateral_at
from src.perception.detector import Detector
from src.simulation.carla_client import connect

RUNS = OUTPUT / 'phase_7c_runs'


class CorridorAudit(LaneAudit):
    def __init__(self, screenshot):
        super().__init__(correct_steering=True)
        self.fusion_audit = {}
        self.screenshot=screenshot

    def evaluate(self, row, packet, rgb, lidar, detections, fused, tracks, projection, pose):
        super().evaluate(row,packet,rgb,lidar,detections,fused,tracks,projection,pose)
        if (rgb is not None and row['reason']=='corridor_object_without_fresh_range'
                and float(row['elapsed_wall_s'])>=3. and not self.screenshot.exists()):
            cv2.imwrite(str(self.screenshot),front_view(rgb.data,fused,tracks,projection))

    def observe_corridor(self, row, detections, fused, tracks, local, cfg):
        objects = {obj.detection_id:obj for obj in fused}
        predicted = [
            dict(track_id=track.track_id, age_s=track.track_age_s, measurement_age_s=track.measurement_age_s,
                 x_m=track.ego_xy_m[0], y_m=track.ego_xy_m[1],
                 corridor_relevant=bool(0<track.ego_xy_m[0]<35 and
                                        abs(track.ego_xy_m[1]-lateral_at(local,track.ego_xy_m[0])) <= cfg.corridor_half_width))
            for track in tracks if track.predicted_only
        ]
        details = []
        for det in detections:
            obj = objects.get(det.detection_id)
            track = next((t for t in tracks if t.detection_id==det.detection_id and not t.predicted_only),None)
            details.append(dict(detection_id=det.detection_id, label=det.class_name, confidence=det.confidence,
                                box=det.box, valid_range=bool(obj and obj.valid),
                                selected_points=len(obj.selected_indices) if obj else 0,
                                object_x_m=obj.ego_xyz_m[0] if obj and obj.valid else None,
                                invalid_reason=obj.reason if obj and not obj.valid else None,
                                central_box=bool(det.x_min<=640*.61 and det.x_max>=640*.39),
                                track_id=track.track_id if track else None,
                                track_age_s=track.track_age_s if track else None,
                                measurement_age_s=track.measurement_age_s if track else None,
                                point_audit=self.fusion_audit.get(det.detection_id)))
        row['corridor_diagnostics'] = json.dumps(dict(detections=details,predicted_tracks=predicted))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch')
    parser.add_argument('--mode',choices=('smoke','lanes','lane-development','caution','following','clear-demo','traffic-demo'),required=True)
    parser.add_argument('--seed',type=int,choices=(42,43,47),default=42)
    args=parser.parse_args()
    if not args.batch.isascii() or not args.batch.isalnum():
        parser.error('Use a unique ASCII alphanumeric batch')
    target=RUNS/args.batch
    target.mkdir(parents=True,exist_ok=False)
    prior=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    settings=configuration(setup(),prior['selected'],prior['validated_paced_lag'])
    client,local,remote=connect(replace(settings[0],timeout=8.))
    resources=[]
    with claim(client):
        ResourceGuard(resources).check('phase7c','preflight',True)
        hardware=preflight(settings[2])
        detector=Detector(settings[2],ROOT)
        for _ in range(6):
            detector.infer(np.zeros((480,640,3),np.uint8),0,0.)
        save_json(target/'preflight.json',dict(client=local,server=remote,hardware=hardware,resources=resources))
    cfg=Settings.load(ROOT/'configs/control.yaml')
    if args.mode=='lane-development':
        cfg=replace(cfg,lookahead_m=2.45)
    if args.mode=='following':
        for seed in (42,43,47):
            spec=dict(category=2,case='TC-002',seed=seed,frames=120,mode='following',
                      run=f'following{seed}',config='p7c-audit',calibration_deg=0,weather='clear_noon')
            result=run_one(spec,client,settings,detector,cfg,target,CorrectiveEvaluation)
            if result['status']!='COMPLETE' and not result.get('world',{}).get('settings_restored'):
                raise RuntimeError('Stop after unresolved cleanup')
        return
    seeds=(42,43,47) if args.mode=='lanes' else (42,43) if args.mode=='caution' else (args.seed,)
    frames={'smoke':120,'lanes':300,'lane-development':300,'caution':480,'clear-demo':1200,'traffic-demo':1200}[args.mode]
    mode='demo' if args.mode in ('caution','traffic-demo') else 'speed_control'
    gui=args.mode.endswith('demo')
    for seed in seeds:
        name=f'{args.batch}{seed}'
        info=dict(mode=args.mode,seed=seed,lookahead_cap_m=cfg.lookahead_m,resources=[],
                  status='BLOCKED',telemetry=f'results/phase_6_{name}.csv')
        with claim(client):
            try:
                scenario(mode,frames,detector,(replace(settings[0],seed=seed,timeout=8.),*settings[1:]),
                         client,cfg,ResourceGuard(info['resources']),info,gui=gui,verify_display=gui,
                         artifact_name=name,display_hz=5,validation=CorridorAudit(target/f'{name}_caution.png'))
                world=client.get_world()
                first=world.wait_for_tick(5).frame
                last=world.wait_for_tick(5).frame
                dynamics=[a.id for a in world.get_actors() if a.type_id.startswith(('vehicle.','walker.','sensor.'))]
                info['postcheck']=dict(first_frame=first,last_frame=last,asynchronous=not world.get_settings().synchronous_mode,
                                       dynamic_actors=dynamics)
                if last>first and not dynamics and info['postcheck']['asynchronous'] and info['world']['settings_restored']:
                    info['status']='COMPLETE'
            except Exception as exc:
                info['error']=f'{type(exc).__name__}: {exc}'
            finally:
                save_json(target/f'{name}.json',info)
        print(name,info['status'],info.get('error',''),flush=True)
        if info['status']!='COMPLETE':
            break


if __name__=='__main__':
    main()


# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Phase 6B staged simulator checks, with separate evidence and stop-on-failure."""

from dataclasses import replace
from time import sleep

import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.control_live import claim
from scripts.fusion_optimization import configuration
from scripts.integrated_perception_test import run_scene, setup
from scripts.sensor_smoke_test import ResourceGuard, run_stage
from src.perception.detector import Detector
from src.simulation.carla_client import connect


def main():
    settings=configuration(setup(),'A',1)
    sim,sensors,*_=settings
    client,local,remote=connect(sim)
    report=dict(status='FAIL',versions=[local,remote],stages={},resources=[])
    guard=ResourceGuard(report['resources'])
    samples=[]
    stage='claim'
    try:
        with claim(client,allow_town10=True):
            stage='map'
            world=client.get_world()
            report['original_map']=world.get_map().name
            guard.check(stage,'before_transition',True)
            if not report['original_map'].endswith('/Town01'):
                world=client.load_world('Town01',reset_settings=False)
            first=world.wait_for_tick(8).frame
            sleep(.5)
            last=world.wait_for_tick(8).frame
            if last<=first or world.get_settings().synchronous_mode or not world.get_map().name.endswith('/Town01'):
                raise RuntimeError('Town01 asynchronous responsiveness check failed')
            report['stages'][stage]=dict(status='PASS',first_frame=first,last_frame=last,map=world.get_map().name)
            guard.check(stage,'after_transition',True)
            client.set_timeout(8.)
            sim=replace(sim,timeout=8.)
            for stage in ('ego','rgb','lidar','combined'):
                evidence=report['stages'][stage]={}
                # Six ticks of camera drain for these isolated acquisition checks.
                run_stage(stage,client,sim,replace(sensors,evaluated_frames=16,pipeline_frames=6),guard,samples,evidence,
                          record_combined=False)
                save_json(OUTPUT/'phase_6b_stability.json',report)
                print(stage,evidence['status'],evidence['complete'],flush=True)
                if evidence['status']!='PASS':
                    raise RuntimeError(f'{stage} did not pass')
            stage='model_warmup'
            guard.check(stage,'before_gpu',True)
            detector=Detector(settings[2],ROOT)
            for _ in range(6):
                detector.infer(np.zeros((480,640,3),np.uint8),0,0.)
            for stage in ('inference','fusion'):
                evidence=report['stages'][stage]={}
                rows,_,_=run_scene(client,(sim,sensors,*settings[2:]),(stage,'smoke',42,0.,16,()),
                                   detector,guard,evidence,paced=True,inference_only=stage=='inference')
                save_csv(OUTPUT/f'phase_6b_{stage}_frames.csv',rows)
                print(stage,evidence['status'],evidence['synchronized'],flush=True)
                if evidence['status']!='PASS':
                    raise RuntimeError(f'{stage} did not pass')
            report['status']='PASS'
    except Exception as exc:
        report.update(failed_stage=stage,error=f'{type(exc).__name__}: {exc}')
        import traceback
        traceback.print_exc()
    finally:
        if samples:
            save_csv(OUTPUT/'phase_6b_sensor_frames.csv',samples)
        save_json(OUTPUT/'phase_6b_stability.json',report)
    return int(report['status']!='PASS')


if __name__=='__main__':
    raise SystemExit(main())

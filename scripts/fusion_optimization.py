# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Phase 5B density development, independent holdout, and latency experiments."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
from time import perf_counter
from uuid import uuid4

import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_csv, save_json
from scripts.detection_demo import preflight, quantiles
from scripts.fusion_evaluation import run as evaluate
from scripts.integrated_perception_test import SCENARIOS, setup, run_scene, lead
from scripts.sensor_smoke_test import ResourceGuard
from src.perception.detector import Detector
from src.sensors.config import SensorConfig
from src.simulation.carla_client import connect

DATA_ROOT = Path(r'C:\Simulators\smart_vehicle_data\phase_5b')
DENSITIES = dict(baseline=(32,32000), A=(32,100000), B=(32,200000), C=(64,200000), D=(64,400000))
DEVELOPMENT = tuple(SCENARIOS[i] for i in (0,1,4,6))
HOLDOUT = (
    ('stationary_a','nominal',43,0.,32,(lead(0.,13),)),
    ('stationary_b','nominal',42,0.,32,(lead(0.,17),)),
    ('constant_a','nominal',44,.7,34,(lead(1.7,16),)),
    ('slower_a','nominal',43,1.6,34,(lead(.6,18),)),
    ('faster_a','nominal',42,.8,34,(lead(1.8,20),)),
    *tuple(SCENARIOS[i] for i in (8,10,11,13)),
)


def configuration(settings, density, lag=6):
    """Keep geometry unchanged and validate only a density and scheduling override."""
    sim, sensors, *remaining = settings
    spec = asdict(sensors)
    channels, points = DENSITIES[density]
    spec['sensors']['lidar']['attributes'].update(channels=channels, points_per_second=points)
    spec['pipeline_frames'] = lag
    return (sim, SensorConfig.from_mapping(spec,sim.fixed_delta_seconds), *remaining)


def live_run(name, client, settings, scenes, detector, *, record=False, paced=False):
    report = dict(status='FAIL', scenes=[], resources=[], paced=paced)
    guard = ResourceGuard(report['resources'])
    root = DATA_ROOT/f'{name}_{uuid4().hex}' if record else None
    rows = []
    started = perf_counter()
    try:
        if root:
            root.mkdir(parents=True)
            report['recording_root'] = str(root)
        for scene in scenes:
            evidence = {}
            report['scenes'].append(evidence)
            batch, _, _ = run_scene(client, settings, scene, detector, guard, evidence, root, paced=paced)
            rows.extend(dict(scene=scene[0], **row) for row in batch)
            print(name, scene[0], evidence['status'], evidence['synchronized'], flush=True)
        report['status'] = 'PASS'
    except Exception as exc:
        import traceback
        traceback.print_exc()
        report['error'] = f'{type(exc).__name__}: {exc}'
    report['wall_s'] = perf_counter()-started
    if root:
        report['bytes'] = sum(path.stat().st_size for path in root.rglob('*') if path.is_file())
    if rows:
        save_csv(OUTPUT/f'phase_5b_{name}_frames.csv',rows)
        report['returns'] = quantiles([row['returns'] for row in rows])
        report['projected'] = quantiles([row['projected'] for row in rows])
        report['timing'] = {key:quantiles([row[key] for row in rows if row[key] is not None]) for key in (
            'queue_ms','join_ms','preprocess_ms','inference_ms','postprocess_ms','projection_ms','association_ms',
            'tracking_ms','recording_ms','end_to_end_ms')}
        report['results_within_100ms'] = sum(row['end_to_end_ms']<=100 for row in rows)
    save_json(OUTPUT/f'phase_5b_{name}_capture.json',report)
    return report


def analyze(name, capture, settings, final=False):
    result = dict(status='FAIL')
    try:
        evaluate(result, settings=settings, capture=capture, data_root=DATA_ROOT,
                 output_prefix='phase_5b' if final else f'phase_5b_{name}', save_artifacts=True,
                 sensitivity_enabled=final, fault_enabled=final)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        result['error'] = f'{type(exc).__name__}: {exc}'
    save_json(OUTPUT/f'phase_5b_{name}_evaluation.json',result)
    return result


def eligible_for_selection(result):
    return all(result.get('checks',{}).get(key,False) for key in ('distance','valid_rate','velocity'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('experiment','latency','demo'))
    parser.add_argument('--seconds',type=float,default=120)
    args=parser.parse_args()
    base=setup()
    if args.mode=='latency':
        path=OUTPUT/'phase_5b_experiment.json'
        report=json.loads(path.read_text(encoding='utf-8'))
        candidate=report.get('selected') or report.get('diagnostic_candidate')
        client,_,_=connect(base[0])
        world=client.get_world()
        if not candidate or world.get_settings().synchronous_mode or not world.get_map().name.endswith('/Town01'):
            parser.error('Latency comparison requires a measured configuration and idle asynchronous Town01')
        ResourceGuard([]).check('latency','before_gpu',True)
        detector=Detector(base[2],ROOT)
        for _ in range(6):
            detector.infer(np.zeros((480,640,3),np.uint8),0,0.)
        scene=(('live_paced','nominal',42,.55,35,(lead(.55,12),)),)
        for lag in (6,1):
            paced=live_run(f'paced_lag{lag}',client,configuration(base,candidate,lag),scene,detector,paced=True)
            report.setdefault('paced',{})[str(lag)]=paced
            save_json(path,report)
        return 0
    if args.mode=='demo':
        report=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8'))
        if report['status']!='PASS':
            parser.error('No independently validated Phase 5B configuration is available')
        settings=configuration(base,report['selected'],report['validated_paced_lag'])
        client,_,_=connect(base[0])
        world=client.get_world()
        if world.get_settings().synchronous_mode or not world.get_map().name.endswith('/Town01'):
            parser.error('Demo requires an idle asynchronous Town01')
        if not 1<=args.seconds<=600:
            parser.error('Duration must be between 1 and 600 seconds')
        import cv2
        detector=Detector(settings[2],ROOT)
        try:
            run_scene(client,settings,('moving_live','demo',42,.55,int(np.ceil(args.seconds/.1))+1,(lead(.55,12),)),
                      detector,ResourceGuard([]),{},display=True,real_time=True)
        finally:
            cv2.destroyAllWindows()
        return 0
    client,local,remote=connect(base[0])
    evidence=dict(status='FAIL', selected=None, candidates={}, server=[local,remote])
    try:
        world=client.get_world()
        if world.get_settings().synchronous_mode or not world.get_map().name.endswith('/Town01'):
            raise RuntimeError('An idle asynchronous Town01 instance is required')
        guard=ResourceGuard([])
        guard.check('preflight','before_gpu',True)
        evidence['preflight']=preflight(base[2])
        detector=Detector(base[2],ROOT)
        for _ in range(6):
            detector.infer(np.zeros((480,640,3),np.uint8),0,0.)
        for name in DENSITIES:
            settings=configuration(base,name)
            capture=live_run(name,client,settings,DEVELOPMENT,detector,record=True)
            result=analyze(name,capture,settings) if capture['status']=='PASS' else {}
            evidence['candidates'][name]=dict(capture=capture, evaluation=result)
            save_json(OUTPUT/'phase_5b_experiment.json',evidence)
            if capture['status']!='PASS':
                break
            if eligible_for_selection(result):
                evidence['selected']=name
                break
        if evidence['selected'] is None:
            # A best diagnostic candidate does not qualify for acceptance.
            eligible=[(value['evaluation'].get('primary_distance',{}).get('valid_rate') or 0,key)
                      for key,value in evidence['candidates'].items() if value['evaluation']]
            evidence['diagnostic_candidate']=max(eligible)[1] if eligible else None
        candidate=evidence['selected'] or evidence.get('diagnostic_candidate')
        if candidate:
            settings=configuration(base,candidate)
            final=live_run('holdout',client,settings,HOLDOUT,detector,record=True)
            evidence['holdout']=dict(capture=final, evaluation=analyze('holdout',final,settings,True)
                                     if final['status']=='PASS' else {})
            scene=(('live_benchmark','nominal',42,.55,110,(lead(.55,12),)),)
            evidence['throughput']=live_run('throughput',client,settings,scene,detector)
            paced_scene=(('live_paced','nominal',42,.55,35,(lead(.55,12),)),)
            for lag in (2,3,4,6):
                paced=live_run(f'paced_lag{lag}',client,configuration(base,candidate,lag),paced_scene,detector,paced=True)
                evidence.setdefault('paced',{})[str(lag)]=paced
                if paced['status']=='PASS':
                    break
            if (evidence['selected'] and evidence['holdout']['evaluation'].get('status')=='PASS'
                    and evidence['throughput']['status']=='PASS' and paced['status']=='PASS'):
                evidence['status']='PASS'
    except Exception as exc:
        evidence['error']=f'{type(exc).__name__}: {exc}'
        import traceback
        traceback.print_exc()
    finally:
        save_json(OUTPUT/'phase_5b_experiment.json',evidence)
    return int(evidence['status']!='PASS')


if __name__=='__main__':
    raise SystemExit(main())

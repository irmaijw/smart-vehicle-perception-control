# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Summarize measured Phase 6B stages without modifying historical evidence."""

import csv
import json
import os

import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json

RUNS=('speed_control_ph6b','aeb_validation_ph6b','aeb_validation_holdout_ph6b',
      'aeb_validation_holdout_ph6bsite43',
      'aeb_validation_holdout_ph6bwarm',
      'aeb_validation_ph6bclosing',
      'demo_ph6bbase','demo_ph6bnochase','demo_ph6bchase','demo_ph6bfull')
PROFILE=('latency_ms','queue_ms','join_ms','rgb_conversion_ms','yolo_preprocess_ms','inference_ms',
         'yolo_postprocess_ms','projection_ms','association_ms','tracking_ms','control_ms','actuator_ms',
         'gui_render_ms','completion_to_actuation_ms')


def read_run(name):
    path=OUTPUT/f'phase_6_{name}_evidence.json'
    if not path.is_file():
        return {},[]
    evidence=json.loads(path.read_text(encoding='utf-8'))
    raw=OUTPUT/f'phase_6_{name}.csv'
    if not raw.is_file():
        return evidence,[]
    with raw.open(encoding='utf-8',newline='') as stream:
        return evidence,list(csv.DictReader(stream))


def percentiles(values):
    p50,p95,p99=np.percentile(values,[50,95,99])
    return dict(samples=len(values),p50_ms=float(p50),p95_ms=float(p95),p99_ms=float(p99))


def aeb_statistics(name,evidence,rows):
    if not rows:
        return dict(run=name,status=evidence.get('status','NOT RUN'),frames=0)
    idx=next((i for i,row in enumerate(rows) if row['state']=='EMERGENCY_BRAKING'),None)
    activation=rows[idx] if idx is not None else {}
    gap=[float(r['eval_gap_m']) for r in rows if r['eval_gap_m']]
    response=release=None
    if idx is not None:
        for first,second in zip(rows[idx:],rows[idx+1:]):
            dt=float(second['application_timestamp_s'])-float(first['application_timestamp_s'])
            if (float(second['speed_mps'])-float(first['speed_mps']))/dt<=-.3:
                response=float(second['application_timestamp_s'])-float(activation['application_timestamp_s'])
                break
        release=next((float(r['application_timestamp_s'])-float(activation['application_timestamp_s'])
                      for r in rows[idx+1:] if r['state']!='EMERGENCY_BRAKING'),None)
    passed=(evidence['status']=='PASS' and idx is not None and response is not None and gap and min(gap)>0
            and evidence['collisions']==0 and float(activation['applied_brake'])==1.
            and float(activation['applied_throttle'])==0.)
    return dict(run=name,status='PASS' if passed else 'FAIL',frames=len(rows),collision_events=evidence['collisions'],
                aeb_frames=sum(r['state']=='EMERGENCY_BRAKING' for r in rows),initial_speed_mps=float(rows[0]['speed_mps']),
                initial_gap_m=gap[0] if gap else None,min_independent_gap_m=min(gap) if gap else None,
                activation_frame=activation.get('frame'),activation_reason=activation.get('reason'),
                gap_m=activation.get('gap'),closing_mps=activation.get('closing'),ttc_s=activation.get('ttc'),
                braking_distance_m=activation.get('braking_distance_m'),capture_age_s=activation.get('measurement_age'),
                throttle=activation.get('applied_throttle'),brake=activation.get('applied_brake'),
                response_s=response,release_s=release)


def summarize():
    live=json.loads((OUTPUT/'phase_6b_stability.json').read_text(encoding='utf-8'))
    stages=[dict(stage=name,status=value['status'],frames=value.get('evaluated_frames',value.get('synchronized')),
                 timeouts=value.get('synchronization',value.get('sync',{})).get('timeouts'),
                 settings_restored=value.get('world',{}).get('settings_restored'))
            for name,value in live['stages'].items()]
    data={name:read_run(name) for name in RUNS}
    latency=[]
    chase=[]
    for name,(ev,rows) in data.items():
        if not rows:
            continue
        stages.append(dict(stage=name,status=ev['status'],frames=len(rows),
                           timeouts=ev.get('sync',{}).get('timeouts'),
                           settings_restored=ev.get('world',{}).get('settings_restored'),
                           drops=sum(row['sync']!='True' for row in rows)))
        for metric in PROFILE:
            values=[float(row[metric]) for row in rows if row.get(metric)]
            if values:
                latency.append(dict(run=name,metric=metric,**percentiles(values)))
        for channel,samples in ev.get('decode_profile',{}).items():
            if samples:
                latency.append(dict(run=name,metric=f'{channel}_decode_ms',**percentiles([s[-1] for s in samples])))
        if name.startswith('demo') and ev.get('resources'):
            chase.append(dict(run=name,status=ev['status'],frames=len(rows),
                              peak_ram_gib=max(s['ram_used_bytes'] for s in ev['resources'])/1024**3,
                              peak_vram_mib=max(s['vram_used_mib'] for s in ev['resources']),
                              fps=len(rows)/float(rows[-1]['elapsed_wall_s']),
                              p95_ms=percentiles([float(r['latency_ms']) for r in rows])['p95_ms'],
                              drops=sum(r['sync']!='True' for r in rows),
                              display_updates=sum(bool(r['gui_render_ms']) for r in rows),
                              bundle_timeouts=ev['sync']['timeouts'],
                              chase_cleanup=ev.get('chase',{}).get('actor_absent')))
    aeb=[aeb_statistics(name,*data[name]) for name in RUNS if name.startswith('aeb_validation')]
    save_csv(OUTPUT/'phase_6b_stability_metrics.csv',stages)
    save_csv(OUTPUT/'phase_6b_aeb_metrics.csv',aeb)
    if latency:
        save_csv(OUTPUT/'phase_6b_latency_profile.csv',latency)
    save_csv(OUTPUT/'phase_6b_chase_camera_overhead.csv',chase or [dict(status='NOT RUN')])
    os.environ['MPLCONFIGDIR']=str(ROOT/'.cache/matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    measured=[row for row in latency if row['metric']=='latency_ms']
    if measured:
        fig,ax=plt.subplots(figsize=(9,4),layout='constrained')
        ax.bar([row['run'] for row in measured],[row['p95_ms'] for row in measured])
        ax.axhline(100,color='red',linestyle='--',label='100 ms target')
        ax.tick_params(axis='x',labelrotation=18)
        ax.set(ylabel='Source-to-command P95 (ms)',title='Measured Phase 6B latency')
        ax.legend()
        fig.savefig(OUTPUT/'phase_6b_latency_comparison.png',dpi=140)
        plt.close(fig)
    rows=data['aeb_validation_ph6b'][1]
    if rows:
        time=np.array([float(row['application_timestamp_s']) for row in rows])
        fig,axes=plt.subplots(2,1,figsize=(8,5),sharex=True,layout='constrained')
        axes[0].plot(time-time[0],[float(row['speed_mps']) for row in rows])
        axes[0].set(ylabel='Speed (m/s)',title='Live closing-speed emergency braking trial')
        axes[1].step(time-time[0],[float(row['applied_brake']) for row in rows],where='post')
        axes[1].set(xlabel='Simulation time (s)',ylabel='Brake command')
        fig.savefig(OUTPUT/'phase_6b_aeb_response.png',dpi=140)
        plt.close(fig)
    save_json(OUTPUT/'phase_6b_summary.json',dict(stages=stages,aeb=aeb,chase=chase,latency=latency))


def replay_perception():
    """Replay the accepted holdout with unchanged numerical inputs and outputs."""
    from scripts.fusion_evaluation import run
    from scripts.fusion_optimization import DATA_ROOT, configuration
    from scripts.integrated_perception_test import setup

    prior=json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    held=prior['experiment']['holdout']
    measured={}
    run(measured,settings=configuration(setup(),prior['selected']),capture=held['capture'],
        data_root=DATA_ROOT,save_artifacts=False,sensitivity_enabled=False,fault_enabled=False)
    keys=('primary_distance','primary_velocity','tracking')
    matches=all(measured[key]==held['evaluation'][key] for key in keys)
    save_json(OUTPUT/'phase_6b_perception_regression.json',
              dict(status='PASS' if matches else 'FAIL',exact_summary_match=matches,
                   **{key:measured[key] for key in keys}))
    return int(not matches)


if __name__=='__main__':
    import argparse

    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--perception-replay',action='store_true')
    if parser.parse_args().perception_replay:
        raise SystemExit(replay_perception())
    summarize()

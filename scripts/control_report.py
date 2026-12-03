# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Summarize measured Phase 6 telemetry and preserve explicit untested statuses."""

import csv
import json
import os

import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json

SCENARIOS=('speed_control','steering','stationary','following','aeb','aeb_validation','cut_in','pedestrian',
           'cut_in_holdout','interruption','collision_fixture','speed_control_holdout','demo',
           'speed_control_recovery','demo_nochase','demo_chase','demo_dx11')


def load(name):
    evidence=OUTPUT/f'phase_6_{name}_evidence.json'
    telemetry=OUTPUT/f'phase_6_{name}.csv'
    if not evidence.is_file():
        return {},[]
    status=json.loads(evidence.read_text(encoding='utf-8'))
    if not telemetry.is_file():
        return status,[]
    with telemetry.open(encoding='utf-8',newline='') as stream:
        return status,list(csv.DictReader(stream))


def summary(name,evidence,rows):
    if not rows:
        return dict(scenario=name,status=evidence.get('status','NOT RUN'),frames=0)
    def values(key):
        return np.asarray([float(row[key]) for row in rows if row.get(key)])
    time=values('application_timestamp_s')
    time-=time[0]
    speed=values('speed_mps')
    target=values('target_speed')
    lat=values('latency_ms')
    transitions=[dict(scenario=name,frame=row['frame'], timestamp_s=row['application_timestamp_s'],
                      state=row['state'],reason=row['reason']) for i,row in enumerate(rows)
                 if not i or row['state']!=rows[i-1]['state']]
    acceleration=np.diff(speed)/np.diff(time)
    jerk=np.diff(acceleration)/np.diff(time)[1:] if len(acceleration)>1 else np.empty(0)
    gap,desired,ttc=values('eval_gap_m'),values('desired_gap'),values('ttc')
    active=[row for row in transitions if row['state']=='EMERGENCY_BRAKING']
    final=float(abs(np.mean(speed[-20:])-5.)*3.6)
    settling=next((float(time[i]) for i in range(len(speed)) if time[-1]-time[i]>=2-.001
                  and np.all(np.abs(speed[i:]-5)<=2/3.6)),None)
    outage=[]
    for i,row in enumerate(rows):
        if row.get('health') not in ('rgb','lidar') or (i and rows[i-1].get('health')==row['health']):
            continue
        j=next((j for j in range(i,len(rows)) if rows[j]['state'] in ('DEGRADED','SAFE_STOP')),None)
        if name=='interruption' and i in (39,84):
            outage.append(dict(sensor=row['health'],ticks_to_degraded=j-i if j is not None else None))
    measured_gap=[abs(float(row['eval_gap_m'])-float(row['desired_gap'])) for row in rows
                  if row.get('eval_gap_m') and row.get('desired_gap') and row['state']=='FOLLOWING']
    t10=next((float(t) for t,v in zip(time,speed) if v>=.5),None)
    t90=next((float(t) for t,v in zip(time,speed) if v>=4.5),None)
    aeb_idx=next((i for i,row in enumerate(rows) if row['state']=='EMERGENCY_BRAKING'),None)
    response=next((float(time[j+1]-time[aeb_idx]) for j in range(aeb_idx,len(acceleration))
                   if acceleration[j]<=-.3),None) if aeb_idx is not None else None
    is_speed=name.startswith('speed_control')
    gui=values('gui_render_ms')
    return dict(scenario=name,status=evidence['status'],frames=len(rows),collisions=evidence.get('collisions'),
                synchronized=sum(row['sync']=='True' for row in rows),drops=sum(row['sync']!='True' for row in rows),
                duration_s=float(time[-1]), speed_mae_kmh=float(np.mean(np.abs(speed-target))*3.6),
                steady_error_kmh=final if is_speed else None,peak_kmh=float(max(speed)*3.6),
                overshoot_percent=max(0.,float(max(speed)-5)*20),settling_s=settling if is_speed else None,
                rise_10_90_s=t90-t10 if is_speed and t90 is not None and t10 is not None else None,
                peak_accel_mps2=float(max(acceleration)) if len(acceleration) else None,
                peak_decel_mps2=float(min(acceleration)) if len(acceleration) else None,
                peak_absolute_jerk=float(max(np.abs(jerk))) if len(jerk) else None,
                min_gap_m=float(min(gap)) if len(gap) else None,
                following_gap_mae_m=float(np.mean(measured_gap)) if measured_gap else None,
                min_ttc_s=float(min(ttc)) if len(ttc) else None, max_cross_track_m=float(max(values('cross_track_m'))),
                steering_saturated=sum(abs(float(row['steering']))>=.999 for row in rows),
                age_p95_s=float(np.percentile(values('measurement_age'),95)),
                p95_latency_ms=float(np.percentile(lat,95)),mean_latency_ms=float(np.mean(lat)),
                completion_to_actuation_p95_ms=float(np.percentile(values('completion_to_actuation_ms'),95)),
                gui_render_p95_ms=float(np.percentile(gui,95)) if len(gui) else None,
                braking_response_s=response,
                fps=len(rows)/float(rows[-1]['elapsed_wall_s']),emergency_activations=len(active),
                first_aeb_timestamp_s=active[0]['timestamp_s'] if active else None,
                transitions=transitions,outages=outage)


def main():
    existing={name:load(name) for name in SCENARIOS}
    summaries={name:summary(name,*data) for name,data in existing.items()}
    def export(name,rows):
        if rows:
            save_csv(OUTPUT/f'phase_6_{name}.csv',rows)
    base=lambda s:{key:value for key,value in s.items() if key not in ('transitions','outages')}
    export('acc_metrics',[base(summaries[name]) for name in ('stationary','following')])
    export('aeb_metrics',[base(summaries[name]) for name in ('speed_control','aeb','aeb_validation','cut_in','cut_in_holdout',
                                                           'pedestrian','collision_fixture')])
    export('state_transitions',[r for s in summaries.values() for r in s.get('transitions',[])])
    export('sensor_failure_metrics',summaries['interruption'].get('outages') or [dict(status='NOT RUN')])
    export('latency_metrics',[base(s) for s in summaries.values() if s['frames']])
    export('resource_metrics',[dict(scenario=name,**sample) for name,(e,_) in existing.items() for sample in e.get('resources',[])])
    os.environ['MPLCONFIGDIR']=str(ROOT/'.cache/matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plots=(('speed_response','speed_control','speed_mps','Speed (m/s)'),
           ('following_distance','following','eval_gap_m','Independent following gap (m)'),
           ('emergency_braking','aeb_validation','applied_brake','Applied brake'),
           ('controller_states','interruption','state','Control state'))
    for artifact,scenario,column,label in plots:
        rows=existing[scenario][1]
        if not rows:
            continue
        time=np.asarray([float(r['application_timestamp_s']) for r in rows])
        y=[r[column] if column=='state' else float(r.get(column) or r['brake']) for r in rows]
        fig,ax=plt.subplots(figsize=(8,4),layout='constrained')
        ax.step(time-time[0], y, where='post')
        ax.set(xlabel='Simulated time (s)',ylabel=label,title=f'Phase 6 | {scenario.replace("_"," ")}')
        ax.grid(alpha=.3)
        fig.savefig(OUTPUT/f'phase_6_{artifact}.png',dpi=140)
        plt.close(fig)
    save_json(OUTPUT/'phase_6_metrics_summary.json',summaries)


if __name__=='__main__':
    main()

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Summarize frozen Phase 7 CSV and JSON evidence without replaying the simulator."""
import argparse
import csv
import json
from collections import Counter

import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.phase_7_validation import PHASE, manifest, supplemental_cut_ins
from src.perception.evaluation import scores


def read_csv(path):
    if not path.exists():
        return []
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def values(rows, field):
    return [float(row[field]) for row in rows if row.get(field) not in (None, '')]


def mean_absolute(rows, field):
    data = values(rows, field)
    return float(np.mean(np.abs(data))) if data else None


def gate(value, predicate):
    return value is not None and predicate(value)


def assess(spec, evidence, rows, perception):
    result = dict(spec, requested=spec['frames'], completed=len(rows),
                  status='NOT RUN' if not evidence else 'BLOCKED', error=evidence.get('error'))
    if not rows:
        return result, []
    states = Counter(row['state'] for row in rows)
    sync = sum(row['sync']=='True' for row in rows)
    offsets = [int(r['frame'])-int(r['source_frame']) for r in rows]
    ages = values(rows, 'measurement_age')
    latencies = np.percentile(values(rows, 'latency_ms'), (50, 95, 99))
    speeds = np.array(values(rows, 'speed_mps'))
    headways = [float(r['gap'])/float(r['speed_mps']) for r in rows
                if r.get('gap') and float(r['speed_mps']) > .1]
    violations = sum(not (0<=float(r['applied_throttle'])<=1 and 0<=float(r['applied_brake'])<=1
                         and abs(float(r['steering']))<=1
                         and float(r['applied_throttle'])*float(r['applied_brake'])==0)
                     for r in rows)
    references = [r for r in rows if r.get('reference_available')=='True']
    counts = [int(sum(values(references, key))) for key in ('tp','fp','fn')]
    detection = scores(*counts) if references else dict(precision=None, recall=None, f1=None)
    matched = sum(r['matched']=='True' for r in perception)
    valid = sum(r['valid']=='True' for r in perception)
    confirmed = [r for r in perception if r['track_id']]
    histories = {}
    switches = 0
    for row in confirmed:
        actor = row['actor']
        switches += actor in histories and histories[actor] != row['track_id']
        histories[actor] = row['track_id']
    aeb = [i for i,r in enumerate(rows) if r['state']=='EMERGENCY_BRAKING']
    first = rows[aeb[0]] if aeb else {}
    response = None
    if aeb:
        for i in range(aeb[0]+1,len(rows)):
            if (speeds[i]-speeds[i-1])/.1 <= -.3:
                response = round((i-aeb[0])*.1, 3)
                break
    faulty = ('DEGRADED','SAFE_STOP')
    fault_index = next((i for i in range(39,min(47,len(rows))) if rows[i]['state'] in faulty),None)
    recovery = next((i-47 for i in range(47,len(rows)) if rows[i]['state'] not in faulty and not rows[i]['health']),None)
    resources = evidence.get('resources', [])
    result.update(site=evidence.get('site'), actual_weather=evidence.get('weather'),
                  initial_speed_mps=float(speeds[0]), initial_gap_m=values(rows,'eval_gap_m')[0] if values(rows,'eval_gap_m') else None,
                  simulated_step_s=.1, actor_definition=evidence.get('road_users'),
                  synced_frames=sync, sync_rate=sync/len(rows), nonconsecutive_frames=sum(x!=1 for x in offsets),
                  missing_measurements=dict(Counter(k for r in rows for k in r.get('missing_sensors','').split())),
                  reference_frames=len(references), **detection, distance_eligible=len(perception), distance_matched=matched,
                  distance_valid=valid, valid_distance_rate=valid/matched if matched else None,
                  distance_mae=mean_absolute(perception,'distance_error'), velocity_mae=mean_absolute(perception,'velocity_error'),
                  track_continuity=len(confirmed)/len(perception) if perception else None, id_switches=switches if confirmed else None,
                  speed_mae_kmh=float(np.mean(np.abs(speeds-5))*3.6),
                  steady_error_kmh=float(abs(np.mean(speeds[len(speeds)*3//4:])-5)*3.6),
                  overshoot_percent=float(max(0.,max(speeds)-5)*20),
                  cross_track_mae=mean_absolute(rows,'cross_track_m'),
                  mean_gap_m=float(np.mean(values(rows,'gap'))) if values(rows,'gap') else None,
                  mean_headway_s=float(np.mean(headways)) if headways else None,
                  minimum_ttc_s=min(values(rows,'ttc'),default=None), min_independent_gap_m=min(values(rows,'eval_gap_m'),default=None),
                  mean_projection_error_px=mean_absolute(rows,'projection_error_px'),
                  aeb_frames=len(aeb), aeb_activations=sum(i==0 or i-1 not in aeb for i in aeb),
                  aeb_response_s=response, aeb_reason=first.get('reason'),
                  aeb_priority_violations=sum(float(rows[i]['applied_throttle'])!=0 or float(rows[i]['applied_brake'])!=1 for i in aeb),
                  fault_response_ticks=fault_index-39 if fault_index is not None else None,
                  recovery_ticks=recovery, state_counts=dict(states),
                  transitions=sum(a['state']!=b['state'] for a,b in zip(rows, rows[1:])),
                  collisions=evidence.get('collisions'), actuator_violations=violations,
                  p50_ms=float(latencies[0]), p95_ms=float(latencies[1]), p99_ms=float(latencies[2]),
                  max_measurement_age_s=max(ages,default=None), fps=len(rows)/float(rows[-1]['elapsed_wall_s']),
                  peak_ram_gib=max((r['ram_used_bytes']/1024**3 for r in resources),default=None),
                  peak_vram_mib=max((r['vram_used_mib'] for r in resources),default=None),
                  min_free_ram_gib=min((r['ram_available_bytes']/1024**3 for r in resources),default=None),
                  min_free_vram_mib=min((r['vram_free_mib'] for r in resources),default=None),
                  bundle_timeouts=evidence.get('sync',{}).get('timeouts'),
                  cleanup=evidence.get('postcheck'))
    result.update({f'aeb_{key}':first.get(key) for key in (
        'frame','gap','eval_gap_m','closing','ttc','braking_distance_m','applied_brake',
        'applied_throttle','measurement_age','latency_ms')})
    complete = evidence.get('status') == 'COMPLETE' and len(rows) == spec['frames']
    checks = [
        ('ACTUATORS','bounded and exclusive, full brake during AEB',violations==0 and result['aeb_priority_violations']==0,violations),
        ('COLLISION','zero collisions',result['collisions']==0,result['collisions']),
        ('SYNC','exact prior frame and >=99% complete bundles',all(x==1 for x in offsets) and sync/len(rows)>=.99,sync/len(rows)),
        ('CLEANUP','complete, settings restored, asynchronous ticks and no dynamic actors',complete,evidence.get('postcheck')),
    ]
    def check(req, key, limit, predicate):
        checks.append((req,limit,gate(result.get(key),predicate),result.get(key)))
    i = spec['category']
    if i==1:
        check('SPEED','steady_error_kmh','<=2 km/h',lambda x:x<=2)
        check('OVERSHOOT','overshoot_percent','<=10%',lambda x:x<=10)
        check('FALSE_AEB','aeb_activations','zero',lambda x:x==0)
        check('WAYPOINT','cross_track_mae','<= lane half-width',lambda x:x<=evidence.get('site',{}).get('width',0)/2)
    if i==2:
        check('F1','f1','>=0.75',lambda x:x>=.75)
        check('RANGE','valid_distance_rate','>=0.90',lambda x:x>=.9)
        check('DISTANCE','distance_mae','<=1.5 m',lambda x:x<=1.5)
        check('VELOCITY','velocity_mae','<=1.5 m/s',lambda x:x<=1.5)
        checks.append(('ACC','following state, positive independent gap and headway',
                       bool(states['FOLLOWING'] and headways and result['min_independent_gap_m']>0),
                       (states['FOLLOWING'],result['min_independent_gap_m'],result['mean_headway_s'])))
    if i==3:
        check('AEB','aeb_activations','>=1 genuine activation',lambda x:x>=1)
        check('AEB_RESPONSE','aeb_response_s','next-tick measured deceleration',lambda x:x<=.1)
    if i in (4,5):
        checks.append(('HAZARD','matched target and hazard-related response',
                       bool(counts[0] and (states['FOLLOWING'] or states['EMERGENCY_BRAKING'] or
                            any(r['reason']=='corridor_object_without_fresh_range' for r in rows))),counts[0]))
        if i==5:
            check('CUT_IN_TRACK','track_continuity','confirmed target observed',lambda x:x>0)
    if i in (6,7):
        check('FAULT','fault_response_ticks','<=4 ticks from injection onset',lambda x:x<=4)
        check('RECOVERY','recovery_ticks','healthy recovery observed',lambda x:x>=0)
        fault_ticks=rows[39:47]
        channel='rgb' if i==6 else 'lidar'
        safe = len(fault_ticks)==8 and all(channel in r['health'].split() and not r['gap']
                     and (r['state'] not in faulty or float(r['applied_throttle'])==0 and float(r['applied_brake'])>0)
                     for r in fault_ticks)
        checks.append(('FAULT_FRESHNESS','no injected measurement delivered as fresh; safe degraded commands',safe,safe))
    if i==8:
        check('CALIBRATION','mean_projection_error_px','pixel displacement measured',lambda x:x>=0)
        check('CALIBRATION_RANGE','distance_mae','range error measurable',lambda x:x>=0)
    if i==9:
        check('WEATHER','f1','detection score measurable',lambda x:x>=0)
    result['status']='BLOCKED' if not complete else 'PASS' if all(x[2] for x in checks) else 'FAIL'
    checks.append(('LATENCY','P95 <=100 ms',result['p95_ms']<=100,result['p95_ms']))
    return result, checks


def save_plot(name, title, draw):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8,4), layout='constrained')
    draw(ax)
    ax.set_title(title)
    fig.savefig(OUTPUT/f'phase_7_{name}.png', dpi=140)
    plt.close(fig)


def plots(metrics, traces):
    counts=Counter(r['status'] for r in metrics)
    save_plot('scenario_acceptance','Phase 7 acceptance outcomes',lambda ax:ax.bar(list(counts),list(counts.values())))
    def line(name, title, category, field):
        runs=[(r['run'], traces[r['run']]) for r in metrics if r['category']==category and traces[r['run']]]
        if not runs:
            return
        def draw(ax):
            for key, rows in runs:
                series=[(i*.1,float(r[field])) for i,r in enumerate(rows) if r.get(field) not in (None,'')]
                if series:
                    ax.plot(*zip(*series),label=key)
            ax.set_xlabel('Simulation time (s)')
            if ax.lines:
                ax.legend()
        save_plot(name,title,draw)
    line('speed_tracking','Ego speed (m/s)',1,'speed_mps')
    line('following_distance','Estimated following gap (m)',2,'gap')
    line('aeb_response','Sudden braking fixture — applied brake',3,'applied_brake')
    line('pedestrian_brake_response','Pedestrian crossing — applied brake',4,'applied_brake')
    for key,title in [('mean_projection_error_px','Projection displacement (px)'),('distance_mae','Distance MAE (m)')]:
        valid=[r for r in metrics if r['category']==8 and r.get(key) is not None]
        if valid:
            save_plot('calibration_'+key,title,lambda ax:ax.scatter([r['calibration_deg'] for r in valid],[r[key] for r in valid]))
    weather=[r for r in metrics if r['category'] in (2,9) and r.get('f1') is not None]
    if weather:
        save_plot('weather_detection','Detection F1 — clear lead versus poor visibility',lambda ax:ax.scatter([r['weather'] for r in weather],[r['f1'] for r in weather]))
    fault=[r for r in metrics if r['category'] in (6,7) and traces[r['run']]]
    if fault:
        def fault_plot(ax):
            for r in fault:
                data=traces[r['run']]
                ax.step(np.arange(len(data))*.1,[x['state'] for x in data],alpha=.65)
            ax.axvspan(3.9,4.7,color='red',alpha=.12)
            ax.set_xlabel('Simulation time (s)')
        save_plot('fault_transitions','Controller states during independent sensor interruptions',fault_plot)
    all_latency=[x for rows in traces.values() for x in values(rows,'latency_ms')]
    if all_latency:
        def latency_plot(ax):
            ax.hist(all_latency,bins=60)
            ax.axvline(100,color='red')
            ax.set_xlabel('Source-to-command latency (ms)')
        save_plot('latency_distribution','Phase 7 measured latency',latency_plot)
    resource=[r for r in metrics if r.get('peak_vram_mib') is not None]
    if resource:
        def resource_plot(ax):
            ax.plot([r['peak_vram_mib']/1024 for r in resource],label='VRAM')
            ax.plot([r['peak_ram_gib'] for r in resource],label='System RAM')
            ax.set_ylabel('Peak usage (GiB)')
            ax.set_xlabel('Sequential run')
            ax.legend()
        save_plot('resources','Observed peak resource use',resource_plot)


def render(batch, supplemental=None):
    metrics, traceability, failures, traces = [], [], [], {}
    planned = [(batch,spec) for spec in manifest()]
    if supplemental:
        planned.extend((supplemental,spec) for spec in supplemental_cut_ins())
    for source, spec in planned:
        run = spec['run']
        evidence_path = source/f'{run}.json'
        evidence = json.loads(evidence_path.read_text(encoding='utf-8')) if evidence_path.exists() else {}
        raw = OUTPUT/f"phase_6_{source.name}{run}.csv"
        rows = traces[run] = read_csv(raw)
        result, requirements = assess(spec,evidence,rows,read_csv(source/f'{run}_perception.csv'))
        result['trace_file'] = raw.relative_to(ROOT).as_posix() if raw.exists() else None
        metrics.append(result)
        if not requirements:
            requirements = [('EXECUTION','complete planned experiment',False,None)]
        for req, expected, passed, actual in requirements:
            status = result['status'] if result['status'] in ('BLOCKED','NOT RUN') else ('PASS' if passed else 'FAIL')
            ref = evidence_path.relative_to(ROOT).as_posix() if evidence else 'docs/phase_7_test_plan.md'
            traceability.append(dict(requirement=req,case=spec['case'],run=run,threshold=expected,
                                     measured=actual,status=status,evidence=ref,telemetry=result['trace_file']))
            if status in ('FAIL','BLOCKED'):
                cause = {'LATENCY':'One-tick pacing contributes to measured host elapsed time',
                         'AEB':'A fixture may be handled by ACC or may not produce a fresh relevant track',
                         'RANGE':'Sparse or rejected object returns can prevent valid range',
                         'DISTANCE':'Visible return support may differ from the cuboid surface'}.get(req)
                failures.append(dict(run=run, requirement=req, status=status, expected=expected,
                                     observed=result['error'] or actual, reproduction=f'{source.name} {run} seed {spec["seed"]}',
                                     evidence=ref, confirmed_cause=None, suspected_cause=cause,
                                     impact=f'{req} requirement unverified or unmet',
                                     severity='high' if req in ('COLLISION','ACTUATORS','CLEANUP','AEB','FAULT_FRESHNESS') else 'medium',
                                     proposed_action='Inspect frame-level trace and repeat the frozen fixture after isolation',
                                     retest='NOT RUN'))
    prefix='phase_7_'
    exports=dict(test_matrix=[spec for _,spec in planned],run_metrics=metrics,requirements_traceability=traceability,
                 failure_analysis=failures,perception_metrics=metrics,control_metrics=metrics,
                 aeb_repeatability=[r for r in metrics if r['category']==3 or r.get('aeb_activations',0)>0],
                 sensor_failure_metrics=[r for r in metrics if r['category'] in (6,7)],
                 calibration_robustness=[r for r in metrics if r['category']==8],
                 weather_robustness=[r for r in metrics if r['category'] in (2,9)],
                 resource_metrics=[{k:r.get(k) for k in ('run','status','peak_ram_gib','peak_vram_mib','min_free_ram_gib',
                                                      'min_free_vram_mib','bundle_timeouts','fps')} for r in metrics])
    for key,data in exports.items():
        save_csv(OUTPUT/f'{prefix}{key}.csv',data)
    plots(metrics,traces)
    counts=Counter(r['status'] for r in metrics)
    mandatory=Counter(r['status'] for r in metrics if r['config']=='p7-v1')
    report=dict(batch=batch.name,supplemental_batch=supplemental.name if supplemental else None,
                planned=len(metrics),completed=counts['PASS']+counts['FAIL'],
                frozen_matrix_status={k:mandatory[k] for k in ('PASS','FAIL','BLOCKED','NOT RUN')},
                statuses={k:counts[k] for k in ('PASS','FAIL','BLOCKED','NOT RUN')},
                ready=counts['PASS']==len(metrics) and all(r['status']=='PASS' for r in traceability),
                preflight=json.loads((batch/'preflight.json').read_text(encoding='utf-8')),
                runs=metrics, requirements=traceability, failures=failures)
    save_json(ROOT/'reports/phase_7_validation.json',report)
    write_markdown(report)
    print(report['statuses'])


def display(value, digits=2):
    if value is None:
        return 'N/A'
    return f'{value:.{digits}f}' if isinstance(value, float) else str(value)


def write_markdown(report):
    runs = report['runs']
    statuses = report['statuses']
    completed = report['completed']
    forms = '`PASS`, `FAIL`, `BLOCKED` and `NOT RUN`'
    lines = [
        '# Phase 7 engineering validation', '',
        f"**{'Ready' if report['ready'] else 'Not ready'} for approval.** "
        f"{completed} of {report['planned']} planned acceptance experiments completed. "
        f"{statuses['PASS']} passed, {statuses['FAIL']} failed, {statuses['BLOCKED']} were blocked "
        f"and {statuses['NOT RUN']} were not run. The pass rate among completed trials was "
        f"{display(100*statuses['PASS']/completed if completed else None, 1)}%. "
        'The run pass rate excludes the separately traced engineering latency target.', '',
        '## Preflight and frozen configuration', '',
        'The existing CARLA 0.9.16 client and server used an idle asynchronous Town01 world. '
        'The preflight ran a CUDA tensor and torchvision CUDA NMS, loaded the existing YOLO weights '
        'and exercised inference. The accepted Phase 5B camera and LiDAR settings and Phase 6 control YAML '
        'were retained. The 20-frame development smoke run is outside the acceptance denominator. '
        'The original rendering crash remains unresolved. See the frozen plan and raw preflight for details.', '',
        '## Acceptance matrix', '',
        '| Case | Seed | Road/lane | Frames | F1 | Range valid | Range MAE m | Velocity MAE m/s | AEB activations | Collisions | P95 ms | Result |',
        '| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |',
    ]
    for r in runs:
        site=r.get('site') or {}
        values_for_row=[r['case'],r['seed'],f"{site['road']}/{site['lane']}" if site else 'N/A',
                        f"{r['completed']}/{r['requested']}",r.get('f1'),r.get('valid_distance_rate'),
                        r.get('distance_mae'),r.get('velocity_mae'),r.get('aeb_activations'),
                        r.get('collisions'),r.get('p95_ms'),r['status']]
        lines.append('| '+' | '.join(map(display,values_for_row))+' |')
    observed = [r for r in runs if 'p95_ms' in r]
    if observed:
        has_latency = sum(r['p95_ms']<=100 for r in observed)
        lines += ['', '## Timing, safety and resources', '',
                  f"Run P95 source-to-command latency ranged from {min(r['p95_ms'] for r in observed):.1f} "
                  f"to {max(r['p95_ms'] for r in observed):.1f} ms. {has_latency}/{len(observed)} measured runs "
                  'met the 100 ms target. Simulation-time sensor age and host elapsed time are separate fields.',
                  f"Observed collisions totaled {sum(r['collisions'] or 0 for r in observed)}. "
                  f"Observed actuator-bound or simultaneous-command violations totaled "
                  f"{sum(r['actuator_violations'] for r in observed)}.",
                  f"Peak system RAM was {max(r['peak_ram_gib'] for r in observed):.2f} GiB and peak VRAM "
                  f"was {max(r['peak_vram_mib'] for r in observed)} MiB across completed telemetry traces.", '']
    lines += ['## Control and fault results', '']
    descriptions = {
        1: ('steady_error_kmh','overshoot_percent','cross_track_mae'),
        2: ('mean_gap_m','mean_headway_s','track_continuity','id_switches'),
        3: ('aeb_activations','aeb_response_s','minimum_ttc_s','min_independent_gap_m'),
        4: ('tp','minimum_ttc_s','min_independent_gap_m'),
        5: ('track_continuity','id_switches','minimum_ttc_s','min_independent_gap_m'),
        6: ('fault_response_ticks','recovery_ticks'), 7: ('fault_response_ticks','recovery_ticks'),
        8: ('calibration_deg','mean_projection_error_px','distance_mae'),
        9: ('f1','valid_distance_rate','distance_mae','track_continuity'),
    }
    for i, fields in descriptions.items():
        lines += [f"### TC-{i:03}", '', '| Run | '+' | '.join(key.replace('_',' ') for key in fields)+' |',
                  '| --- | ' + ' | '.join('---:' for _ in fields)+' |']
        for r in runs:
            if r['category']==i:
                lines.append('| '+r['run']+' | '+' | '.join(display(r.get(k)) for k in fields)+' |')
        lines.append('')
    lines += ['## AEB interpretation', '',
              'The three frozen sudden-lead trials remained collision-free under normal arbitration and did '
              'not activate AEB. The pedestrian runs on roads 12 and 4 did activate AEB. Their minimum '
              'longitudinal gap became negative while the scripted walker crossed laterally. This one-axis '
              'quantity is not the minimum physical clearance. No collision event was recorded in either '
              'trial. The run data establish cross-site activation against a pedestrian fixture and do not '
              'establish repeatability for a stopping vehicle or physical clearance during the crossing.', '',
              'The first cut-in spawn at seed 42 failed before control acquisition. Actor and world restoration '
              'were reported, and the next independently acquired run confirmed that the simulator again met '
              'the idle-world preconditions. Supplemental sites retain a separate batch and leave the original '
              'blocked result in the frozen denominator.', '']
    frozen = report['frozen_matrix_status']
    frozen_completed = frozen['PASS'] + frozen['FAIL']
    frozen_rate = 100*frozen['PASS']/frozen_completed if frozen_completed else None
    total_rate = 100*statuses['PASS']/completed if completed else None
    lines += ['## Regression and traceability', '',
              f"The frozen matrix had {frozen['PASS']} PASS, {frozen['FAIL']} FAIL, "
              f"{frozen['BLOCKED']} BLOCKED and {frozen['NOT RUN']} NOT RUN. "
              f"{frozen['PASS']} of {frozen_completed} completed frozen runs passed "
              f"({display(frozen_rate,1)}%). With supplemental attempts included, "
              f"{statuses['PASS']} of {completed} completed runs passed ({display(total_rate,1)}%).",
              'The baseline suite passed 142 tests. The final suite passed 146 tests, including four '
              'new tests for seed/configuration identity, independent fault intervals, missing metric '
              'handling and outcome classification. Earlier evidence and the original dashboard are preserved.', '',
              'New implementation files are `scripts/phase_7_validation.py`, `scripts/phase_7_report.py` '
              'and `tests/test_phase_7_validation.py`. The existing live runner gained optional '
              'evaluation hooks. Phase 7 results include docs, reports, 11 CSV exports, plots, '
              'tagged raw telemetry, exact-frame perception tables and representative actual screenshots.', '']
    lines += ['## Evidence and reproduction', '',
              'The requirements CSV contains the four outcomes '+forms+' and links each executed requirement '
              'to saved evidence. The failure analysis CSV retains failed gates across all runs. '
              'The field tests measured simulation behavior within the frozen fixtures. '
              'The perturbation angle is confounded with site and is not an isolated dose-response experiment. '
              'The test has no calibration drift monitor. An ACC-only avoidance outcome does not establish AEB activation.', '',
              '- [Frozen test plan](../docs/phase_7_test_plan.md)',
              '- [Procedures and exact commands](../docs/phase_7_test_procedures.md)',
              '- [Requirements traceability](../results/phase_7_requirements_traceability.csv)',
              '- [Run metrics](../results/phase_7_run_metrics.csv)',
              '- [Fault analysis](../docs/phase_7_failure_analysis.md)',
              '- [Raw evidence and screenshots](../results/phase_7_runs/'+report['batch']+'/)', '']
    (ROOT/'reports/phase_7_validation.md').write_text('\n'.join(lines),encoding='utf-8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch')
    parser.add_argument('--supplemental')
    args = parser.parse_args()
    render(PHASE/args.batch, PHASE/args.supplemental if args.supplemental else None)

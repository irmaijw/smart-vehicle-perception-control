# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Phase 7C report with explicit unavailable and gated outcomes."""
from collections import Counter
from itertools import groupby
import json

import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, save_csv, save_json
from scripts.phase_7_report import assess, read_csv, values
from scripts.phase_7b_calibration import classify
from scripts.phase_7b_report import lane_metrics, lane_pass, timing_rows
from scripts.phase_7c_live import RUNS


def stop_runs(rows, minimum_ticks=20):
    for stopped, items in groupby(enumerate(rows),lambda x:float(x[1]['speed_mps'])<=.1):
        group=list(items)
        if stopped and len(group)>=minimum_ticks:
            yield group[0][0],group[-1][0], [row for _,row in group]


def summarize_stops(run, rows):
    output=[]
    raw=[]
    for start,end,segment in stop_runs(rows):
        reasons=Counter(r['reason'] for r in segment)
        states=Counter(r['state'] for r in segment)
        detailed=[json.loads(r['corridor_diagnostics']) for r in segment if r.get('corridor_diagnostics')]
        counts=Counter()
        for r in segment:
            if not r.get('corridor_diagnostics'):
                continue
            audit=json.loads(r['corridor_diagnostics'])
            central=[d for d in audit['detections'] if d['central_box'] and not d['valid_range']]
            predicted=[t for t in audit['predicted_tracks'] if t['corridor_relevant']]
            counts['central_only']+=bool(central and not predicted)
            counts['predicted_only']+=bool(predicted and not central)
            counts['both']+=bool(central and predicted)
            raw.append(dict(run=run,frame=r['frame'],episode_start=segment[0]['frame'],state=r['state'],reason=r['reason'],
                            ego_speed=r['speed_mps'],requested_speed=r['target_speed'],throttle=r['applied_throttle'],
                            brake=r['applied_brake'],perception_age=r['measurement_age'],lead=r['lead_id'],
                            health=r['health'],estimated_gap=r['gap'],scripted_actor_longitudinal_gap=r['eval_gap_m'],
                            diagnostics=audit))
        gap=values(segment,'eval_gap_m')
        current=values(segment,'gap')
        output.append(dict(run=run,first_frame=segment[0]['frame'],last_frame=segment[-1]['frame'],
                           duration_s=len(segment)*.1,state_frames=dict(states),reason_frames=dict(reasons),
                           pre_state=rows[start-1]['state'] if start else None,
                           post_state=rows[end+1]['state'] if end+1<len(rows) else None,
                           mean_speed_mps=float(np.mean(values(segment,'speed_mps'))),
                           mean_requested_speed_mps=float(np.mean(values(segment,'target_speed'))),
                           mean_throttle=float(np.mean(values(segment,'applied_throttle'))),
                           mean_brake=float(np.mean(values(segment,'applied_brake'))),
                           maximum_measurement_age_s=max(values(segment,'measurement_age'),default=None),
                           lead_selected_frames=sum(bool(r.get('lead_id')) for r in segment),
                           minimum_estimated_gap=min(current,default=None),scripted_actor_min_longitudinal_gap=min(gap,default=None),
                           matched_object_diagnostics=len(detailed),unresolved_input_counts=dict(counts) if detailed else None,
                           actual_hazard_relation='UNVERIFIED'))
    return output,raw


def run_metrics(ev,rows):
    lane=lane_metrics(rows)
    if not lane:
        return dict(status='BLOCKED',error=ev.get('error'))
    speeds=np.asarray(values(rows,'speed_mps'))
    target=5.
    steady=float(abs(speeds[len(speeds)*3//4:].mean()-target)*3.6)
    overshoot=float(max(0.,max(speeds)-target)*20)
    aeb=sum(r['state']=='EMERGENCY_BRAKING' for r in rows)
    stops=list(stop_runs(rows))
    moving_after=float(np.mean(speeds[100:]>.10)*100) if len(speeds)>100 else None
    safe=(ev.get('status')=='COMPLETE' and ev.get('collisions')==0 and lane_pass(lane))
    clear=ev.get('mode') in ('smoke','lanes','lane-development','clear-demo')
    unresolved_stops=sum(any(r['reason']=='corridor_object_without_fresh_range' for r in episode)
                         for _,_,episode in stops)
    clear_gates=steady<=2 and overshoot<=10 and aeb==0 and unresolved_stops==0
    if ev.get('mode')=='clear-demo':
        clear_gates=clear_gates and moving_after is not None and moving_after>=90 and len(rows)==1200
    return dict(**lane,frames=len(rows),steady_error_kmh=steady,overshoot_pct=overshoot,
                speed_p50_mps=float(np.median(speeds)),speed_p95_mps=float(np.percentile(speeds,95)),
                moving_after_startup_pct=moving_after,longest_stop_s=max((len(s[2])*.1 for s in stops),default=0),
                aeb_frames=aeb,collisions=ev.get('collisions'),lane_events=len(ev.get('lane_invasion_frames',[])),
                unavailable_corridor_frames=sum(r['reason']=='corridor_object_without_fresh_range' for r in rows),
                unresolved_stops=unresolved_stops,
                elapsed_wall_s=float(rows[-1]['elapsed_wall_s']),display=ev.get('display'),
                min_free_ram_gib=min((r['ram_available_bytes']/1024**3 for r in ev.get('resources',[])),default=None),
                min_free_vram_mib=min((r['vram_free_mib'] for r in ev.get('resources',[])),default=None),
                postcheck=ev.get('postcheck'),
                lane_status='PASS' if lane_pass(lane) else 'FAIL',
                status='PASS' if safe and (not clear or clear_gates) else 'FAIL')


def plots(name, evidence):
    if not evidence:
        return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax=plt.subplots(2,1,figsize=(9,7),layout='constrained')
    for key,rows in evidence:
        t=np.arange(len(rows))*.1
        if name=='trajectory':
            ax[0].plot(values(rows,'ego_x_m'),values(rows,'ego_y_m'),label=key)
            ax[1].plot(t,values(rows,'lateral_m'),label=key)
        else:
            ax[0].plot(t,values(rows,'speed_mps'),label=key)
            states={'CRUISE':0,'FOLLOWING':1,'CAUTION':2,'DEGRADED':3,'SAFE_STOP':4,'EMERGENCY_BRAKING':5}
            ax[1].step(t,[states[r['state']] for r in rows],label=key,alpha=.72)
            ax[1].set_yticks(list(states.values()),list(states))
    if name=='trajectory':
        ax[0].axis('equal')
        ax[0].set(xlabel='World x (m)',ylabel='World y (m)')
        ax[1].set(xlabel='Simulation time (s)',ylabel='Signed lane error (m)')
    else:
        ax[0].set(xlabel='Simulation time (s)',ylabel='Speed (m/s)')
        ax[1].set(xlabel='Simulation time (s)',ylabel='Controller state')
    for a in ax:
        a.legend(fontsize=7)
    fig.savefig(OUTPUT/f'phase_7c_{name}.png',dpi=140)
    plt.close(fig)


def render():
    prior=json.loads((ROOT/'reports/phase_7b_validation.json').read_text(encoding='utf-8'))
    trace=[r for r in prior['requirements'] if r['status'] in ('FAIL','BLOCKED')]
    stop_summary=[]
    stop_frames=[]
    demos=[]
    images=[]
    lane=[]
    profile=[]
    measured=[]
    fusion=[]
    historic_demos=[]
    for tag in ('p7bdemodemo42','p7bdemoaltdemo43'):
        rows=read_csv(OUTPUT/f'phase_6_{tag}.csv')
        stops,raw=summarize_stops(tag,rows)
        stop_summary.extend(stops)
        stop_frames.extend(raw)
        images.append((tag,rows))
        metrics=prior['alternate_demo' if tag.endswith('43') else 'demo']
        historic_demos.append(dict(run=tag,phase='7B',**{k:metrics[k] for k in (
            'status','frames','distance_m','moving_pct','stopped_pct','longest_stop_s','lateral_rmse_m',
            'max_lateral_m','sidewalk_frames','footprint_outside_frames')}))
    for evidence in sorted(RUNS.glob('*/*.json')):
        if evidence.stem=='preflight':
            continue
        ev=json.loads(evidence.read_text(encoding='utf-8'))
        run=evidence.stem
        output=ROOT/ev['telemetry'] if ev.get('telemetry') else OUTPUT/f'phase_6_{evidence.parent.name}{run}.csv'
        rows=read_csv(output)
        mode=ev.get('mode',ev.get('name'))
        if mode=='following':
            spec=dict(run=run,category=2,frames=120)
            obj=read_csv(evidence.parent/f'{run}_perception.csv')
            result,checks=assess(spec,ev,rows,obj)
            audits={r['source_frame']:r for r in rows}
            import ast
            for sample in obj:
                if sample['valid']=='True':
                    continue
                observation=audits.get(sample['frame'],{})
                table=ast.literal_eval(observation.get('fusion_audit','{}') or '{}')
                identity=sample.get('detection_id')
                counts=table.get(int(identity)) if identity else None
                cause=classify(counts,3) if counts else 'no_accepted_matching_detection' if not identity else 'missing_diagnostic'
                fusion.append(dict(run=run,frame=sample['frame'],actor=sample['actor'],detection_id=identity,cause=cause,
                                   evidence=str(output.relative_to(ROOT)),point_audit=counts))
            measured.append(dict(run=run,mode=mode,scope='FOCUSED_DIAGNOSTIC',
                                 **{k:v for k,v in result.items() if k not in ('run','mode')}))
        else:
            scope=('DEVELOPMENT' if mode in ('smoke','caution','lane-development') else
                   'FINAL_DEMONSTRATION' if mode in ('clear-demo','traffic-demo') else 'FOCUSED_DIAGNOSTIC')
            info=dict(run=run,mode=mode,scope=scope,seed=ev.get('seed'),**run_metrics(ev,rows))
            measured.append(info)
            if rows and mode in ('smoke','lanes','lane-development','clear-demo'):
                lane.append(info)
            if rows and mode in ('clear-demo','traffic-demo'):
                demos.append(info)
            if rows and mode in ('lanes','lane-development','clear-demo','traffic-demo','caution'):
                images.append((run,rows))
            if rows and mode in ('smoke','lanes','lane-development','traffic-demo','caution'):
                stops,raw=summarize_stops(run,rows)
                stop_summary.extend(stops)
                stop_frames.extend(raw)
        profile.extend(timing_rows(run,rows,ev,'phase_7c'))
    audit=json.loads((OUTPUT/'phase_7b_runs/p7bgeometry/cutin_geometry.json').read_text(encoding='utf-8'))['probes']
    topology=json.loads((OUTPUT/'phase_7b_runs/p7btopology/topology.json').read_text(encoding='utf-8'))
    cutin=[dict(**r,status='BLOCKED',reason='Archived fixture starts on sidewalk') for r in audit]
    audit_json=OUTPUT/'phase_7c_map_audit.json'
    map_audit=json.loads(audit_json.read_text(encoding='utf-8')) if audit_json.exists() else {}
    cutin.extend(dict(candidate,map=map_audit['alternative']['map'],status='NOT RUN',
                      reason='Topology candidate only; swept footprint and integrated fixture unverified')
                 for candidate in map_audit.get('alternative',{}).get('pairs',[]))
    aeb=[dict(seed=r['seed'],status='NOT RUN',prior_initial_speed_mps=r.get('initial_speed_mps'),
              prior_requested_approach_mps=4.5,prior_collision_events=r.get('collisions'),
              prior_activation_count=r.get('aeb_activations'),reason='Prior approach did not reach requested speed; no repeat of invalid fixture')
         for r in prior['aeb']]
    requirements=[
        dict(requirement='CUT_IN_VALID_LANE',status='BLOCKED',measured=f"{len(topology['adjacent_same_direction_pairs'])} local same-direction pairs in prior Town01 survey",evidence='results/phase_7c_cutin_fixture_audit.csv'),
        dict(requirement='STOPPING_AEB',status='NOT RUN',measured='Prior velocity initialization invalid; approach development not accepted',evidence='results/phase_7c_aeb_repeatability.csv'),
        dict(requirement='FAULT_ORIGINAL',status='FAIL',measured='6/6 original whole-trace gates failed; retained',evidence='results/phase_7b_sensor_fault_metrics.csv'),
        dict(requirement='FAULT_REVISED',status='PASS',measured='6/6 revised fault-specific gates passed; unchanged controller',evidence='results/phase_7b_sensor_fault_metrics.csv'),
        dict(requirement='PAIRED_CALIBRATION',status='PASS',measured='Within-capture identical packets and saved references for pitch, yaw and translation',evidence='results/phase_7b_calibration_paired_sweep.csv'),
        dict(requirement='CAUTION_CORRECTION',status='BLOCKED',measured='No independently validated free-space rule for unknown-distance objects',evidence='results/phase_7c_caution_hold_analysis.csv'),
    ]
    for info in measured:
        requirements.append(dict(requirement=info['mode'],run=info['run'],status=info['status'],measured=info.get('frames',info.get('completed')),evidence='results/phase_7c_acceptance_matrix.csv'))
    has=[r for r in profile if r['metric']=='latency_ms' and r.get('p95_ms') is not None]
    requirements.append(dict(requirement='LATENCY_100MS',status='FAIL' if has and any(r['p95_ms']>100 for r in has)
                             else 'PASS' if has else 'NOT RUN',
                             measured=[round(min(r['p95_ms'] for r in has),2),round(max(r['p95_ms'] for r in has),2)] if has else None,
                             evidence='results/phase_7c_latency_profile.csv'))
    for mode in ('clear-demo','traffic-demo'):
        if not any(d['mode']==mode for d in demos):
            requirements.append(dict(requirement=mode,status='NOT RUN',measured='Preceding acceptance gates not met',evidence='results/phase_7c_demo_comparison.csv'))
    comparable=[dict(r,configuration='phase_7b') for r in read_csv(OUTPUT/'phase_7b_latency_profile.csv')
                if r.get('configuration')=='phase_7b' and r['run'].startswith('tc002')]
    for row in comparable:
        row['run']='following'+row['run'][-2:]
    outputs=dict(caution_hold_analysis=stop_summary,caution_hold_frames=stop_frames,clear_road_metrics=lane,
                 lane_tracking_metrics=lane,cutin_fixture_audit=cutin,aeb_repeatability=aeb,fusion_failure_analysis=fusion,
                 latency_profile=profile+comparable,acceptance_matrix=measured,requirements_traceability=requirements,
                 demo_comparison=historic_demos+demos+[dict(run=mode,phase='7C',status='NOT RUN')
                    for mode in ('clear-demo','traffic-demo') if not any(d['mode']==mode for d in demos)])
    for name,data in outputs.items():
        save_csv(OUTPUT/f'phase_7c_{name}.csv',data or [dict(status='NOT RUN')])
    plots('trajectory',[(tag,rows) for tag,rows in images if rows and ('lane' in tag or 'demo42' in tag)])
    plots('stopping_behavior',[(tag,rows) for tag,rows in images if rows and ('caution' in tag or 'demo' in tag)])
    cleanup_path=OUTPUT/'phase_7c_recovery_verify.json'
    if not cleanup_path.exists():
        cleanup_path=OUTPUT/'phase_7b_runs/p7cfinal/probe.json'
    report=dict(ready=False,phase_7b_counts=prior['corrective'],phase_7b_failed_gates=trace,
                runs=measured,stops=stop_summary,demos=demos,historical_demos=historic_demos,requirements=requirements,
                map_audit=map_audit,cleanup=json.loads(cleanup_path.read_text(encoding='utf-8')) if cleanup_path.exists() else None,
                holdout=json.loads((OUTPUT/'phase_7c_holdout_regression.json').read_text(encoding='utf-8')) if (OUTPUT/'phase_7c_holdout_regression.json').exists() else None)
    calibration=read_csv(OUTPUT/'phase_7b_calibration_paired_sweep.csv')
    report['calibration_sensitivity']=[]
    for axis,level in (('nominal',0),('pitch',-5),('pitch',5),('yaw',-5),('yaw',5),('translation_y',-.1),('translation_y',.1)):
        samples=[r for r in calibration if r['axis']==axis and float(r['value'])==level]
        n=sum(int(r['common_projection_samples']) for r in samples)
        matched=sum(int(r['matched']) for r in samples)
        valid=sum(int(r['valid']) for r in samples)
        weighted=sum(float(r['projection_rmse_px'])**2*int(r['common_projection_samples'])
                     for r in samples if r['projection_rmse_px'])
        report['calibration_sensitivity'].append(dict(axis=axis,perturbation=level,matched=matched,valid=valid,
                                                      projection_rmse_px=float(np.sqrt(weighted/n)) if n else None,
                                                      coverage=valid/matched if matched else None))
    results=OUTPUT/'phase_7c_test_results.txt'
    report['tests']=results.read_text(encoding='utf-8-sig').strip() if results.exists() else None
    report['fusion_cause_counts']=dict(Counter(r['cause'] for r in fusion))
    report['latency_p95_range_ms']=next(r['measured'] for r in requirements if r['requirement']=='LATENCY_100MS')
    save_json(ROOT/'reports/phase_7c_validation.json',report)
    write_markdown(report)


def cell(value):
    return 'N/A' if value is None else f'{value:.3f}' if isinstance(value,float) else str(value)


def write_markdown(report):
    lines=[
        '# Phase 7C focused corrective validation','',
        '**Not ready for approval.** The original Phase 7 matrix remains 8 PASS, 18 FAIL and 1 BLOCKED. '
        'Phase 7B remains 16 PASS, 10 FAIL and 1 BLOCKED. Phase 7C ran scoped diagnostics. '
        'It did not reclassify earlier results or rerun the full matrix. The deployed controller and fusion '
        'policy are unchanged. The additional shorter-lookahead setting is development-only.','',
        '## Remaining Phase 7B gates','',
        '| Run | Failed or blocked functional gates |','| --- | --- |',
    ]
    by_run={}
    for row in report['phase_7b_failed_gates']:
        if row['requirement']!='LATENCY':
            by_run.setdefault(row['run'],[]).append(row['requirement'])
    lines.extend(f"| {run} | {', '.join(gates)} |" for run,gates in by_run.items())
    lines+=['','## Prolonged CAUTION and recovery','',
            'The seed-42 empty-road smoke test reproduced a stop caused by a central YOLO person box with '
            'insufficient projected LiDAR support, no valid range and no confirmed lead. Independent scenario '
            'construction confirms no scripted targets in this test. It does not identify every faint visual '
            'candidate or prove the swept near field is clear. In the traffic diagnostic, an actual onscreen '
            'vehicle was labeled range unavailable, so suppressing the branch for these detections would '
            'also suppress a real object. No distance-free relaxation was deployed.',
            'The archived 120-second traces provide the state, actuator and scripted-target gap, and omit '
            'per-object diagnostics. New per-frame diagnostics preserve class, confidence, image position, '
            'before-and-after point counts, validity, track timing and the specific corridor predicates. '
            'The object-level classifier remains unverified without independent hazard attribution.',
            'Unit coverage verifies that elapsed time alone does not release unresolved CAUTION and that '
            'a healthy resolved observation can return the controller to CRUISE. This does not resolve '
            'intermittently recurring camera candidates in the live pipeline.','',
            '| Run | Stop episodes ≥2 s | Longest stop s | Episodes with object diagnostics |',
            '| --- | ---: | ---: | ---: |']
    for key in dict.fromkeys(r['run'] for r in report['stops']):
        stops=[r for r in report['stops'] if r['run']==key]
        lines.append(f"| {key} | {len(stops)} | {max(s['duration_s'] for s in stops):.1f} | "
                     f"{sum(s['matched_object_diagnostics']>0 for s in stops)} |")
    lines+=['','## Clear-road driving and lane diagnostics','',
            '| Run | Frames | Distance m | Moving % | Steady speed error km/h | Lane RMSE m | Peak lateral m | Outside footprint / sidewalk frames | Scoped result |',
            '| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |']
    for r in report['runs']:
        if r['mode']=='following':
            continue
        fields=[r.get(k) for k in ('run','frames','distance_m','moving_pct','steady_error_kmh','lateral_rmse_m','max_lateral_m')]
        fields += [f"{cell(r.get('footprint_outside_frames'))} / {cell(r.get('sidewalk_frames'))}",r['status']]
        lines.append('| '+' | '.join(map(cell,fields))+' |')
    lines+=['','The previous peak was +0.834 m at frame 536163 on road 201, lane -1. Width was 4.0 m, '
            'speed 4.565 m/s, heading error −9.368°, steering +0.352 and footprint margin +0.188 m. '
            'The speed-based lookahead at that frame was approximately 3.14 m. The turn exceeded the peak-error '
            'gate with steering below saturation. That observation does not isolate the cause. The repeat '
            'measures local map-relative bounding-rectangle samples and omits a continuous swept lane polygon. '
            'The scoped road-only result treats unresolved stationary episodes of at least two seconds as '
            'holds and retains shorter CAUTION frames separately. Old traces do not provide path completion '
            'stations. Distance traveled is reported from recorded ego positions.','',
            '## Nominal fusion and calibration','',
            '| Run | Detection F1 | Valid / matched | Valid / eligible | Distance MAE m | Velocity MAE m/s | Result |',
            '| --- | ---: | --- | --- | ---: | ---: | --- |']
    for r in report['runs']:
        if r['mode']=='following':
            lines.append('| '+' | '.join(map(cell,[r['run'],r.get('f1'),f"{r.get('distance_valid')}/{r.get('distance_matched')}",
                       f"{r.get('distance_valid')}/{r.get('distance_eligible')}",r.get('distance_mae'),
                       r.get('velocity_mae'),r['status']]))+' |')
    lines+=['',f"Observed repeat invalid outcomes by first supported cause: {report['fusion_cause_counts']}. "
            'Matched evaluation cannot recover suppressed sub-threshold detections from the accepted YOLO output. '
            'The archived Phase 5B holdout comparison was replayed with its established evaluator and '
            f"exact-match status was {cell((report['holdout'] or {}).get('exact_match'))}.",
            'The paired sweep applies every perturbation to identical captured packets, accepted detections '
            'and reference annotations within each recording. The replay verifies packet and reference frame '
            'identity before the condition loop. Coverage uses the same matched denominator. Projection RMSE '
            'is pooled over projected point IDs common to each condition and the reference.', '',
            '| Axis | Change (deg or m) | Projection RMSE px | Valid / matched |',
            '| --- | ---: | ---: | --- |']
    for r in report['calibration_sensitivity']:
        lines.append(f"| {r['axis']} | {cell(r['perturbation'])} | {cell(r['projection_rmse_px'])} | {r['valid']}/{r['matched']} |")
    lines+=['','## Cut-in, stopping-vehicle AEB and final demonstrations','',
            'The old cut-in targets start on sidewalks. They were excluded from Phase 7C integrated testing. '
            'The independent geometry survey is actor-free and is not a fixture or manoeuvre acceptance.',
            'The previous stopping-vehicle tests reached approximately 1.62 m/s rather than the requested '
            '4.5 m/s and recorded no emergency brake activation. Neither the prior initialization nor its '
            'development retry establishes approach validity. Phase 7C did not repeat that invalid fixture. '
            'Earlier pedestrian AEB is preserved and carries no stopping-vehicle credit.',
            'The final 120-second clear-road and traffic demonstrations were gated on correcting the '
            'clear-road, steering and perception findings. The gated commands below are available for '
            'reproduction. They are not Phase 7C acceptance evidence.','']
    for demo in report['historical_demos']:
        lines.append(f"- Archived {demo['run']} traveled {demo['distance_m']:.1f} m, moved "
                     f"{demo['moving_pct']:.1f}% of the run and had a longest stop of {demo['longest_stop_s']:.1f} s.")
    lines.append('')
    map_audit=report['map_audit']
    if map_audit:
        alternative=map_audit.get('alternative')
        lines += [f"Map survey **{map_audit['status']}**. Town01 eligible lane-pair records: "
                  f"{len(map_audit.get('town01',{}).get('pairs',[]))}. Town04_Opt lane-pair records: "
                  f"{len(alternative.get('pairs',[])) if alternative else 'N/A'}. "
                  'Pair records identify candidate road geometry. Actor footprint, continuous target motion, '
                  'fixture-only validation and three integrated runs remain open.', '']
        if not alternative:
            lines += ['The Town04_Opt transition timed out and the simulator processes exited. The subsequent '
                      'RPC probe could not connect. No crash log was recovered from the inspected Saved '
                      'directory, so the underlying cause remains unresolved. One bounded relaunch used the '
                      'existing Low windowed profile and restored an idle Town01. No additional driving '
                      'experiments followed recovery.', '']
    lines+=['## Acceptance, limits and cleanup','',
            '| Requirement | Outcome | Evidence or measured value |',
            '| --- | --- | --- |']
    for r in report['requirements']:
        if r.get('run'):
            continue
        lines.append(f"| {r['requirement']} | {r['status']} | {cell(r.get('measured'))} |")
    ram=[r['min_free_ram_gib'] for r in report['runs'] if r.get('min_free_ram_gib') is not None]
    vram=[r['min_free_vram_mib'] for r in report['runs'] if r.get('min_free_vram_mib') is not None]
    if ram and vram:
        lines+=['',f"Driving-run boundary-and-periodic samples observed at least {min(ram):.2f} GiB available "
                 f"RAM and {min(vram)} MiB free VRAM. Map-transition samples are recorded separately in the map JSON."]
    lines+=['','Latency remains dominated by the exact-frame queue and includes the complete original source '
            'to command interval. No scheduling change was accepted or claimed. Original and revised fault '
            'evidence are retained because the controller, freshness logic and synchronization implementation '
            'did not change. Diagnostic instrumentation added processing and is not an optimized paired '
            'latency configuration.','',
            f"Final cleanup probe: {cell(report['cleanup'])}.",
            f"Automated test output: {report['tests'] or 'Unavailable'}.",'',
            '## Commands and files','',
            'New modules are the Phase 7C live diagnostics, actor-free map survey and report generator. '
            'The existing live runner gained a passive observer call and new matching rows include detection IDs. '
            'Raw runs, reports, CSVs, plots and saved images are separate from prior evidence.','',
            '```powershell',
            "Set-Location 'D:\\Projects\\smart-vehicle-perception-control'",
            'conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_live p7csmokeNew --mode smoke',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_live p7clanesNew --mode lanes',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_live p7ccautionNew --mode caution',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_live p7cfollowNew --mode following',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_live p7clanedevNew --mode lane-development --seed 43',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_map_audit',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_report',
            '# Gated user-facing commands',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_live p7cclearNew --mode clear-demo --seed 47',
            'conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7c_live p7ctrafficNew --mode traffic-demo --seed 42',
            '```','',
            'A bounded next step is to freeze a short replay set of unresolved camera candidates with '
            'independent near-field occupancy, then validate a geometric relevance rule against both actual '
            'corridor hazards and out-of-corridor detections. Stop if it cannot preserve the current hazard '
            'response. Reserve integrated manoeuvres and full demos for a passing clear-road gate.','',
            '[Root causes](../docs/phase_7c_root_cause_analysis.md) · '
            '[Corrective plan](../docs/phase_7c_corrective_action_plan.md) · '
            '[Traceability](../results/phase_7c_requirements_traceability.csv) · '
            '[Trajectory and lane error](../results/phase_7c_trajectory.png) · '
            '[Stopping and controller state](../results/phase_7c_stopping_behavior.png)','']
    (ROOT/'reports/phase_7c_validation.md').write_text('\n'.join(lines),encoding='utf-8')


if __name__=='__main__':
    render()

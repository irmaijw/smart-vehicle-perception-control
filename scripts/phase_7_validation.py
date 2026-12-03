# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Frozen Phase 7 live scenario matrix and independent evaluation."""
import argparse
import json
from collections import deque
from dataclasses import replace
from time import monotonic

import numpy as np
import cv2

from scripts.calibration_demo import ROOT, OUTPUT, save_csv, save_json
from scripts.control_live import claim, scenario
from scripts.detection_demo import preflight
from scripts.fusion_optimization import configuration
from scripts.integrated_perception_test import capture_reference, setup
from scripts.perception_live_test import instance_camera, xyz
from scripts.sensor_smoke_test import ResourceGuard
from src.calibration.extrinsics import perturb
from src.calibration.projection import project
from src.control.controller import Settings
from src.control.dashboard import front_view
from src.perception.detector import Detector
from src.perception.evaluation import Annotation, match
from src.sensors.synchronizer import Synchronizer
from src.simulation.carla_client import connect

CASES = (
    ('speed_control', 180), ('following', 120), ('aeb', 110),
    ('pedestrian', 80), ('cut_in', 85), ('interruption', 85),
    ('interruption', 85), ('following', 100), ('following', 100),
)
SEEDS = (42, 43, 47)
PHASE = OUTPUT / 'phase_7_runs'


def manifest():
    return [dict(case=f'TC-{i:03}', run=f'tc{i:03}s{seed}', category=i, mode=mode,
                 frames=frames, seed=seed, calibration_deg=(1, 3, 5)[j] if i == 8 else 0,
                 weather='fog_rain_low_sun' if i == 9 else 'clear_noon', config='p7-v1')
            for i, (mode, frames) in enumerate(CASES, 1) for j, seed in enumerate(SEEDS)]


def supplemental_cut_ins():
    template = manifest()[12]
    return [dict(template, seed=seed, run=f'tc005s{seed}', config='p7-v1-supplemental')
            for seed in (44, 45, 46)]


class Evaluation:
    def __init__(self, spec, settings, batch):
        self.spec = spec
        self.detector = settings[2]
        self.camera, self.reference = settings[5:7]
        self.fog = spec['category'] == 9
        self.history = deque(maxlen=2)
        self.previous = {}
        self.rows = []
        self.screenshot = batch / f"{spec['run']}.png"

    def record_site(self, world, pose, report):
        lane = world.get_map().get_waypoint(pose.location)
        report['site'] = dict(road=lane.road_id, lane=lane.lane_id, s=lane.s,
                              x=pose.location.x, y=pose.location.y,
                              width=lane.lane_width, junction=lane.is_junction)

    def camera_context(self, world, ego, sensors, manager, report):
        report['instance'] = {}
        self.mask_sync = Synchronizer(('instance',), 8, world.get_snapshot().frame + 1)
        return instance_camera(world, ego, sensors.sensors['rgb'], self.mask_sync, manager, report['instance'])

    def injection(self, tick):
        return {6: 'rgb', 7: 'lidar'}.get(self.spec['category']) if 40 <= tick < 48 else None

    def capture(self, snapshot, targets):
        vertices = [(actor.id, spec[0], frozenset(actor.semantic_tags),
                     xyz(actor.bounding_box.get_world_vertices(snapshot.find(actor.id).get_transform())))
                    for actor, spec, _ in targets]
        self.history.append((snapshot.frame, vertices))

    def evaluate(self, row, packet, rgb, lidar, detections, fused, tracks, projection, pose):
        frame = row['source_frame']
        stamp = row['source_timestamp_s']
        if self.spec['calibration_deg'] and lidar is not None and projection is not None:
            reference = project(lidar.data, self.reference, self.camera)
            _, actual, baseline = np.intersect1d(projection.indices, reference.indices, return_indices=True)
            row['projection_error_px'] = float(np.mean(np.linalg.norm(
                projection.pixels[actual] - reference.pixels[baseline], axis=1))) if len(actual) else None
        mask = self.mask_sync.collect(frame, stamp, monotonic(), .02, .001).measurements.get('instance')
        row['missing_sensors'] = ' '.join(sorted(set((*packet.missing, *packet.invalid))))
        row['reference_available'] = rgb is not None and mask is not None
        if rgb is not None and len(self.history) == 2 and (detections or self.spec['category'] == 1) and not self.screenshot.exists():
            cv2.imwrite(str(self.screenshot), front_view(rgb.data, fused, tracks, projection))
        if not row['reference_available']:
            return
        source_frame, vertices = self.history[0]
        if source_frame != frame:
            raise RuntimeError('Evaluation reference frame mismatch')
        refs = capture_reference(vertices, rgb, mask, self.camera, pose)
        labels = [Annotation(**ref['annotation']) for ref in refs]
        good, wrong, missed, _ = match(detections, labels, self.detector.confidence, self.detector.evaluation_iou)
        row.update(tp=len(good), fp=len(wrong), fn=len(missed))
        distances = {ref['annotation']['actor_id']: ref['surface_x_m'] for ref in refs}
        metric_labels = [label for label in labels if not label.ignored and 5 <= distances[label.actor_id] <= 30]
        matched, *_ = match(detections, metric_labels, self.detector.confidence, self.detector.evaluation_iou)
        by_actor = {label.actor_id: det for det, label in matched}
        objects = {obj.detection_id: obj for obj in fused}
        updates = {track.detection_id: track for track in tracks if track.measurement_valid and not track.predicted_only}
        for label in metric_labels:
            target = label.actor_id
            estimate = by_actor.get(target)
            obj = objects.get(estimate.detection_id) if estimate else None
            track = updates.get(estimate.detection_id) if estimate else None
            previous = self.previous.get(target)
            rate = (distances[target] - previous[1]) / (stamp - previous[0]) if previous else None
            confirmed = track is not None and track.state == 'confirmed'
            self.rows.append(dict(frame=frame, actor=target, matched=estimate is not None,
                                  detection_id=estimate.detection_id if estimate else None,
                                  valid=obj is not None and obj.valid,
                                  distance_error=obj.ego_xyz_m[0]-distances[target] if obj and obj.valid else None,
                                  velocity_error=track.relative_velocity_mps[0]-rate if confirmed and rate is not None else None,
                                  track_id=track.track_id if confirmed else None))
            self.previous[target] = stamp, distances[target]


def run_one(spec, client, settings, detector, controller, batch, audit_factory=Evaluation):
    name = spec['run']
    report = dict(spec=spec, status='BLOCKED', resources=[])
    audit = audit_factory(spec, settings, batch)
    changed = list(settings)
    changed[0] = replace(settings[0], seed=spec['seed'], timeout=8.)
    if spec['calibration_deg']:
        changed[6] = perturb(settings[6], (0., spec['calibration_deg'], 0.))
    client.set_timeout(8.)
    with claim(client):
        try:
            output = scenario(spec['mode'], spec['frames'], detector, changed, client, controller,
                              ResourceGuard(report['resources']), report, artifact_name=f'{batch.name}{name}',
                              validation=audit)
            world = client.get_world()
            first = world.wait_for_tick(5).frame
            last = world.wait_for_tick(5).frame
            ids = [a.id for a in world.get_actors() if a.type_id.startswith(('vehicle.', 'walker.', 'sensor.'))]
            report['postcheck'] = dict(frames=[first, last], synchronous=world.get_settings().synchronous_mode,
                                       remaining_dynamic_actors=ids)
            report['status'] = 'COMPLETE' if len(output) == spec['frames'] and last > first and not ids and not report['postcheck']['synchronous'] and report['world']['settings_restored'] else 'BLOCKED'
        except (RuntimeError, ValueError) as exc:
            report['error'] = str(exc)
        finally:
            save_json(batch / f'{name}.json', report)
            if audit.rows:
                save_csv(batch / f'{name}_perception.csv', audit.rows)
    print(name, report['status'], report.get('error',''), flush=True)
    return report


def main(audit_factory=Evaluation, output_root=PHASE):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch')
    parser.add_argument('--smoke', action='store_true')
    parser.add_argument('--supplemental-cut-in', action='store_true')
    args = parser.parse_args()
    if not args.batch.isascii() or not args.batch.isalnum():
        parser.error('Use an ASCII alphanumeric batch identifier')
    batch = output_root / args.batch
    batch.mkdir(parents=True, exist_ok=False)
    prior = json.loads((ROOT/'reports/phase_5b_validation.json').read_text(encoding='utf-8-sig'))
    settings = configuration(setup(), prior['selected'], prior['validated_paced_lag'])
    client, local, remote = connect(settings[0])
    resource_samples = []
    with claim(client):
        world = client.get_world()
        ResourceGuard(resource_samples).check('phase7', 'preflight', True)
        evidence = dict(client=local, server=remote, map=world.get_map().name,
                        town01_available=any(x.rsplit('/', 1)[-1] == 'Town01' for x in client.get_available_maps()),
                        asynchronous=not world.get_settings().synchronous_mode, resources=resource_samples,
                        inference=preflight(settings[2]))
        assert local == remote == '0.9.16' and evidence['town01_available'] and evidence['asynchronous']
        detector = Detector(settings[2], ROOT)
        for _ in range(6):
            detector.infer(np.zeros((480, 640, 3), dtype=np.uint8), 0, 0.)
        save_json(batch/'preflight.json', evidence)
    controller = Settings.load(ROOT/'configs/control.yaml')
    matrix = manifest()
    if args.smoke:
        matrix = [dict(matrix[3], frames=20, run='smoke')]
    elif args.supplemental_cut_in:
        matrix = supplemental_cut_ins()
    save_csv(batch/'manifest.csv', matrix)
    for spec in matrix:
        report = run_one(spec, client, settings, detector, controller, batch, audit_factory)
        if report['status'] == 'BLOCKED' and (not report.get('world', {}).get('settings_restored')
                or any(word in report.get('error', '').lower() for word in ('timeout', 'memory', 'device'))):
            raise RuntimeError('Stop after unresolved cleanup or simulator/resource failure')


if __name__ == '__main__':
    main()

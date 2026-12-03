# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Project the successful Phase 2 recording and measure extrinsic sensitivity."""

import csv
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import yaml

from scripts.smoke_test import ROOT, resources
from src.calibration.extrinsics import camera_from_lidar, perturb, pnp_pose
from src.calibration.intrinsics import Intrinsics
from src.calibration.metrics import compare, distance_summary, rotation_error_deg
from src.calibration.projection import project
from src.calibration.transforms import OPTICAL_FROM_CARLA, RH_FROM_LIDAR, inverse, parts
from src.calibration.visualization import overlay, save, title, top_view
from src.sensors.replay import Replay

OUTPUT = ROOT / 'results'


def save_json(path: Path, payload: dict) -> None:
    path.write_text(json.dumps(payload, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def save_csv(path: Path, rows: list[dict]) -> None:
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, list(dict.fromkeys(key for row in rows for key in row)))
        writer.writeheader()
        writer.writerows(rows)


def configuration() -> dict:
    return yaml.safe_load((ROOT / 'configs/calibration.yaml').read_text(encoding='utf-8'))


def successful_recording() -> Path:
    """Select the accepted nominal run through its saved result."""
    report = json.loads((ROOT / 'reports/phase_2_validation.json').read_text(encoding='utf-8-sig'))
    nominal = report['stages']['combined']
    if (report['status'] != 'PASS' or nominal['status'] != 'PASS' or report['replay']['status'] != 'PASS'
            or nominal['recorded_frames'] != nominal['complete']):
        raise RuntimeError('Phase 2 nominal recording did not pass completeness and replay checks')
    path = Path(nominal['recording_path']).resolve(strict=True)
    if not path.is_relative_to(Path(r'C:\Simulators\smart_vehicle_data\phase_2')):
        raise ValueError('Phase 2 recording is outside the authorized data directory')
    return path


def request_cases(config: dict) -> list[tuple]:
    result = []
    for category, names, key in (('rotation', ('roll', 'pitch', 'yaw'), 'rotation_degrees'),
                                 ('translation', ('x', 'y', 'z'), 'translation_metres')):
        for index, axis in enumerate(names):
            for magnitude in config[key]:
                offsets = tuple(magnitude if i == index else 0. for i in range(3))
                result.append((category, axis, magnitude, offsets if category == 'rotation' else (0.,)*3,
                               offsets if category == 'translation' else (0.,)*3))
    return result + [('rotation', 'combined', None, config['combined_rotation_deg'], config['combined_translation_m'])]


def run_projection(config: dict, sample) -> tuple[dict, np.ndarray, Intrinsics, list[dict], list[dict]]:
    """Stream replay and retain only matched displacement/depth samples for exact quantiles."""
    path = successful_recording()
    replay = Replay(path)
    applied = replay.metadata['applied']
    camera = Intrinsics.from_attributes(applied['rgb']['attributes'])
    mounts = camera_from_lidar(applied['rgb']['relative_transform'], applied['lidar']['relative_transform'])
    cases = request_cases(config)
    arrays = [[] for _ in cases]
    totals = np.zeros((len(cases), 5), dtype=int)
    rows, rejected_frames, representatives = [], [], []
    world_reference = None
    for index, packet in enumerate(replay.packets()):
        sample('recorded_projection')
        if not packet.valid:
            rejected_frames.append(packet.frame)
            continue
        rgb, lidar = (packet.measurements[name] for name in ('rgb', 'lidar'))
        transform = camera_from_lidar(rgb.transform, lidar.transform)
        if world_reference is None:
            world_reference = transform
        start = perf_counter()
        reference = project(lidar.data, transform, camera, config['minimum_depth_m'])
        rendered = project(lidar.data, transform, camera, config['minimum_depth_m'], nearest=True)
        wall = perf_counter() - start
        r, t = parts(transform)
        mr, mt = parts(mounts)
        rows.append(dict(frame=packet.frame, **reference.counts, nearest_retained=len(rendered.indices),
                         nearest_removed=rendered.counts['reject_same_pixel'],
                         coverage=len(reference.indices) / len(lidar.data) if len(lidar.data) else 0,
                         raster_coverage=len(rendered.indices) / (camera.width * camera.height),
                         projection_wall_s=wall, mount_translation_diff_m=float(np.linalg.norm(t - mt)),
                         mount_rotation_diff_deg=rotation_error_deg(r, mr)))
        for i, (_, _, _, angles, translation) in enumerate(cases):
            altered = project(lidar.data, perturb(transform, angles, translation), camera, config['minimum_depth_m'])
            summary, depth, distance = compare(reference, altered)
            totals[i] += [summary[key] for key in ('reference_valid', 'perturbed_valid', 'comparable', 'leaving', 'entering')]
            arrays[i].append(np.column_stack((depth, distance)).astype(np.float32))
        if index in config['representative_indices']:
            limits = tuple(config['color_depth_m'])
            raw = title(cv2.cvtColor(rgb.data, cv2.COLOR_RGB2BGR), f'Original RGB | frame {packet.frame}')
            view = overlay(rgb.data, rendered, f'Nominal pinhole projection | frame {packet.frame}', limits)
            altered = project(lidar.data, perturb(transform, cases[-1][3], cases[-1][4]), camera,
                              config['minimum_depth_m'], nearest=True)
            misaligned = overlay(rgb.data, altered, 'Injected roll, pitch, yaw and XYZ errors', limits)
            if not representatives:
                for name, image in (('original_rgb', raw), ('lidar_top_view', top_view(lidar.data, packet.frame)),
                                    ('nominal_overlay', view), ('misaligned_overlay', misaligned),
                                    ('overlay_comparison', np.hstack((view, misaligned)))):
                    save(OUTPUT / f'phase_3_{name}.png', image)
            raw = cv2.copyMakeBorder(raw, 0, view.shape[0] - raw.shape[0], 0, 0, cv2.BORDER_CONSTANT)
            save(OUTPUT / f'phase_3_rgb_projection_{packet.frame}.png', np.hstack((raw, view)))
            representatives.append(packet.frame)

    if world_reference is None:
        raise RuntimeError('No valid RGB-LiDAR frames in the recording')
    rotation, translation = [], []
    for i, (category, axis, magnitude, angles, offset) in enumerate(cases):
        depth, distance = np.concatenate(arrays[i]).T
        common = dict(axis=axis, magnitude=magnitude, roll_deg=angles[0], pitch_deg=angles[1], yaw_deg=angles[2],
                      x_m=offset[0], y_m=offset[1], z_m=offset[2])
        counts = dict(zip(('reference_valid', 'perturbed_valid', 'comparable', 'leaving', 'entering'),
                          map(int, totals[i])))
        output = rotation if category == 'rotation' else translation
        output.append(dict(**common, depth_bin='all', mean_depth_m=float(depth.mean()) if len(depth) else None,
                           **counts, **distance_summary(distance)))
        for low, high in zip(config['depth_edges_m'], config['depth_edges_m'][1:]):
            mask = (depth >= low) & (depth < high)
            output.append(dict(**common, depth_bin=f'{low:g}–{high:g}', comparable=int(mask.sum()),
                               mean_depth_m=float(depth[mask].mean()) if mask.any() else None,
                               **distance_summary(distance[mask])))
    flags = {key: value for key, value in applied['rgb']['attributes'].items()
             if key.startswith('lens_') or key == 'enable_postprocess_effects'}
    nominal = dict(camera_matrix=camera.matrix.tolist(), width=camera.width, height=camera.height,
                   horizontal_fov_deg=camera.horizontal_fov, vertical_fov_deg=camera.vertical_fov,
                   recorded_camera_render_attributes=flags, T_camera_from_lidar_mount=mounts.tolist(),
                   T_camera_from_lidar_first_world_frame=world_reference.tolist(),
                   T_optical_from_right_handed_lidar=pnp_pose(mounts).tolist(),
                   mount_baseline_m=float(np.linalg.norm(mounts[:3, 3])),
                   optical_basis_determinant=float(np.linalg.det(OPTICAL_FROM_CARLA)),
                   lidar_basis_determinant=float(np.linalg.det(RH_FROM_LIDAR)),
                   inverse_identity_max_abs=float(np.max(np.abs(inverse(world_reference) @ world_reference - np.eye(4)))),
                   max_mount_translation_diff_m=max(row['mount_translation_diff_m'] for row in rows),
                   max_mount_rotation_diff_deg=max(row['mount_rotation_diff_deg'] for row in rows))
    quantities = ('input', 'finite', 'positive_depth', 'in_image', 'nearest_retained', 'nearest_removed',
                  'reject_nonfinite', 'reject_depth', 'reject_bounds')
    counts = {key: sum(row[key] for row in rows) for key in quantities}
    evidence = dict(dataset=str(path), frames_processed=len(rows), rejected_frames=rejected_frames,
                    replay_errors=replay.errors, representatives=representatives, totals=counts,
                    mean_coverage=float(np.mean([row['coverage'] for row in rows])),
                    mean_raster_coverage=float(np.mean([row['raster_coverage'] for row in rows])),
                    in_image_per_frame_range=[min(row['in_image'] for row in rows), max(row['in_image'] for row in rows)],
                    projection_wall_ms_mean=1000 * float(np.mean([row['projection_wall_s'] for row in rows])),
                    projection_wall_ms_p95=1000 * float(np.percentile([row['projection_wall_s'] for row in rows], 95)),
                    nominal=nominal)
    save_json(OUTPUT / 'phase_3_nominal_calibration.json', nominal)
    save_csv(OUTPUT / 'phase_3_projection_metrics.csv', rows)
    save_csv(OUTPUT / 'phase_3_rotation_sensitivity.csv', rotation)
    save_csv(OUTPUT / 'phase_3_translation_sensitivity.csv', translation)
    return evidence, mounts, camera, rotation, translation


if __name__ == '__main__':
    start = perf_counter()
    evidence, *_ = run_projection(configuration(), lambda _: None)
    print(json.dumps({**evidence, 'demo_wall_s': perf_counter() - start}, indent=2))

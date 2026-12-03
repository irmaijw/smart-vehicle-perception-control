# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Execute recorded projection, sensitivity, and controlled PnP validation."""

import json
import platform
import sys
from datetime import datetime, timezone
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from scripts.calibration_demo import OUTPUT, ROOT, configuration, resources, run_projection, save_csv, save_json
from src.calibration.estimation import CONDITIONS, cv_project, trial
from src.calibration.extrinsics import perturb, pnp_pose
from src.calibration.projection import project
from src.calibration.transforms import RH_FROM_LIDAR, apply, inverse
from src.calibration.visualization import plots


def main() -> int:
    start = perf_counter()
    config = configuration()
    report = dict(captured_at_utc=datetime.now(timezone.utc).isoformat(), status='FAIL', configuration=config.copy(),
                  environment=dict(python=platform.python_version(), numpy=np.__version__, opencv=cv2.__version__,
                                   conda_environment=Path(sys.prefix).name), resource_samples=[])
    report['configuration']['depth_edges_m'] = [*config['depth_edges_m'][:-1], 'inf']

    def sample(stage: str, force: bool = False) -> None:
        rows = report['resource_samples']
        if force or not rows or perf_counter() - start - rows[-1]['wall_elapsed_s'] >= 1:
            try:
                rows.append(resources(start, stage))
            except (OSError, RuntimeError, ValueError, StopIteration) as exc:
                report.setdefault('resource_errors', []).append(str(exc))

    try:
        if Path.cwd() != ROOT or Path(sys.prefix).name != 'smart_vehicle' or not (Path(sys.prefix) / 'conda-meta').is_dir():
            raise RuntimeError('Run in the smart_vehicle environment from the project root')
        sample('baseline', True)
        projection_start = perf_counter()
        evidence, reference, camera, rotations, translations = run_projection(config, sample)
        report['projection'] = evidence
        report['projection_sweep_wall_s'] = perf_counter() - projection_start
        sample('after_projection', True)
        estimation_start = perf_counter()
        known = pnp_pose(reference)
        baseline = pnp_pose(perturb(reference, config['combined_rotation_deg'], config['combined_translation_m']))
        optical = np.array([[0, 0, 10], [2, 3, 12], [-1, -2, 8], [0, .5, 20]], dtype=float)
        rh = apply(inverse(known), optical)
        lh = rh @ RH_FROM_LIDAR.T
        result = project(np.column_stack((lh, np.ones(len(lh)))), reference, camera)
        agreement = float(np.max(np.abs(result.pixels - cv_project(rh, known, camera))))
        rows, poses = [], []
        for label, noise, outliers in CONDITIONS:
            for seed in config['seeds']:
                try:
                    row, estimated = trial(known, baseline, camera, seed, noise, outliers,
                                           config['train_points'], config['held_out_points'])
                    poses.append(dict(condition=label, seed=seed, T_optical_from_right_handed_lidar=estimated.tolist()))
                except (ValueError, cv2.error, np.linalg.LinAlgError) as exc:
                    row = dict(success=False, seed=seed, noise_px=noise, outlier_fraction=outliers, error=str(exc))
                rows.append(dict(condition=label, **row))
        report['estimation_wall_s'] = perf_counter() - estimation_start
        report['estimation_trials'] = rows
        report['independent_projection_max_pixel_error'] = agreement
        report['condition_success_rates'] = {
            label: sum(row['success'] for row in rows if row['condition'] == label) / len(config['seeds'])
            for label, *_ in CONDITIONS
        }
        save_csv(OUTPUT / 'phase_3_estimation_metrics.csv', rows)
        save_json(OUTPUT / 'phase_3_estimated_calibration.json', dict(
            reference=known.tolist(), deliberately_misaligned_baseline=baseline.tolist(), trials=poses,
            basis='Right-handed LiDAR forward/left/up to optical right/down/forward',
        ))
        sample('after_estimation', True)
        plots(OUTPUT, rotations, translations, rows)
        sample('after_figures', True)
        mandatory_limits = {'noiseless': config['noiseless_tolerance_px'],
                            'noise_1px': config['nominal_noise_tolerance_px'],
                            'outliers_20pct': config['outlier_tolerance_px']}
        checks = dict(
            inverse=evidence['nominal']['inverse_identity_max_abs'] <= config['inverse_tolerance'],
            handedness=(np.linalg.det(known[:3, :3]) > 0 and evidence['nominal']['optical_basis_determinant'] == -1),
            world_mount_consistency=(evidence['nominal']['max_mount_translation_diff_m'] <= config['mount_tolerance_m']
                                     and evidence['nominal']['max_mount_rotation_diff_deg'] <= config['mount_tolerance_deg']),
            independent_projection=agreement <= config['noiseless_tolerance_px'],
            recorded_projection=(evidence['frames_processed'] == config['expected_frames']
                                 and not evidence['replay_errors'] and not evidence['rejected_frames']
                                 and evidence['totals']['in_image'] > 0),
            perturbation_sweep=(len(set(config['rotation_degrees'])) >= 5
                                and len(set(config['translation_metres'])) >= 5),
            trials=len(set(config['seeds'])) >= 3,
            resources=bool(report['resource_samples']) and not report.get('resource_errors'),
        )
        for label, limit in mandatory_limits.items():
            checks[label] = all(row['success'] and row['held_clean_rmse_px'] <= limit
                                and row['held_positive_depth'] == config['held_out_points']
                                and row['improvement_px'] > 0 for row in rows if row['condition'] == label)
        report['acceptance'] = {key: 'PASS' if value else 'FAIL' for key, value in checks.items()}
        report['status'] = 'PASS' if all(checks.values()) else 'FAIL'
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
    report['total_wall_s'] = perf_counter() - start
    if report['resource_samples']:
        for key in ('ram_used_bytes', 'vram_used_mib'):
            report[f'peak_sampled_{key}'] = max(row[key] for row in report['resource_samples'])
    save_json(ROOT / 'reports/phase_3_validation.json', report)
    print(json.dumps({key: report[key] for key in ('status', 'acceptance', 'error', 'total_wall_s') if key in report}, indent=2))
    return int(report['status'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())

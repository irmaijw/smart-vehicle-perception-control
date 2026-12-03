# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Proper-rotation PnP and independent deterministic synthetic evaluation."""

import cv2
import numpy as np

from .intrinsics import Intrinsics
from .metrics import reprojection, rotation_error_deg
from .transforms import apply, inverse, parts, rigid

CONDITIONS = (
    ('noiseless', 0., 0.), ('noise_0.5px', .5, 0.), ('noise_1px', 1., 0.),
    ('noise_2px', 2., 0.), ('outliers_20pct', 1., .2), ('stress_50pct', 2., .5),
)


def cv_project(points: np.ndarray, pose: np.ndarray, camera: Intrinsics) -> np.ndarray:
    """Project right-handed LiDAR through the optical pose using OpenCV."""
    r, t = parts(pose)
    rotation_vector, _ = cv2.Rodrigues(r)
    pixels, _ = cv2.projectPoints(points, rotation_vector, t, camera.matrix, None)
    return pixels.reshape(-1, 2)


def _geometry(points: np.ndarray) -> None:
    singular = np.linalg.svd(points - points.mean(axis=0), compute_uv=False)
    if singular[0] <= 0 or singular[-1] / singular[0] < 1e-3:
        raise ValueError('Degenerate or ill-conditioned 3D correspondence geometry')


def estimate(points: np.ndarray, pixels: np.ndarray, camera: Intrinsics,
             robust: bool, seed: int) -> tuple[np.ndarray, np.ndarray]:
    """Estimate a proper optical pose and refine it using the selected inliers."""
    points, pixels = np.asarray(points, dtype=np.float64), np.asarray(pixels, dtype=np.float64)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 6
            or pixels.shape != (len(points), 2) or not np.isfinite(points).all()
            or not np.isfinite(pixels).all() or len(np.unique(points, axis=0)) < 6):
        raise ValueError('Need at least six distinct finite 3D–2D correspondences')
    _geometry(points)
    if np.linalg.matrix_rank(pixels - pixels.mean(axis=0)) < 2:
        raise ValueError('Degenerate 2D correspondence geometry')
    if robust:
        cv2.setRNGSeed(seed)
        success, rvec, tvec, selection = cv2.solvePnPRansac(
            points, pixels, camera.matrix, None, flags=cv2.SOLVEPNP_EPNP,
            iterationsCount=500, reprojectionError=4., confidence=.999,
        )
        inliers = selection.ravel() if selection is not None else np.empty(0, dtype=int)
    else:
        success, rvec, tvec = cv2.solvePnP(points, pixels, camera.matrix, None, flags=cv2.SOLVEPNP_ITERATIVE)
        inliers = np.arange(len(points))
    if not success or len(inliers) < 6:
        raise ValueError('PnP failed or returned fewer than six inliers')
    _geometry(points[inliers])
    if robust:
        rvec, tvec = cv2.solvePnPRefineLM(points[inliers], pixels[inliers], camera.matrix, None, rvec, tvec)
    rotation, _ = cv2.Rodrigues(rvec)
    pose = rigid(rotation, tvec.reshape(3))
    if np.any(apply(pose, points)[:, 2] <= 0):
        raise ValueError('Estimated pose placed calibration points behind the camera')
    return pose, inliers


def trial(reference: np.ndarray, baseline: np.ndarray, camera: Intrinsics, seed: int,
          noise: float, outlier_fraction: float, train_count: int, held_count: int) -> tuple[dict, np.ndarray]:
    """Use independent train/held RNG streams and clean OpenCV reference pixels."""
    train_rng, test_rng = (np.random.default_rng(stream) for stream in np.random.SeedSequence(seed).spawn(2))

    def dataset(rng: np.random.Generator, count: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        depth = rng.uniform(5, 45, count)
        optical = np.column_stack((rng.uniform(-.72, .72, count) * depth,
                                   rng.uniform(-.5, .5, count) * depth, depth))
        points = apply(inverse(reference), optical)
        clean = cv_project(points, reference, camera)
        return points, clean, clean + rng.normal(0, noise, clean.shape)

    train, _, observations = dataset(train_rng, train_count)
    held, clean, noisy = dataset(test_rng, held_count)
    outliers = train_rng.choice(train_count, size=round(outlier_fraction * train_count), replace=False)
    observations[outliers] = train_rng.uniform((0, 0), (camera.width, camera.height), (len(outliers), 2))
    pose, inliers = estimate(train, observations, camera, outlier_fraction > 0, seed)
    r, t = parts(pose)
    rr, rt = parts(reference)
    predicted = cv_project(held, pose, camera)
    held_metrics = reprojection(predicted, clean)
    baseline_rmse = reprojection(cv_project(held, baseline, camera), clean)['rmse_px']
    return dict(
        success=True, seed=seed, noise_px=noise, outlier_fraction=outlier_fraction,
        count_train=train_count, count_held_out=held_count, inliers=len(inliers),
        inlier_ratio=len(inliers) / train_count, injected_outliers=len(outliers),
        rejected_injected_outliers=len(np.setdiff1d(outliers, inliers)),
        translation_error_m=float(np.linalg.norm(t - rt)), rotation_error_deg=rotation_error_deg(r, rr),
        train_rmse_px=reprojection(cv_project(train, pose, camera), observations)['rmse_px'],
        train_inlier_rmse_px=reprojection(cv_project(train[inliers], pose, camera), observations[inliers])['rmse_px'],
        held_clean_rmse_px=held_metrics['rmse_px'], held_clean_median_px=held_metrics['median_px'],
        held_clean_p95_px=held_metrics['p95_px'], held_noisy_rmse_px=reprojection(predicted, noisy)['rmse_px'],
        baseline_held_rmse_px=baseline_rmse, improvement_px=baseline_rmse - held_metrics['rmse_px'],
        improvement_percent=100 * (1 - held_metrics['rmse_px'] / baseline_rmse),
        held_positive_depth=int(np.count_nonzero(apply(pose, held)[:, 2] > 0)),
    ), pose

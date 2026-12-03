# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Fuse exact-frame detections using exclusive point ownership."""

from math import isfinite
from time import perf_counter

import numpy as np

from src.calibration.intrinsics import Intrinsics
from src.calibration.projection import Projection, project
from src.calibration.transforms import apply, from_carla_pose
from src.perception.detection_types import Detection
from src.sensors.measurement import Measurement
from .config import FusionConfig
from .depth_clustering import foreground
from .distance_estimation import characterize
from .fused_object import FusedObject


def in_box(pixels: np.ndarray, box: tuple, inset: float) -> np.ndarray:
    x1, y1, x2, y2 = box
    dx, dy = (x2-x1)*inset, (y2-y1)*inset
    return ((pixels[:, 0] >= x1+dx) & (pixels[:, 0] < x2-dx)
            & (pixels[:, 1] >= y1+dy) & (pixels[:, 1] < y2-dy))


def fuse(detections: list[Detection], rgb: Measurement | None, lidar: Measurement | None,
         camera: Intrinsics, camera_from_lidar: np.ndarray, ego_from_lidar: np.ndarray,
         config: FusionConfig, calibration_id: str = 'nominal',
         timing: dict | None = None, audit: dict | None = None) -> tuple[list[FusedObject], Projection | None]:
    """Project once and reserve selected returns in descending confidence order."""
    if rgb is None:
        if detections:
            raise ValueError('Missing RGB with detections')
        return [], None
    if (not isfinite(rgb.timestamp) or rgb.data.shape[:2] != (camera.height, camera.width) or any(
            d.frame != rgb.frame or not isfinite(d.timestamp) or abs(d.timestamp-rgb.timestamp) > config.timestamp_tolerance_s
            or not (0 <= d.x_min < d.x_max <= camera.width and 0 <= d.y_min < d.y_max <= camera.height)
            for d in detections)):
        raise ValueError('Detection frame, timestamp, or image-coordinate mismatch')
    from_carla_pose(rgb.transform)
    if lidar is not None:
        from_carla_pose(lidar.transform)
        if (lidar.frame != rgb.frame or not isfinite(lidar.timestamp)
                or abs(lidar.timestamp-rgb.timestamp) > config.timestamp_tolerance_s):
            raise ValueError('Cross-frame LiDAR fusion is prohibited')
    start = perf_counter()
    projection = project(lidar.data, camera_from_lidar, camera, config.minimum_depth_m) if lidar is not None else None
    projected = perf_counter()
    records = associate(detections, lidar, projection, ego_from_lidar, config, calibration_id, audit=audit)
    if timing is not None:
        timing.update(projection_ms=1000*(projected-start), association_ms=1000*(perf_counter()-projected))
    return records, projection


def associate(detections: list[Detection], lidar: Measurement | None, projection: Projection | None,
              ego_from_lidar: np.ndarray, config: FusionConfig, calibration_id: str,
              *, audit: dict | None = None) -> list[FusedObject]:
    """Select foreground and estimate ego coordinates using a precomputed projection."""
    result = []
    occupied: set[int] = set()
    for detection in sorted(detections, key=lambda d: (-d.confidence, d.detection_id)):
        diagnostic = dict(full_box=0, inset_box=0, after_ownership=0, after_height=0,
                          band_support=0, quality_rejections=0, selected=0)
        selected: tuple[int, ...] = ()
        count = 0
        point = uncertainty = spread = optical_depth = lidar_range = mean = median = None
        reason = 'missing_lidar' if lidar is None else 'insufficient_foreground'
        if projection is not None and lidar is not None:
            slots = np.flatnonzero(in_box(projection.pixels, detection.box, config.inset_fraction))
            if audit is not None:
                diagnostic['full_box'] = int(np.count_nonzero(in_box(projection.pixels, detection.box, 0)))
                diagnostic['inset_box'] = len(slots)
            slots = np.array([i for i in slots if int(projection.indices[i]) not in occupied], dtype=int)
            if len(slots):
                points = apply(ego_from_lidar, lidar.data[projection.indices[slots], :3])
                # Unclipped estimators are meaningful baselines on the same in-box returns.
                count = len(slots)
                mean, median = float(np.mean(points[:, 0])), float(np.median(points[:, 0]))
                keep = np.flatnonzero((points[:, 2] >= .16) & (points[:, 2] < (3.5 if detection.class_name != 'person' else 2.6)))
                if audit is not None:
                    diagnostic.update(after_ownership=len(slots), after_height=len(keep))
                cluster = keep[foreground(projection.depth[slots[keep]], config, diagnostic if audit is not None else None)]
                if len(cluster):
                    indices = projection.indices[slots[cluster]]
                    selected = tuple(map(int, indices))
                    occupied.update(selected)
                    point, uncertainty, spread = characterize(points[cluster], config.minimum_uncertainty_m)
                    optical_depth = float(np.median(projection.depth[slots[cluster]]))
                    lidar_range = float(np.median(np.linalg.norm(lidar.data[indices, :3], axis=1)))
                    reason = ''
        if audit is not None:
            diagnostic['selected'] = len(selected)
            audit[detection.detection_id] = diagnostic
        result.append(FusedObject(detection.frame, detection.timestamp, detection.detection_id, detection.class_name,
                                  detection.confidence, detection.box, count, selected, optical_depth, lidar_range,
                                  point, uncertainty, spread, mean, median, reason, calibration_id))
    return result

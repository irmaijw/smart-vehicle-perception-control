# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Independent projected actor candidates and verified instance-mask association."""

from dataclasses import dataclass

import numpy as np

from src.calibration.intrinsics import Intrinsics
from src.calibration.projection import pinhole
from src.calibration.transforms import OPTICAL_FROM_CARLA, apply, from_carla_pose, inverse
from .detection_types import Box
from .evaluation import Annotation, iou

# CARLA bounding box vertices returned by get_world_vertices follow this cube edge order.
EDGES = tuple((i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if i < (i ^ bit))


@dataclass(frozen=True)
class Candidate:
    actor_id: int
    class_name: str
    box: Box
    distance_m: float
    truncated: bool
    semantic_tags: frozenset[int]


def project_actor(actor_id: int, class_name: str, vertices: np.ndarray, camera_pose: dict,
                  camera: Intrinsics, tags: frozenset[int]) -> Candidate | None:
    """Near-plane clip projected cuboid edges and clip the resulting image box."""
    points = apply(inverse(from_carla_pose(camera_pose)), vertices) @ OPTICAL_FROM_CARLA.T
    z = points[:, 2]
    keep = z >= .1
    if not keep.any():
        return None
    visible = list(points[keep])
    for i, j in EDGES:
        if keep[i] != keep[j]:
            visible.append(points[i] + (.1-z[i])/(z[j]-z[i])*(points[j]-points[i]))
    pixels = pinhole(np.asarray(visible), camera)
    mins, maxs = pixels.min(axis=0), pixels.max(axis=0)
    x1, y1 = np.maximum(0, mins)
    x2, y2 = np.minimum([camera.width, camera.height], maxs)
    if x2 <= x1 or y2 <= y1:
        return None
    return Candidate(actor_id, class_name, (x1, y1, x2, y2), float(np.linalg.norm(points.mean(axis=0))),
                     bool(np.any(mins < 0) or np.any(maxs > [camera.width, camera.height])), tags)


def masks_from_bgra(raw: bytes, width: int, height: int) -> np.ndarray:
    """Copy encoded semantic + instance channels while CARLA owns the callback sample."""
    data = np.frombuffer(raw, np.uint8).reshape(height, width, 4)
    return (data[..., 2].astype(np.uint32) << 16) | (data[..., 1].astype(np.uint32) << 8) | data[..., 0]


def annotate(frame: int, candidates: list[Candidate], mask: np.ndarray) -> list[Annotation]:
    """Use semantic-consistent instance clusters with exclusive geometric association."""
    tags = set().union(*(candidate.semantic_tags for candidate in candidates))
    positions = np.flatnonzero(np.isin(mask >> 16, list(tags)))
    values = mask.ravel()[positions]
    order = np.argsort(values, kind='stable')
    positions, values = positions[order], values[order]
    breaks = np.flatnonzero(np.diff(values)) + 1
    groups = {}
    for indices in np.split(np.arange(len(values)), breaks):
        if len(indices) < 12:
            continue
        yy, xx = np.divmod(positions[indices], mask.shape[1])
        groups[int(values[indices[0]])] = (int(xx.min()), int(yy.min()), int(xx.max())+1, int(yy.max())+1)
    possible = []
    for candidate in candidates:
        ranked = sorted(
            ((iou(candidate.box, box), key) for key, box in groups.items() if key >> 16 in candidate.semantic_tags),
            reverse=True,
        )
        ranked = [(overlap, key) for overlap, key in ranked if overlap >= .10]
        if ranked and (len(ranked) == 1 or ranked[0][0] - ranked[1][0] >= .08):
            possible.append((ranked[0][0], ranked[0][1], candidate.actor_id))
    assigned = {}
    used = set()
    for _, key, actor_id in sorted(possible, reverse=True):
        if key not in used:
            assigned[actor_id] = groups[key]
            used.add(key)
    labels = []
    for candidate in candidates:
        box = assigned.get(candidate.actor_id)
        reason = ''
        if box is None:
            reason = 'unmatched_or_occluded'
            box = candidate.box
        elif box[2]-box[0] < 12 or box[3]-box[1] < 12:
            reason = 'small_visible_instance'
        labels.append(Annotation(frame, candidate.actor_id, candidate.class_name, box,
                                 candidate.distance_m, bool(reason), reason))
    return labels

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Synthetic actor projection and independently encoded instance masks."""

import itertools

import numpy as np

from src.calibration.intrinsics import Intrinsics
from src.perception.ground_truth import Candidate, annotate, masks_from_bgra, project_actor


def test_independent_projection_and_behind_camera():
    camera = Intrinsics(100, 100, 90)
    pose = dict.fromkeys(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), 0)
    vertices = np.asarray(list(itertools.product((9, 11), (-1, 1), (-1, 1))))
    label = project_actor(4, 'car', vertices, pose, camera, frozenset({7}))
    assert label.distance_m == 10 and not label.truncated
    np.testing.assert_allclose(label.box, (50-50/9, 50-50/9, 50+50/9, 50+50/9))
    assert project_actor(4, 'car', vertices - [20, 0, 0], pose, camera, frozenset({7})) is None


def test_instance_consistency_and_visibility():
    pixels = np.zeros((60, 60, 4), dtype=np.uint8)
    pixels[8:28, 9:30] = [5, 10, 14, 255]
    pixels[40:43, 40:44] = [8, 10, 14, 255]
    mask = masks_from_bgra(pixels.tobytes(), 60, 60)
    assert mask[10, 10] == (14<<16) | (10<<8) | 5
    candidates = [Candidate(1, 'car', (5, 5, 33, 31), 8, False, frozenset({14})),
                  Candidate(2, 'car', (39, 39, 45, 45), 20, False, frozenset({14})),
                  Candidate(3, 'person', (5, 5, 33, 31), 15, False, frozenset({12}))]
    labels = annotate(12, candidates, mask)
    assert labels[0].box == (9, 8, 30, 28) and not labels[0].ignored
    assert labels[1].reason == 'small_visible_instance' and labels[2].reason == 'unmatched_or_occluded'
    assert all(row.frame == 12 for row in labels)

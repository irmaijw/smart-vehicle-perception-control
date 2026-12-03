# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Deterministic one-to-one assignment and ignored-region rules."""

import pytest

from src.perception.detection_types import Detection
from src.perception.evaluation import Annotation, evaluate, iou, match, scores


def predicted(index=0, name='car', confidence=.9, box=(0, 0, 10, 10), frame=23):
    return Detection(frame, .3, index, 2, name, confidence, *box, 'cuda:0', 1)


def test_iou():
    assert iou((0, 0, 4, 4), (2, 0, 6, 4)) == pytest.approx(1/3)
    assert iou((0, 0, 0, 0), (0, 0, 0, 0)) == 0


def test_duplicate_class_frame_and_threshold():
    labels = [Annotation(23, 4, 'car', (0, 0, 10, 10), 10)]
    predictions = [predicted(1, confidence=.4), predicted(), predicted(2, 'person'), predicted(3, confidence=.05),
                   predicted(4, frame=24)]
    good, false, missed, ignored = match(predictions, labels, .25, .5)
    assert [p.detection_id for p, _ in good] == [0] and len(false) == 3 and not missed and not ignored
    assert match(predictions[::-1], labels, .25, .5) == (good, false, missed, ignored)


def test_ignored_and_empty_cases():
    ignore = Annotation(23, 3, 'car', (0, 0, 10, 10), 10, True)
    usable = Annotation(23, 4, 'car', (0, 0, 10, 10), 10)
    assert evaluate([([predicted()], [ignore])], .25, .5)['ignored_predictions'] == 1
    assert evaluate([([predicted(), predicted(1)], [usable, ignore])], .25, .5)['fp'] == 1
    assert evaluate([([], [usable])], .25, .5)['recall'] == 0
    assert evaluate([([predicted()], [])], .25, .5)['f1'] is None
    assert scores(2, 1, 2) == dict(tp=2, fp=1, fn=2, support=4, precision=2/3, recall=.5, f1=4/7)

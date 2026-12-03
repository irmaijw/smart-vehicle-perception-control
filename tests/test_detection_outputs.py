# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Pure detection-output and mocked detector boundary tests."""

from types import SimpleNamespace

import numpy as np
import pytest

from src.perception.detection_types import class_ids, parse_rows
from src.perception.detector import Detector

NAMES = {4: 'car', 17: 'person', 8: 'other'}


def test_frame_box_and_metadata():
    rows = np.array([[-3, 1, 400, 550, .5, 4], [0, 0, 2, 4, .9, 17]])
    detections, rejected = parse_rows(rows, 42, 6.5, 100, 80, NAMES, (4, 17), 'cuda:0', 3)
    assert not rejected and detections[0].box == (0, 1, 100, 80)
    assert [d.detection_id for d in detections] == [0, 1]
    assert all(d.frame == 42 and d.timestamp == 6.5 and d.inference_ms == 3 for d in detections)
    assert class_ids(NAMES, ['person', 'car']) == (17, 4)
    with pytest.raises(ValueError):
        class_ids(NAMES, ['bicycle'])


def test_empty_and_invalid_detections():
    assert parse_rows(np.empty((0, 6)), 1, .1, 10, 10, NAMES, (4,), 'cuda:0', 1) == ([], 0)
    rows = np.array([[0, 0, 3, 4, np.nan, 4], [4, 0, 3, 4, .6, 4],
                     [0, 0, 3, 4, 2, 4], [0, 0, 3, 4, .6, 4.5], [0, 0, 3, 4, .6, 8]])
    assert parse_rows(rows, 1, .1, 10, 10, NAMES, (4,), 'cuda:0', 1) == ([], 5)


def test_original_resolution_and_detector_input_separation():
    class Row:
        device = SimpleNamespace(type='cuda')

        def cpu(self):
            return self

        def numpy(self):
            return np.array([[1, 2, 60, 20, .9, 4]])

    def predict(image, **kwargs):
        assert image.shape == (25, 100, 3)
        assert image[0, 0].tolist() == [3, 2, 1]
        assert kwargs['imgsz'] == 640 and 'labels' not in kwargs
        return [SimpleNamespace(orig_shape=(25, 100), boxes=SimpleNamespace(data=Row()),
                                speed={'preprocess': 1., 'inference': 4., 'postprocess': 1.})]

    from contextlib import nullcontext
    detector = object.__new__(Detector)
    detector.config = SimpleNamespace(image_size=640, batch_size=1, confidence=.25, nms_iou=.45,
                                      device='cuda:0', precision='fp32')
    detector.names, detector.ids = NAMES, (4,)
    detector.model = SimpleNamespace(predict=predict)
    detector.torch = SimpleNamespace(inference_mode=nullcontext, cuda=SimpleNamespace(synchronize=lambda _: None))
    result, _ = detector.infer(np.full((25, 100, 3), [1, 2, 3], dtype=np.uint8), 22, .2)
    assert result[0].box == (1, 2, 60, 20) and result[0].frame == 22

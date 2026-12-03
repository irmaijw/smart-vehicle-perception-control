# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Phase 4 inference settings and rejected values."""

from dataclasses import replace
from pathlib import Path

import pytest

from src.perception.config import Config

CONFIG = Path(__file__).resolve().parents[1] / 'configs/perception.yaml'


def test_valid_config():
    config = Config.load(CONFIG)
    assert config.device == 'cuda:0' and config.image_size == 640 and config.confidence == .25


@pytest.mark.parametrize('field,value', [
    ('device', 'cpu'), ('model_path', '../other.pt'), ('precision', 'int8'), ('image_size', 641),
    ('batch_size', 2), ('confidence', float('nan')), ('nms_iou', 1.5), ('thresholds', [.1, .5]),
    ('classes', ['car', 'car']), ('evaluation_iou', 0), ('max_recording_mib', 501),
])
def test_rejects_invalid_config(field, value):
    with pytest.raises(ValueError):
        replace(Config.load(CONFIG), **{field: value})

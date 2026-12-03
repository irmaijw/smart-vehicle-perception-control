# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Validated perception experiment settings."""

import re
from dataclasses import dataclass, fields
from pathlib import Path

import yaml

from src.simulation.config import finite_number

ROAD_USERS = ('person', 'bicycle', 'car', 'motorcycle', 'bus', 'truck')


@dataclass(frozen=True)
class Config:
    model_path: str
    device: str
    image_size: int
    batch_size: int
    confidence: float
    nms_iou: float
    precision: str
    classes: list[str]
    thresholds: list[float]
    evaluation_iou: float
    nominal_f1: float
    evaluation_frames_per_scenario: int
    live_frames: int
    max_recording_mib: int
    seed: int

    def __post_init__(self):
        path = Path(self.model_path)
        if path.anchor or '..' in path.parts or path.suffix != '.pt':
            raise ValueError('model_path must be a project-relative .pt path')
        if not isinstance(self.device, str) or not re.fullmatch(r'cuda:[0-9]+', self.device):
            raise ValueError('Expected explicit CUDA device')
        if self.precision not in ('fp32', 'fp16'):
            raise ValueError('Expected fp32 or fp16 precision')
        if type(self.image_size) is not int or not 128 <= self.image_size <= 1280 or self.image_size % 32:
            raise ValueError('image_size must be a multiple of 32 between 128 and 1280')
        if type(self.batch_size) is not int or self.batch_size != 1:
            raise ValueError('Frame pipeline requires batch size 1')
        if not isinstance(self.classes, list) or not self.classes or any(x not in ROAD_USERS for x in self.classes) or len(set(self.classes)) != len(self.classes):
            raise ValueError('Expected unique road-user class names')
        if not isinstance(self.thresholds, list) or not all(finite_number(x) and 0 < x <= 1 for x in self.thresholds):
            raise ValueError('Invalid threshold sweep')
        if self.thresholds != sorted(set(self.thresholds)) or self.confidence not in self.thresholds:
            raise ValueError('Threshold sweep must be ascending and include the nominal confidence')
        for value in (self.confidence, self.nms_iou, self.evaluation_iou, self.nominal_f1):
            if not finite_number(value) or not 0 < value <= 1:
                raise ValueError('Confidence, IoU and F1 settings must be in (0, 1]')
        for field, low, high in (('evaluation_frames_per_scenario', 1, 40), ('live_frames', 1, 300),
                                 ('max_recording_mib', 1, 500), ('seed', 0, 2**31-1)):
            value = getattr(self, field)
            if type(value) is not int or not low <= value <= high:
                raise ValueError(f'Invalid {field}')

    @classmethod
    def load(cls, path: Path) -> 'Config':
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
        if not isinstance(data, dict) or set(data) != {field.name for field in fields(cls)}:
            raise ValueError('Unexpected perception configuration fields')
        return cls(**data)

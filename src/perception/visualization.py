# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Annotation and prediction views with deliberately separate visual encodings."""

from pathlib import Path

import cv2
import numpy as np

from .evaluation import Annotation, Detection
from .preprocessing import detector_image


def draw(rgb: np.ndarray, predictions: list[Detection], annotations: list[Annotation], title: str) -> np.ndarray:
    canvas = detector_image(rgb)
    for batch, color in ((annotations, (65, 225, 95)), (predictions, (40, 165, 255))):
        for item in batch:
            x1, y1, x2, y2 = map(round, item.box)
            label = (f'GT {item.class_name}' + (' ignore' if item.ignored else '') if isinstance(item, Annotation)
                     else f'YOLO {item.class_name} {item.confidence:.2f}')
            cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 1)
            width, height = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .44, 1)[0]
            y = min(canvas.shape[0]-4, y2+height+4) if isinstance(item, Annotation) else max(height+3, y1-3)
            cv2.rectangle(canvas, (x1, y-height-2), (x1+width+3, y+2), (15, 15, 15), -1)
            cv2.putText(canvas, label, (x1+1, y), cv2.FONT_HERSHEY_SIMPLEX, .44, color, 1, cv2.LINE_AA)
    canvas = cv2.copyMakeBorder(canvas, 30, 0, 0, 0, cv2.BORDER_CONSTANT, value=(23, 23, 23))
    cv2.putText(canvas, title, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, .52, (240, 240, 240), 1, cv2.LINE_AA)
    return canvas


def save(path: Path, pixels: np.ndarray) -> None:
    if not cv2.imwrite(str(path), pixels):
        raise OSError(f'Could not save {path}')

# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""CUDA-only YOLO11 inference with synchronized wall-clock measurement."""

import os
from pathlib import Path
from time import perf_counter

import numpy as np

from .config import Config
from .detection_types import class_ids, parse_rows
from .preprocessing import detector_image

WEIGHT_URL = 'https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt'


class Detector:
    def __init__(self, config: Config, root: Path):
        path = (root / config.model_path).resolve(strict=True)
        if not path.is_relative_to(root):
            raise ValueError('Model path resolves outside project')
        settings = root / '.cache' / 'ultralytics'
        settings.mkdir(parents=True, exist_ok=True)
        os.environ['YOLO_CONFIG_DIR'] = str(settings)
        import torch
        from ultralytics import YOLO

        if not torch.cuda.is_available() or torch.cuda.device_count() <= int(config.device.split(':')[-1]):
            raise RuntimeError('Configured CUDA device is unavailable')
        start = perf_counter()
        self.model = YOLO(str(path), task='detect')
        self.model.to(config.device)
        self.names = {int(key): value for key, value in self.model.names.items()}
        self.ids = class_ids(self.names, config.classes)
        self.config = config
        self.torch = torch
        self.model_path = path
        self.torch.cuda.synchronize(config.device)
        self.initialization_ms = 1000 * (perf_counter() - start)

    def infer(self, rgb: np.ndarray, frame: int, timestamp: float, confidence: float | None = None):
        config = self.config
        start = perf_counter()
        bgr = detector_image(rgb)
        conversion_ms = 1000 * (perf_counter() - start)
        precision_options = {'quantize': 16} if config.precision == 'fp16' else {}
        with self.torch.inference_mode():
            output, = self.model.predict(
                bgr, imgsz=config.image_size, batch=config.batch_size, rect=False,
                conf=config.confidence if confidence is None else confidence, iou=config.nms_iou,
                classes=list(self.ids), device=config.device, verbose=False, save=False,
                **precision_options,
            )
            self.torch.cuda.synchronize(config.device)
        if tuple(output.orig_shape) != rgb.shape[:2]:
            raise RuntimeError('YOLO returned mismatched original image dimensions')
        if output.boxes.data.device.type != 'cuda':
            raise RuntimeError('YOLO result tensor is not on CUDA')
        boxes = output.boxes.data.cpu().numpy()
        speed = output.speed
        detections, rejected = parse_rows(boxes, frame, timestamp, rgb.shape[1], rgb.shape[0],
                                          self.names, self.ids, config.device, speed['inference'])
        timing = dict(frame=frame, timestamp=timestamp, conversion_ms=conversion_ms,
                      preprocess_ms=conversion_ms + speed['preprocess'], inference_ms=speed['inference'],
                      postprocess_ms=speed['postprocess'], elapsed_ms=1000*(perf_counter()-start),
                      detections=len(detections), invalid_outputs=rejected)
        return detections, timing

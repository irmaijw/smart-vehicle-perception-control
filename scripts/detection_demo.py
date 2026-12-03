# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Run GPU preflight and offline YOLO inference on the accepted Phase 2 frames."""

import json
import platform
import subprocess
import sys
from collections import Counter
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_csv, save_json, successful_recording
from scripts.sensor_smoke_test import ResourceGuard
from src.perception.config import Config
from src.perception.detector import Detector, WEIGHT_URL
from src.perception.visualization import draw, save
from src.sensors.replay import Replay


def require_env() -> None:
    if Path.cwd() != ROOT or Path(sys.prefix).name != 'smart_vehicle' or not (Path(sys.prefix) / 'conda-meta').is_dir():
        raise RuntimeError('Run from the project root with Conda smart_vehicle')


def quantiles(values: list) -> dict:
    if not values:
        return dict(mean=None, median=None, p95=None)
    return dict(mean=float(np.mean(values)), median=float(np.median(values)), p95=float(np.percentile(values, 95)))


def preflight(config: Config) -> dict:
    import os
    from importlib.metadata import version
    import carla  # noqa: F401
    import matplotlib  # noqa: F401
    import pandas  # noqa: F401
    import pytest  # noqa: F401
    import scipy  # noqa: F401
    import torch
    import torchvision
    import yaml  # noqa: F401
    os.environ['YOLO_CONFIG_DIR'] = str(ROOT / '.cache/ultralytics')
    import ultralytics  # noqa: F401

    packages = {name: version(name) for name in (
        'torch', 'torchvision', 'ultralytics', 'carla', 'numpy', 'opencv-python', 'scipy',
        'pandas', 'matplotlib', 'PyYAML', 'pytest',
    )}
    device = config.device
    if not torch.cuda.is_available() or torch.version.cuda != '12.8':
        raise RuntimeError('Expected available CUDA with a 12.8 PyTorch build')
    if not packages['torch'].startswith('2.7.1+') or not packages['torchvision'].startswith('0.22.1+'):
        raise RuntimeError('Unexpected PyTorch or torchvision version')
    value = (torch.arange(8, device=device)**2).sum().item()
    nms = torchvision.ops.nms(torch.tensor([[0., 0., 4., 4.], [0., 0., 4., 4.]], device=device),
                             torch.tensor([.9, .5], device=device), .5).tolist()
    torch.cuda.synchronize(device)
    if value != 140 or nms != [0]:
        raise RuntimeError('Unexpected GPU tensor or torchvision NMS result')
    pip = subprocess.run([sys.executable, '-B', '-m', 'pip', '--disable-pip-version-check', 'check'],
                         check=True, capture_output=True, text=True)
    return dict(env=Path(sys.prefix).name, python=platform.python_version(), dtype_bits=8*np.dtype(np.intp).itemsize,
                packages=packages, cuda_build=torch.version.cuda, cuda_available=True, tensor_sum=value,
                torchvision_cuda_nms=nms, gpu=torch.cuda.get_device_name(device),
                capability=torch.cuda.get_device_capability(device), pip_check=pip.stdout.strip(),
                color_conversion=cv2.cvtColor(np.array([[[10, 20, 30]]], np.uint8), cv2.COLOR_RGB2BGR).tolist())


def run_offline(config: Config, evidence: dict) -> None:
    resource_rows = evidence['resources'] = []
    guard = ResourceGuard(resource_rows)
    guard.check('offline', 'before_cuda', True)
    evidence['preflight'] = preflight(config)
    guard.check('offline', 'after_cuda', True)
    detector = Detector(config, ROOT)
    path = detector.model_path
    checkpoint = detector.model.ckpt
    evidence['model'] = dict(source=WEIGHT_URL, release='v8.3.0', bytes=path.stat().st_size,
                             sha256=sha256(path.read_bytes()).hexdigest(), path=config.model_path,
                             checkpoint_version=checkpoint.get('version'), architecture=detector.model.model.yaml.get('yaml_file'),
                             class_mapping={name: detector.names[name] for name in detector.ids},
                             initialization_ms=detector.initialization_ms)
    guard.check('offline', 'after_model_load', True)
    source = successful_recording()
    evidence['dataset'] = str(source)
    replay = Replay(source)
    rows, detections = [], []
    start = perf_counter()
    for packet in replay.packets():
        if not packet.valid:
            raise ValueError(f'Invalid accepted replay frame {packet.frame}')
        rgb = packet.measurements['rgb']
        if not rows:
            evidence['warmup'] = [detector.infer(rgb.data, rgb.frame, rgb.timestamp)[1] for _ in range(6)]
            guard.check('offline', 'after_single_image', True)
        result, timing = detector.infer(rgb.data, rgb.frame, rgb.timestamp)
        if len(rows) == 49:
            save(OUTPUT / 'phase_4_detection_examples.png',
                 draw(rgb.data, result, [], f'Phase 2 replay | frame {rgb.frame} | {len(result)} detections'))
        rows.append(timing)
        detections.extend(result)
        guard.check('offline', 'inference')
    guard.check('offline', 'after_inference', True)
    if replay.errors or len(rows) != 100 or any(row['invalid_outputs'] for row in rows):
        raise RuntimeError('Failed offline frame coverage or output sanitation')
    fields = ['frame', 'timestamp', 'detection_id', 'class_id', 'class_name', 'confidence',
              'x_min', 'y_min', 'x_max', 'y_max', 'device', 'inference_ms']
    if detections:
        save_csv(OUTPUT / 'phase_4_offline_detections.csv', [asdict(row) for row in detections])
    else:
        (OUTPUT / 'phase_4_offline_detections.csv').write_text(','.join(fields)+'\n', encoding='utf-8')
    save_csv(OUTPUT / 'phase_4_offline_frame_timings.csv', rows)
    evidence['offline'] = dict(frames=len(rows), frames_with_detections=sum(row['detections'] > 0 for row in rows),
                               frames_without_detections=sum(row['detections'] == 0 for row in rows),
                               counts_by_class=dict(Counter(row.class_name for row in detections)),
                               confidence=quantiles([row.confidence for row in detections]),
                               latency_ms={key: quantiles([row[key] for row in rows]) for key in (
                                   'preprocess_ms', 'inference_ms', 'postprocess_ms', 'elapsed_ms')},
                               total_wall_s=perf_counter()-start)


def main() -> int:
    require_env()
    evidence = {'status': 'FAIL'}
    try:
        run_offline(Config.load(ROOT / 'configs/perception.yaml'), evidence)
        evidence['status'] = 'PASS'
    except Exception as exc:
        evidence['error'] = f'{type(exc).__name__}: {exc}'
        import traceback
        traceback.print_exc()
    save_json(OUTPUT / 'phase_4_offline_evidence.json', evidence)
    print(json.dumps({k: evidence[k] for k in ('status', 'error', 'offline') if k in evidence}, indent=2))
    return int(evidence['status'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())

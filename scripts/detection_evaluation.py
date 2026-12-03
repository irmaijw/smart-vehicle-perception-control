# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Run RGB-only inference on independently captured Town01 evaluation annotations."""

import csv
import json
import os
from collections import Counter
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from scripts.calibration_demo import ROOT, OUTPUT, save_csv, save_json
from scripts.detection_demo import require_env, quantiles
from scripts.sensor_smoke_test import ResourceGuard
from src.perception.config import Config
from src.perception.detector import Detector
from src.perception.evaluation import Annotation, evaluate, iou, match
from src.perception.visualization import draw, save


def load_rgb(root: Path, entry: dict) -> np.ndarray:
    path = (root / entry['image']).resolve(strict=True)
    if not path.is_relative_to(root):
        raise ValueError('RGB path escapes recording')
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (entry['height'], entry['width']):
        raise ValueError(f'Invalid image for frame {entry["frame"]}')
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


def failures(predictions, labels, confidence, overlap) -> set[str]:
    good, false, missed, _ = match(predictions, labels, confidence, overlap)
    categories = {f'missed_{row.class_name}' for row in missed}
    if any(row.distance_m >= 20 for row in missed):
        categories.add('distant_miss')
    for prediction in false:
        categories.add('false_positive')
        if any(iou(prediction.box, label.box) >= overlap and label.class_name != prediction.class_name
               for label in labels if not label.ignored):
            categories.add('wrong_class')
        if any(iou(prediction.box, label.box) >= overlap and label.class_name == prediction.class_name
               for _, label in good):
            categories.add('duplicate')
        if any(.1 <= iou(prediction.box, label.box) < overlap and label.class_name == prediction.class_name
               for label in missed):
            categories.add('localization')
    return categories


def make_plots(sweep: list[dict], class_rows: list[dict], distances: list[dict]) -> None:
    os.environ['MPLCONFIGDIR'] = str(ROOT / '.cache/matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    nominal = [row for row in sweep if row['subset'] == 'nominal']

    fig, ax = plt.subplots(figsize=(7, 4.5), layout='constrained')
    ax.plot([r['recall'] for r in nominal], [r['precision'] for r in nominal], 'o-')
    for r in nominal:
        if r['recall'] is not None and r['precision'] is not None:
            ax.annotate(f'{r["confidence"]:.2f}', (r['recall'], r['precision']), xytext=(5, -12), textcoords='offset points')
    ax.set(title='Town01 nominal precision–recall | confidence sweep', xlabel='Recall', ylabel='Precision',
           xlim=(0, 1.07), ylim=(0, 1.07))
    ax.grid(alpha=.3)
    fig.savefig(OUTPUT / 'phase_4_precision_recall.png', dpi=140)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(13, 4), layout='constrained')
    for metric in ('precision', 'recall', 'f1'):
        axes[0].plot([r['confidence'] for r in nominal], [r[metric] for r in nominal], 'o-', label=metric)
    axes[0].set(title='Nominal confidence sweep', xlabel='Confidence threshold', ylabel='Score', ylim=(0, 1.07))
    axes[0].legend()
    classes = [row for row in class_rows if row['subset'] == 'nominal' and row['support']]
    axes[1].bar([r['class_name'] for r in classes], [r['f1'] for r in classes])
    axes[1].set(title='Supported nominal classes', ylabel='F1 at confidence 0.25', ylim=(0, 1.07))
    visible = [row for row in distances if row['support']]
    axes[2].bar([r['distance_bin'] for r in visible], [r['recall'] for r in visible])
    axes[2].set(title='Nominal recall by actor distance', xlabel='Distance (m)', ylabel='Recall', ylim=(0, 1.07))
    for ax in axes:
        ax.grid(axis='y', alpha=.25)
    fig.savefig(OUTPUT / 'phase_4_confidence_analysis.png', dpi=140)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 4.2), layout='constrained')
    for kind, filename in (('Offline', 'offline_frame_timings'), ('Live', 'live_performance')):
        path = OUTPUT / f'phase_4_{filename}.csv'
        if path.is_file():
            with path.open(encoding='utf-8', newline='') as stream:
                latency = [float(r['inference_ms']) for r in csv.DictReader(stream) if r.get('inference_ms')]
            ax.hist(latency, bins=20, alpha=.55, label=kind)
    ax.set(title='Steady-state synchronized GPU inference', xlabel='Inference latency (ms)', ylabel='Frame count')
    ax.legend()
    fig.savefig(OUTPUT / 'phase_4_latency_distribution.png', dpi=140)
    plt.close(fig)


def run(config: Config, report: dict) -> None:
    capture = json.loads((OUTPUT / 'phase_4_capture_evidence.json').read_text(encoding='utf-8'))
    if capture['status'] != 'PASS':
        raise RuntimeError('Capture did not pass its acquisition checks')
    root = Path(capture['recording']).resolve(strict=True)
    if not root.is_relative_to(Path(r'C:\Simulators\smart_vehicle_data\phase_4')):
        raise ValueError('Invalid capture directory')
    report['dataset'] = str(root)
    report['resources'] = []
    guard = ResourceGuard(report['resources'])
    guard.check('evaluation', 'before_model', True)
    detector = Detector(config, ROOT)
    samples = []
    predictions_csv = []
    seen = set()
    with (root / 'annotations.jsonl').open(encoding='utf-8') as stream:
        for line in stream:
            entry = json.loads(line)
            frame = entry['frame']
            if frame in seen:
                raise ValueError('Duplicate evaluation frame')
            seen.add(frame)
            rgb = load_rgb(root, entry)
            if not samples:
                for _ in range(6):
                    detector.infer(rgb, frame, entry['timestamp'], min(config.thresholds))
            predictions, latency = detector.infer(rgb, frame, entry['timestamp'], min(config.thresholds))
            if latency['invalid_outputs'] or any(row.frame != frame for row in predictions):
                raise RuntimeError('Invalid or mismatched predictions')
            truth = [Annotation(**label) for label in entry['labels']]
            if any(label.frame != frame for label in truth):
                raise RuntimeError('Annotation/frame mismatch')
            entry.pop('labels')
            samples.append((entry, predictions, truth, latency))
            predictions_csv.extend(dict(scenario=entry['scenario'], **asdict(row)) for row in predictions)
            guard.check('evaluation', 'inference')
    guard.check('evaluation', 'after_inference', True)
    if len(samples) != config.evaluation_frames_per_scenario * len(capture['stages']):
        raise RuntimeError('Missing controlled evaluation frames')

    def subset(name: str) -> list:
        return [(p, a) for e, p, a, _ in samples if name == 'all' or e['subset'] == name or e['scenario'] == name]

    scenarios = list(dict.fromkeys(e['scenario'] for e, *_ in samples))
    subsets = ('nominal', 'stress', 'negative', 'all')
    main_rows = [dict(group=name, frames=len(subset(name)), **evaluate(subset(name), config.confidence, config.evaluation_iou))
                 for name in (*subsets, *scenarios)]
    class_rows = [dict(subset=name, class_name=cls, **evaluate(
        [([p for p in pred if p.class_name == cls], [a for a in labels if a.class_name == cls])
         for pred, labels in subset(name)], config.confidence, config.evaluation_iou))
        for name in ('nominal', 'all') for cls in config.classes]
    sweep = [dict(subset=name, confidence=threshold, **evaluate(subset(name), threshold, config.evaluation_iou))
             for name in subsets for threshold in config.thresholds]
    distance_truth = []
    for pred, truth in subset('nominal'):
        good, _, missed, _ = match(pred, truth, config.confidence, config.evaluation_iou)
        distance_truth.extend((a.distance_m, True) for _, a in good)
        distance_truth.extend((a.distance_m, False) for a in missed)
    distances = []
    for low, high in ((0, 10), (10, 20), (20, 35), (35, float('inf'))):
        found = [correct for distance, correct in distance_truth if low <= distance < high]
        distances.append(dict(distance_bin=f'{low}–{high}', support=len(found), matched=sum(found),
                              recall=sum(found)/len(found) if found else None))
    report['counts'] = dict(frames=len(samples), annotated=dict(Counter(a.class_name for _, _, labels, _ in samples for a in labels if not a.ignored)),
                            ignored=dict(Counter(a.reason for _, _, labels, _ in samples for a in labels if a.ignored)),
                            predictions_at_sweep_floor=len(predictions_csv))
    report['metrics'] = main_rows
    report['class_metrics'] = class_rows
    report['thresholds'] = sweep
    report['distance'] = distances
    report['latency_ms'] = {name: quantiles([latency[name] for *_, latency in samples]) for name in (
        'preprocess_ms', 'inference_ms', 'postprocess_ms', 'elapsed_ms')}
    by_failure = Counter()
    examples = {}
    for entry, predictions, labels, _ in samples:
        for category in sorted(failures(predictions, labels, config.confidence, config.evaluation_iou)):
            by_failure[category] += 1
            examples.setdefault(category, (entry, predictions, labels))
    report['failure_frames'] = dict(by_failure)
    report['failure_example_frames'] = {category: value[0]['frame'] for category, value in examples.items()}
    example_panels = []
    for name in ('stationary', 'crossing', 'occlusion', 'fog'):
        entries = [record for record in samples if record[0]['scenario'] == name]
        entry, predictions, labels, _ = entries[len(entries)//2]
        example_panels.append(draw(load_rgb(root, entry), [p for p in predictions if p.confidence >= config.confidence],
                                   labels, f'{name} | frame {entry["frame"]} | GT green, YOLO orange'))
    save(OUTPUT / 'phase_4_ground_truth_comparison.png',
         np.vstack((np.hstack(example_panels[:2]), np.hstack(example_panels[2:]))))
    if examples:
        panels = [draw(load_rgb(root, entry), [p for p in predictions if p.confidence >= config.confidence], labels,
                       f'{name} | {entry["scenario"]} | frame {entry["frame"]}')
                  for name, (entry, predictions, labels) in list(examples.items())[:6]]
        if len(panels) % 2:
            panels.append(np.zeros_like(panels[0]))
        save(OUTPUT / 'phase_4_failure_examples.png', np.vstack([np.hstack(panels[i:i+2]) for i in range(0, len(panels), 2)]))
    save_csv(OUTPUT / 'phase_4_detection_metrics.csv', main_rows)
    save_csv(OUTPUT / 'phase_4_per_class_metrics.csv', class_rows)
    save_csv(OUTPUT / 'phase_4_confidence_analysis.csv', sweep)
    save_csv(OUTPUT / 'phase_4_distance_analysis.csv', distances)
    if predictions_csv:
        save_csv(OUTPUT / 'phase_4_evaluation_predictions.csv', predictions_csv)
    make_plots(sweep, class_rows, distances)
    nominal_support = {row['class_name'] for row in class_rows if row['subset'] == 'nominal' and row['support']}
    report['primary'] = main_rows[0]
    report['primary_gate'] = (nominal_support >= {'car', 'person'} and main_rows[0]['f1'] is not None
                              and main_rows[0]['f1'] >= config.nominal_f1)
    report['status'] = 'PASS' if report['primary_gate'] else 'FAIL'


def main() -> int:
    require_env()
    report = {'status': 'FAIL'}
    try:
        run(Config.load(ROOT / 'configs/perception.yaml'), report)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        report['error'] = f'{type(exc).__name__}: {exc}'
    save_json(OUTPUT / 'phase_4_evaluation_evidence.json', report)
    print(json.dumps({key: report[key] for key in ('status', 'counts', 'primary', 'error') if key in report}, indent=2))
    return int(report['status'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())

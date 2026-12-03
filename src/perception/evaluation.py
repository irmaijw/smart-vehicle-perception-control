# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Confidence-ranked, class-aware one-to-one matching within each frame."""

from dataclasses import dataclass

from .detection_types import Box, Detection


@dataclass(frozen=True)
class Annotation:
    frame: int
    actor_id: int
    class_name: str
    box: Box
    distance_m: float
    ignored: bool = False
    reason: str = ''


def iou(a: Box, b: Box) -> float:
    overlap = max(0., min(a[2], b[2]) - max(a[0], b[0])) * max(0., min(a[3], b[3]) - max(a[1], b[1]))
    area = lambda q: max(0., q[2]-q[0])*max(0., q[3]-q[1])
    union = area(a) + area(b) - overlap
    return overlap / union if union > 0 else 0.


def match(predictions: list[Detection], truth: list[Annotation], threshold: float,
          overlap: float) -> tuple[list[tuple[Detection, Annotation]], list[Detection], list[Annotation], int]:
    """Count duplicate detections as FP and suppress only against ignored labels."""
    active = {(a.frame, a.actor_id): a for a in truth if not a.ignored}
    ignored = [a for a in truth if a.ignored]
    tp, fp = [], []
    suppressed = 0
    for prediction in sorted(predictions, key=lambda p: (-p.confidence, p.frame, p.detection_id)):
        if prediction.confidence < threshold:
            continue
        same = lambda a: a.frame == prediction.frame and a.class_name == prediction.class_name
        candidates = [(iou(prediction.box, a.box), key) for key, a in active.items() if same(a)]
        best, key = max(candidates, default=(0., None))
        if key is not None and best >= overlap:
            tp.append((prediction, active.pop(key)))
        elif not any(same(label) and iou(prediction.box, label.box) >= overlap for _, label in tp) and any(
                same(a) and iou(a.box, prediction.box) >= overlap for a in ignored):
            suppressed += 1
        else:
            fp.append(prediction)
    return tp, fp, list(active.values()), suppressed


def scores(tp: int, fp: int, fn: int) -> dict:
    return dict(tp=tp, fp=fp, fn=fn, support=tp+fn,
                precision=tp/(tp+fp) if tp+fp else None,
                recall=tp/(tp+fn) if tp+fn else None,
                f1=2*tp/(2*tp+fp+fn) if tp+fn else None)


def evaluate(frames: list[tuple[list[Detection], list[Annotation]]], threshold: float, overlap: float) -> dict:
    tp = fp = fn = suppressed = 0
    for predictions, labels in frames:
        good, wrong, missed, ignored = match(predictions, labels, threshold, overlap)
        tp += len(good)
        fp += len(wrong)
        fn += len(missed)
        suppressed += ignored
    return dict(**scores(tp, fp, fn), ignored_predictions=suppressed,
                ignored_annotations=sum(a.ignored for _, labels in frames for a in labels))

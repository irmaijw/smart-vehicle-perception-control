# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Produce readable views from recorded projections and controlled experiments."""

import os
from pathlib import Path

import cv2
import numpy as np

from .projection import Projection


def save(path: Path, bgr: np.ndarray) -> None:
    if not cv2.imwrite(str(path), bgr):
        raise OSError(f'Could not write {path}')


def title(bgr: np.ndarray, label: str) -> np.ndarray:
    result = cv2.copyMakeBorder(bgr, 32, 0, 0, 0, cv2.BORDER_CONSTANT, value=(23, 23, 23))
    cv2.putText(result, label, (12, 22), cv2.FONT_HERSHEY_SIMPLEX, .55, (245, 245, 245), 1, cv2.LINE_AA)
    return result


def overlay(rgb: np.ndarray, result: Projection, label: str, limits: tuple) -> np.ndarray:
    """Draw nearest points last using a shared optical-depth TURBO scale."""
    canvas = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    low, high = limits
    normalize = lambda values: np.uint8(np.clip((values - low) / (high - low), 0, 1) * 255)
    if len(result.depth):
        colors = cv2.applyColorMap(normalize(result.depth).reshape(-1, 1), cv2.COLORMAP_TURBO)[:, 0]
        positions = np.floor(result.pixels).astype(int)
        for i in np.argsort(-result.depth):
            cv2.circle(canvas, tuple(positions[i]), 2, tuple(map(int, colors[i])), -1, cv2.LINE_AA)
    canvas = title(canvas, label)
    canvas = cv2.copyMakeBorder(canvas, 0, 32, 0, 0, cv2.BORDER_CONSTANT, value=(23, 23, 23))
    ramp = cv2.applyColorMap(np.arange(256, dtype=np.uint8).reshape(1, -1), cv2.COLORMAP_TURBO)
    canvas[-25:-11, 12:212] = cv2.resize(ramp, (200, 14))
    cv2.putText(canvas, f'Optical depth {low:g}–{high:g} m'.replace('–', '-'),
                (224, canvas.shape[0]-14), cv2.FONT_HERSHEY_SIMPLEX, .48, (245, 245, 245), 1, cv2.LINE_AA)
    return canvas


def top_view(points: np.ndarray, frame: int) -> np.ndarray:
    canvas = np.full((480, 640, 3), 25, dtype=np.uint8)
    for offset in range(-200, 201, 40):
        cv2.line(canvas, (320 + offset, 40), (320 + offset, 440), (65, 65, 65), 1)
        cv2.line(canvas, (120, 240 + offset), (520, 240 + offset), (65, 65, 65), 1)
    x, y = np.rint(320 + points[:, 1] * 4).astype(int), np.rint(240 - points[:, 0] * 4).astype(int)
    keep = (x >= 120) & (x <= 520) & (y >= 40) & (y <= 440)
    canvas[y[keep], x[keep]] = (220, 195, 50)
    cv2.circle(canvas, (320, 240), 3, (70, 125, 250), -1)
    return title(canvas, f'LiDAR frame {frame} | +X forward up, +Y right | 10 m grid')


def plots(output: Path, rotations: list[dict], translations: list[dict], estimates: list[dict]) -> None:
    os.environ.setdefault('MPLCONFIGDIR', str(output.parent / '.cache' / 'matplotlib'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    for name, rows, x_label in (('rotation', rotations, 'Signed angle error (°)'),
                                ('translation', translations, 'Signed translation error (m)')):
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.4), layout='constrained')
        axes[0].set(title='All comparable points', xlabel=x_label, ylabel='Pixel displacement RMSE (px)')
        axes[1].set(title='Depth sensitivity at maximum positive magnitude',
                    xlabel='Nominal optical depth (m)', ylabel='Pixel displacement RMSE (px)')
        for axis in dict.fromkeys(row['axis'] for row in rows):
            if axis == 'combined':
                continue
            series = [r for r in rows if r['axis'] == axis and r['depth_bin'] == 'all']
            axes[0].plot([r['magnitude'] for r in series], [r['rmse_px'] for r in series], 'o-', label=axis)
            bins = [r for r in rows if r['axis'] == axis and r['depth_bin'] != 'all'
                    and r['magnitude'] == max(v['magnitude'] for v in series) and r['comparable']]
            axes[1].plot([r['mean_depth_m'] for r in bins], [r['rmse_px'] for r in bins], 'o-', label=axis)
        for chart in axes:
            chart.grid(alpha=.25)
            chart.legend()
        fig.suptitle(f'Camera–LiDAR {name} sensitivity | recorded CARLA frames')
        fig.savefig(output / f'phase_3_{name}_sensitivity.png', dpi=145)
        plt.close(fig)

    fig, axis = plt.subplots(figsize=(10, 4.8), layout='constrained')
    conditions = list(dict.fromkeys(row['condition'] for row in estimates))
    for i, condition in enumerate(conditions):
        successful = [row for row in estimates if row['condition'] == condition and row['success']]
        axis.scatter([i - .13] * len(successful), [r['held_clean_rmse_px'] for r in successful],
                     color='tab:blue', label='Estimated' if i == 0 else None)
        axis.scatter([i + .13] * len(successful), [r['baseline_held_rmse_px'] for r in successful],
                     color='tab:orange', label='Misaligned baseline' if i == 0 else None)
    labels = {
        'noiseless': 'Noiseless', 'noise_0.5px': '0.5 px noise', 'noise_1px': '1 px noise',
        'noise_2px': '2 px noise', 'outliers_20pct': '20% outliers', 'stress_50pct': '50% outliers',
    }
    axis.set_xticks(range(len(conditions)), [labels.get(name, name) for name in conditions], rotation=12)
    axis.set(ylabel='Held-out clean reprojection RMSE (px)', title='Extrinsic estimation | controlled synthetic correspondences')
    axis.set_yscale('symlog', linthresh=.01)
    axis.set_ylim(bottom=0, top=60)
    axis.grid(axis='y', alpha=.25)
    axis.legend()
    fig.savefig(output / 'phase_3_estimation_comparison.png', dpi=145)
    plt.close(fig)

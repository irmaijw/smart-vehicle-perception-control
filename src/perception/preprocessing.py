# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Adapt Phase 2 RGB to the Ultralytics NumPy input contract."""

import cv2
import numpy as np


def detector_image(rgb: np.ndarray) -> np.ndarray:
    """Return contiguous BGR uint8 without modifying the source dimensions."""
    if not isinstance(rgb, np.ndarray) or rgb.ndim != 3 or rgb.shape[2] != 3 or min(rgb.shape[:2]) < 1:
        raise ValueError('Expected nonempty H × W × 3 RGB image')
    if rgb.dtype != np.uint8:
        raise ValueError('Expected RGB uint8')
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

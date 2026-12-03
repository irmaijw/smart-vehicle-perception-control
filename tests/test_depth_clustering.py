# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Support, spread and clutter rejection fixtures."""

from pathlib import Path
import numpy as np
from src.fusion.config import FusionConfig
from src.fusion.depth_clustering import foreground

C=FusionConfig.load(Path('configs/fusion.yaml'))


def test_sparse_isolated_near_return_and_background():
    depth=np.array([27,1,8.12,8.2,8.,27.1,27.2,np.inf])
    assert set(foreground(depth,C))=={2,3,4}


def test_no_supported_compact_cluster():
    assert not len(foreground(np.array([2.,5.,9.]),C))
    assert not len(foreground(np.array([2.,2.6,3.2,3.8]),C))

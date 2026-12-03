# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Synthetic, simulator-free exact-frame fusion and ownership tests."""

from pathlib import Path

import numpy as np
import pytest

from src.calibration.intrinsics import Intrinsics
from src.fusion.association import fuse, in_box
from src.fusion.config import FusionConfig
from src.perception.detection_types import Detection
from src.sensors.measurement import Measurement

CONFIG=FusionConfig.load(Path('configs/fusion.yaml'))
CAMERA=Intrinsics(100,80,90)
POSE=dict.fromkeys(('x','y','z','roll','pitch','yaw'),0.)
DATA=np.array([[10,0,.6,.2],[10.1,.2,.7,.2],[9.9,-.1,.5,.2],[24,0,.6,.2],[np.nan,0,.6,1]])


def run(points=DATA, lidar_frame=12, detections=None, missing=False):
    rgb=Measurement(12,1.2,POSE,np.zeros((80,100,3),np.uint8))
    lidar=None if missing else Measurement(lidar_frame,1.2,POSE,points)
    if detections is None:
        detections=[Detection(12,1.2,0,2,'car',.9,25,20,75,60,'cuda:0',1)]
    return fuse(detections,rgb,lidar,CAMERA,np.eye(4),np.eye(4),CONFIG)


def test_box_selection_inset():
    assert in_box(np.array([[25,30],[26,30],[50,30],[70,30]]),(25,20,75,60),.10).tolist()==[False,False,True,False]


def test_exact_frame_and_invalid_returns():
    with pytest.raises(ValueError):
        run(lidar_frame=11)
    objects,projection=run()
    assert objects[0].valid and sorted(objects[0].selected_indices)==[0,1,2]
    assert projection.counts['reject_nonfinite']==1 and objects[0].naive_mean_x_m>13


def test_overlapping_boxes_do_not_reuse_points():
    first=Detection(12,1.2,0,2,'car',.9,25,20,75,60,'cuda:0',1)
    second=Detection(12,1.2,1,2,'car',.6,25,20,75,60,'cuda:0',1)
    objects,_=run(detections=[second,first])
    assert objects[0].valid and not objects[1].valid and not objects[1].selected_indices


@pytest.mark.parametrize('missing', [True,False])
def test_camera_only_and_empty(missing):
    objects,_=run(np.empty((0,4)),missing=missing)
    assert not objects[0].valid and objects[0].ego_xyz_m is None
    assert objects[0].reason==('missing_lidar' if missing else 'insufficient_foreground')

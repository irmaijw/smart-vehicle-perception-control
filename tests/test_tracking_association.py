# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Multi-object one-to-one matching without target actor metadata."""

from pathlib import Path
import numpy as np
from src.fusion.config import TrackingConfig
from src.fusion.fused_object import FusedObject
from src.tracking.multi_object_tracker import MultiObjectTracker

C=TrackingConfig.load(Path('configs/tracking.yaml'))


def obj(frame,x,detection=0,kind='car'):
    return FusedObject(frame,frame*.1,detection,kind,.9,(1,2,12,15),3,(1,2,3),x,x,(x,0,.4),.25,.2,x,x,'','nominal')


def update(tracker,frame,objects=(),health=(),ego=None):
    pose=np.eye(4) if ego is None else ego
    return tracker.update(frame,frame*.1,list(objects),pose,np.zeros(2),0.,health)


def test_assignment_class_gate_and_reordering():
    tracker=MultiObjectTracker(C)
    first=update(tracker,1,[obj(1,20,0),obj(1,10,1)])
    changed=update(tracker,2,[obj(2,10.1,0),obj(2,20.1,1),obj(2,10,2,'person'),obj(2,36,3)])
    ids={x.detection_id:x.track_id for x in changed}
    assert ids[0]==first[1].track_id and ids[1]==first[0].track_id
    assert ids[2] not in (ids[0],ids[1]) and len(set(ids.values()))==4

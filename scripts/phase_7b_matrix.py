# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Corrective Phase 7B acceptance matrix using the original scenario runner."""
from contextlib import ExitStack, contextmanager

from scripts.phase_7_validation import Evaluation, main
from scripts.phase_7b_live import BATCH, LaneAudit


class CorrectiveEvaluation(Evaluation, LaneAudit):
    def __init__(self, spec, settings, batch):
        Evaluation.__init__(self,spec,settings,batch)
        LaneAudit.__init__(self,correct_steering=True)
        self.stopping_trial = spec['category']==3
        self.fusion_audit = {} if spec['category']==2 else None

    def record_site(self, world, pose, report):
        LaneAudit.record_site(self,world,pose,report)
        report['site']['junction']=self.lane.is_junction

    @contextmanager
    def camera_context(self, world, ego, sensors, manager, report):
        with ExitStack() as stack:
            stack.enter_context(LaneAudit.camera_context(self,world,ego,sensors,manager,report))
            stack.enter_context(Evaluation.camera_context(self,world,ego,sensors,manager,report))
            yield

    def evaluate(self, row, packet, rgb, lidar, detections, fused, tracks, projection, pose):
        LaneAudit.evaluate(self,row,packet,rgb,lidar,detections,fused,tracks,projection,pose)
        first=len(self.rows)
        Evaluation.evaluate(self,row,packet,rgb,lidar,detections,fused,tracks,projection,pose)
        if self.fusion_audit is not None:
            # Per-frame diagnostic includes unmatched predictions without labeling their causes.
            row['fusion_audit']=dict(self.fusion_audit)
            row['eligible_outcomes']=self.rows[first:]


if __name__=='__main__':
    main(CorrectiveEvaluation,BATCH)

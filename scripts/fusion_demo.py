# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Render fusion and tracks from actual live or recorded RGB and LiDAR."""

import cv2
import numpy as np

from src.perception.preprocessing import detector_image


def panels(rgb, points, fused, tracks, projection, health, timing, fps):
    image = detector_image(rgb)
    by_detection = {track.detection_id: track for track in tracks if track.detection_id is not None}
    selected = {point for obj in fused for point in obj.selected_indices}
    if projection is not None:
        for pixel, index in zip(projection.pixels.astype(int), projection.indices):
            if index in selected:
                cv2.circle(image, tuple(pixel), 2, (65, 220, 85), -1)
    for obj in fused:
        x1, y1, x2, y2 = map(int, obj.box)
        color = (65, 220, 85) if obj.valid else (40, 170, 250)
        cv2.rectangle(image, (x1,y1), (x2,y2), color, 1)
        track = by_detection.get(obj.detection_id)
        label = f'{obj.class_name} {obj.confidence:.2f} ' + (f'X {obj.ego_xyz_m[0]:.1f}m' if obj.valid else obj.reason)
        if track:
            label += f' | #{track.track_id} vx {track.relative_velocity_mps[0]:+.1f}m/s'
        cv2.putText(image,label,(x1,max(12,y1-6)),cv2.FONT_HERSHEY_SIMPLEX,.45,color,1,cv2.LINE_AA)
    image = cv2.copyMakeBorder(image, 56, 0, 0, 0, cv2.BORDER_CONSTANT, value=(25,25,25))
    performance = 'offline replay' if fps is None else f'{fps:.1f} FPS | {timing["end_to_end_ms"]:.1f} ms'
    cv2.putText(image, f'Fusion | health: {", ".join(health) or "OK"} | {performance}',
                (12,22),cv2.FONT_HERSHEY_SIMPLEX,.49,(245,245,245),1,cv2.LINE_AA)
    age = ', '.join(f'#{t.track_id} {t.measurement_age_s:.1f}s' for t in tracks if t.predicted_only) or 'none'
    cv2.putText(image, f'Predicted only: {age}',(12,44),cv2.FONT_HERSHEY_SIMPLEX,.49,(235,235,235),1,cv2.LINE_AA)
    bev = np.full((536,640,3), 25, np.uint8)
    scale, origin = 10, np.array([320,440])
    for meters in range(-5,36,5):
        y = int(origin[1] - meters*scale)
        cv2.line(bev,(80,y),(560,y),(60,60,60),1)
        cv2.putText(bev,f'{meters}m',(43,y+4),cv2.FONT_HERSHEY_SIMPLEX,.38,(180,180,180),1)
    if points is not None:
        pixels = np.rint(origin+np.column_stack((points[:,1],-points[:,0]))*scale).astype(int)
        valid = (pixels[:,0]>=80)&(pixels[:,0]<560)&(pixels[:,1]>=35)&(pixels[:,1]<520)
        bev[pixels[valid,1],pixels[valid,0]] = (130,125,95)
    cv2.circle(bev,tuple(origin),5,(40,140,255),-1)
    for track in tracks:
        x,y = track.ego_xy_m
        px,py = np.rint(origin+[scale*y,-scale*x]).astype(int)
        vx,vy = track.relative_velocity_mps
        if 80 <= px < 560 and 35 <= py < 515:
            color = (45,170,230) if track.predicted_only else (80,220,95)
            cv2.circle(bev,(px,py),5,color,1)
            cv2.arrowedLine(bev,(px,py),(round(px+scale*vy),round(py-scale*vx)),color,1)
            cv2.putText(bev,f'#{track.track_id}',(px+7,py-5),cv2.FONT_HERSHEY_SIMPLEX,.48,color,1)
    cv2.putText(bev,'LiDAR bird eye | ego forward up | 5 m grid | relative velocity arrows',
                (12,23),cv2.FONT_HERSHEY_SIMPLEX,.48,(245,245,245),1,cv2.LINE_AA)
    return image, bev


if __name__ == '__main__':
    import sys
    from scripts.integrated_perception_test import main

    sys.argv.insert(1,'demo')
    raise SystemExit(main())

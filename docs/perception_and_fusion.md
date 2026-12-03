# Perception, fusion and tracking

```mermaid
flowchart LR
  R["Exact-frame RGB"] --> Y["CUDA YOLO11n and NMS"]
  L["Exact-frame LiDAR"] --> P["Calibrated pixel projection"]
  Y --> F["Box inset, exclusive return ownership, height and depth clustering"]
  P --> F
  F --> A["Valid range from at least three returns or explicit unavailable"]
  A --> K["Multi-object Kalman tracking"]
  K --> H["Fresh observations and predicted-only tracks with age"]
  G["Independent actor and instance labels"] -.-> E["Detection, range and track evaluation"]
  H -.-> E
```

Inference uses the pretrained checkpoint. An RGB detection can survive without a valid range. The validated Phase 5B configuration uses a 640 × 480 front image and 32-channel LiDAR at 100,000 points/s. Historical Phase 2 settings differ. Longitudinal range estimates are compared to independently evaluated actor surfaces, with matched coverage and end-to-end coverage reported separately. Kalman prediction maintains continuity through missing updates and is never credited as a fresh range.

A nominal recorded holdout reached 163/164 valid matched ranges. Seed 47 later reached 77/116 in live following. Box inset was the first failing stage for 26 matched-invalid outcomes on that run. Missing associations should not be treated as verified free space. [Phase 5B report](../reports/phase_5b_validation.json) · [Phase 7D breakdown](../results/phase_7d_fusion_failure_breakdown.csv)

# Phase 4 engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**PASS. Ready for approval.** On 2026-12-02 Taipei time, the installed CUDA stack passed preflight, YOLO11n processed all 100 accepted Phase 2 frames, and the live CARLA sensor suite plus YOLO produced 100 synchronized results. The controlled Town01 evaluation scored **0.843 micro F1** at confidence 0.25 and IoU ≥0.50 on the predefined nominal subset, above the 0.75 gate.

## Environment and model

`smart_vehicle` ran CPython 3.11.18 x64, PyTorch 2.7.1+cu128, torchvision 0.22.1+cu128, Ultralytics 8.4.225, CARLA 0.9.16, NumPy 1.26.4 and OpenCV 4.11.0.86. SciPy 1.17.1, pandas 3.0.6, Matplotlib 3.11.2, PyYAML 6.0.4 and pytest 9.2.0 also imported. CUDA 12.8 was available on the RTX 5060 Laptop GPU (compute capability 12.0). A synchronized CUDA sum of squares returned 140. Torchvision CUDA NMS kept the higher-confidence box from two identical boxes, and `pip check` found no broken requirements.

The official Ultralytics v8.3.0 release asset `yolo11n.pt` is stored at the ignored `weights/yolo11n.pt` path. It is 5,613,764 bytes with SHA-256 `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1`. The checkpoint reports version 8.2.100 and architecture `yolo11n.yaml`. Verified model IDs were 0 person, 1 bicycle, 2 car, 3 motorcycle, 5 bus and 7 truck. [Official release](https://github.com/ultralytics/assets/releases/tag/v8.3.0) · [Official checkpoint](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt)

Inference used batch 1, FP32 on `cuda:0`, 640 input size, class-aware NMS at 0.45 IoU and a fixed nominal confidence of 0.25. Ultralytics handled letterboxing and restoration to 640 × 480 image coordinates. The detector accepted only RGB pixels and frame/timestamp tags. Its CUDA outputs were synchronized before measurement. Frame-local detection IDs carry no persistent identity.

## Offline and live inference

The accepted Phase 2 recording yielded 100 valid frames, all processed. The detector returned zero target-class boxes at confidence 0.25, so there is no confidence distribution for this run. The detection CSV (local evidence) has the schema header and no detections. The frame timing CSV (local evidence) records all 100 measurements. The representative RGB result (local evidence) shows the absence of boxes on its source frame. The observed inference times exclude six warm-up calls and 162 ms model load.

| Offline timing | Mean (ms) | Median (ms) | P95 (ms) |
| --- | ---: | ---: | ---: |
| Preprocessing, including RGB/BGR conversion | 2.35 | 2.09 | 3.57 |
| GPU inference | 20.65 | 18.41 | 35.96 |
| Postprocessing | 3.20 | 2.96 | 6.77 |
| End-to-end detector call | 27.12 | 24.45 | 44.92 |

The live benchmark advanced through ego-only, full sensor suite, and full suite with YOLO. The first two completed 16/16 evaluated frames each. The combined stage completed **100/100**, with zero evaluated drops, zero buffer overflows, no decode errors, and peak occupancy **6 of 24**. The one diagnostic timeout occurred outside the evaluated denominator during warm-up. All evaluated timestamps agreed. Collision listener lifecycle passed without a collision event.

The combined stage recorded 9.90 s of simulated time in a 2.972 s capture loop, including warm-up and drain ticks, for **3.33× RTF** and **33.65 complete results/s**. The evaluated tick window ran at 49.53 ticks/s and isolated inference at 67.23 inferences/s. Mean/P95 GPU inference was 14.87/18.10 ms. Mean/P95 detector-call latency was 18.24/21.73 ms. Mean/P95 latency from the source tick return to its result was **141.56/191.21 ms**. The bounded in-flight delay lets the system exceed 10 Hz throughput in this short run even though individual results can take longer than 100 ms. The complete stage including setup, warm-up inference and cleanup took 5.487 s. Live per-frame CSV (local evidence)

## Evaluation dataset and annotations

The final run saved **180 RGB frames**, 20 in each of nine Town01 scenarios, with seeds 42–50. The dataset is `[local path]`, **75,579,120 bytes (72.08 MiB)** under the 500 MiB cap. The stored metadata has scripted motion, weather, full camera settings, actor blueprints and IDs, and observed ego poses. Scenario capture ran separately from inference. Final capture synchronization was 100%, with peak occupancy 7 of 24.

An independently acquired, co-located instance camera supplied visible pixel clusters. Projected actor cuboids supplied geometric candidates using the Phase 3 conventions. Exclusive association used semantic tags and geometric overlap. Near-plane and image-boundary handling preserved partial objects. The shape of a visible mask determined the evaluation box. This association can be ambiguous under occlusion or different rendering effects. Representative overlays were visually inspected. Of the evaluation labels, 140 cars and 20 people qualified. Fifty-six candidates had a visible width or height below 12 px and four went unmatched or were occluded. Labels and model predictions were stored separately.

The crossing person was visible but fell below the minimum box width in all 20 crossing frames. Crossing therefore contributed false positives and ignored records, with zero positive pedestrian support. Both supported classes came from a small number of scripted trajectories. Bicycle, motorcycle, bus and truck had no positive examples. Motion used scripted transforms and demonstrates controlled sensor exposure. Fog used scripted weather parameters, and Low graphics could limit the rendered visibility effect. These results measure this controlled CARLA dataset.

| Group | Frames | TP | FP | FN | Precision | Recall | F1 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Nominal | 120 | 105 | 24 | 15 | 0.814 | 0.875 | **0.843** |
| Stress | 40 | 40 | 14 | 0 | 0.741 | 1.000 | 0.851 |
| Negative control | 20 | 0 | 0 | 0 | — | — | — |
| All | 180 | 145 | 38 | 15 | 0.792 | 0.906 | 0.845 |

On the nominal subset, car support was 100 with F1 0.919 and person support was 20 with F1 0.714. Two nominal predictions were labeled bus and six truck, all false positives because those classes had no positive support. The nominal subset excluded 20 ignored labels and suppressed 20 same-class predictions that overlapped ignored regions. The empty-road negative control had zero false positives at the nominal threshold.

Stationary lead, moving lead, multiple vehicles and stationary pedestrian each scored 1.000 F1. Side entry scored 0.303, occlusion 0.741 and the fog group 1.000 on its supported car boxes. Recall by nominal actor distance was 1.000 at 0–10 m (24 labels), 0.803 at 10–20 m (76), and 1.000 at 20–35 m (20). Distance bins mix scenarios and viewing angles. [Per-scenario metrics](../results/phase_4_detection_metrics.csv) · [Per-class metrics](../results/phase_4_per_class_metrics.csv) · [Distance metrics](../results/phase_4_distance_analysis.csv)

## Confidence and failure analysis

| Confidence | Nominal precision | Nominal recall | Nominal F1 |
| ---: | ---: | ---: | ---: |
| 0.10 | 0.450 | 0.892 | 0.598 |
| **0.25** | **0.814** | **0.875** | **0.843** |
| 0.40 | 0.894 | 0.842 | 0.867 |
| 0.50 | 1.000 | 0.842 | 0.914 |
| 0.70 | 1.000 | 0.742 | 0.852 |

The confidence analysis is exploratory and uses the same captured evaluation set. The nominal 0.25 threshold stayed fixed. These are thresholded precision and recall values without AP or mAP.

False positives occurred in 37 frames, car misses in 15, and overlapping wrong-class predictions in 21. Frame 1281306 shows a missed side-entry car, frame 1281307 an overlapping truck prediction for a car, and frame 1281083 an unmatched person prediction away from the staged crossing actor. The qualitative audit showed relatively narrow pedestrians and occluded objects that the label rules ignored. There were no qualifying missed pedestrian labels, duplicate same-class matches, or localization-only errors under the implemented categorization. These observations illustrate the detector's behavior on these conditions and the limits of transferring a COCO-pretrained model to CARLA renders.

Ground-truth comparison (local evidence) · Failure examples (local evidence) · Confidence and distance plots (local evidence) · [Precision–recall plot](../results/phase_4_precision_recall.png) · Latency distribution (local evidence) · [Threshold CSV](../results/phase_4_confidence_analysis.csv)

## Resources, cleanup and reproducibility

| Workload | Samples | Peak used RAM (GiB) | Lowest available RAM (GiB) | Peak used VRAM (MiB) | Lowest free VRAM (MiB) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Offline | 8 | 11.96 | 3.25 | 3,469 | 4,431 |
| Live benchmark stages | 15 | 11.87 | 3.35 | 3,467 | 4,433 |
| Evaluation capture | 45 | 10.69 | 4.52 | 3,305 | 4,595 |
| Evaluation inference | 9 | 11.90 | 3.31 | 3,523 | 4,377 |

Windows had 15.21 GiB usable RAM and the driver reported 8,151 MiB total VRAM. Samples are system-wide, taken about once per second during acquisition or inference and at workload boundaries. They include the running simulator. The peaks are sampled observations. None triggered the RAM or VRAM warnings. Paging was not separately measured. The live benchmark reused the existing simulator and verified Town01 and synchronous settings without independently reading the graphics quality preset.

Every successful stage verified sensor and owned-actor removal from a fresh frame and restored world settings. Independent readback verified Town01 in asynchronous mode with no fixed delta and no remaining checked actors. No unrelated process was terminated.

The original preflight was blocked by missing dependencies. After manual setup, all checks passed. Two initial dataset captures hit spawn collisions beyond the first scenario. Both partial recordings and machine evidence were preserved. Corrected staging spawned road users above the road before placing them using their bounding-box floor and added bounded seeded retries for spawn collisions. The nine final scenarios used their first corrected sites. The protocol, confidence threshold, IoU gate and nominal subset remained fixed. An Ultralytics FP32 inference deprecation warning was addressed by using its default FP32 argument behavior. Both full test runs passed **114 tests**. A separate regression run passed all **89** Phase 1–3 tests.

Commands executed included dedicated-environment import and CUDA probes, `pip check`, PowerShell `Invoke-WebRequest` (connection closed), and scoped `curl.exe --fail --location --retry 2` for the official checkpoint. Continued with `python -B -m scripts.detection_demo`, `python -X faulthandler -B -m scripts.perception_live_test benchmark`, the same live module with `capture` three times, and `python -B -m scripts.detection_evaluation`. All Python commands ran through `conda run -n smart_vehicle --no-capture-output`. The full and regression suites used `python -B -m pytest -q -p no:cacheprovider`. PowerShell validated output tables, hashes and recording size. A dedicated-environment CARLA snapshot checked actor absence and world settings.

Added `configs/perception.yaml`, `src/perception/` modules for configuration, preprocessing, output types, CUDA inference, projection/visibility, matching and visualization, the three Phase 4 entry scripts, and five Phase 4 test files. Updated `README.md` and `.gitignore`. Created the Phase 4 guide (local evidence), the reports, and the `results/phase_4_*` outputs. Phase 0–3 source, data and validation evidence remain in place.

Ultralytics software and pretrained weights carry applicable AGPL-3.0 or Enterprise terms. The weights directory is ignored. Binary exclusion does not resolve source-disclosure, distribution or network-use terms. The user must decide licensing and publication before any GitHub release. [Ultralytics licensing](https://www.ultralytics.com/license)

## Acceptance

| Required gate | Status |
| --- | --- |
| Dependency consistency, CUDA tensor operation, CUDA NMS and YOLO11n load | PASS |
| GPU inference and 100-frame offline replay, valid frame-associated output | PASS |
| Independent annotated evaluation and confidence/failure analysis | PASS |
| Nominal micro F1 ≥0.75 at IoU ≥0.50 | PASS |
| Live CARLA plus YOLO, valid frame association, bounded buffering and resource headroom | PASS |
| Actor cleanup and world settings restoration | PASS |
| Unit and regression tests | PASS |
| Sustained 10 Hz throughput on the measured short live workload | PASS |
| Live collision event generation and positive evaluation coverage of four unsupported classes | NOT RUN |

Phase 5 requires explicit approval.

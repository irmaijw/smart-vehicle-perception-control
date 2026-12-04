# Phase 5 engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**FAIL. Phase 5 is not ready for approval.** The implemented camera–LiDAR and multi-object tracking pipeline ran on CARLA, but only **52 of 178 matched nominal detections (29.21%)** yielded a valid distance. The predeclared floor is 90%. The conditional distance MAE was **0.168 m**, and the conditional post-initialization relative longitudinal velocity MAE was **0.093 m/s**. These passed their 1.5 m and 1.5 m/s limits on supported samples.

## Preflight and recorded inputs

Verified the project working directory, Python 3.11.18 x64 in `smart_vehicle`, PyTorch 2.7.1+cu128, torchvision 0.22.1+cu128, Ultralytics 8.4.225, CARLA 0.9.16, NumPy 1.26.4, SciPy 1.17.1 and OpenCV 4.11.0.86. The established CUDA and torchvision NMS probes passed on the RTX 5060 Laptop GPU (compute capability 12.0), including a synchronized CUDA tensor sum of 140. `pip check` found no broken requirements. The existing YOLO11n checkpoint matched SHA-256 `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1`.

The active camera and LiDAR mount matched the Phase 3 nominal calibration. The 640 × 480 image model uses 320 px focal lengths and principal point (320, 240). The LiDAR-to-camera translation is approximately (−1.5, 0, 0.4) m in CARLA camera axes. The Phase 4 evaluation directory contained RGB, annotations and metadata, with no synchronized LiDAR. All 100 Phase 2 frames passed negative-control projection and fusion using the empty detections from the verified Phase 4 replay.

New data comprises **428 of 428 synchronized recorded frames** across 15 scenarios. The accepted recording is `[local path]`. Its independently checked size was 190,961,213 bytes (182.12 MiB), below the 500 MiB cap. Eight nominal scenarios include two seeded trials each of stationary, equal-speed, slower and faster leads. Multiple vehicles, side entry, occlusion, visible and crossing pedestrians, and fog form the stress set. The empty-road scene yielded zero fused objects. Simulated ego translation used scripted poses. Live turning was not exercised.

## Fusion and distance evidence

The runtime accepts only exact-frame camera detections, LiDAR, timestamps, calibration, and idealized ego localization. It projects LiDAR into original-image coordinates, insets the detection boxes, rejects ground-height returns, and selects the nearest supported depth band. Minimum support is three coherent returns. Median absolute deviation limits outliers and gives a noise estimate with a 0.25 m floor. Higher-confidence boxes claim only their selected point IDs, preventing duplicate point evidence in overlapping detections. Invalid ranges retain their RGB detection, an explicit reason, and null distance.

Separate instance-camera visibility and target cuboids supply evaluation annotations only. The estimator's primary range is median ego-forward X of visible returns. The reference is the nearest ego-X plane of the annotated actor cuboid. This approximates the near surface on nominal aligned vehicles, with residual differences between actual return surfaces and the cuboid. Optical depth, LiDAR Euclidean range, and ego longitudinal position have distinct meanings. No bumper-to-bumper gap was validated.

Eligible nominal actor observations covered **7.63–19.63 m** inside the predeclared 5–30 m gate. There was no qualifying nominal support beyond 20 m or for pedestrians. Eighty-six of 264 eligible labels had no same-class detection match at IoU ≥0.50. Of the 178 matched detections, 18 had no candidates and 92 had one or two. Of the 68 with at least three in-box candidates, 16 failed the subsequent foreground checks. **End-to-end coverage was 52/264 (19.70%).** This is the primary engineering blocker.

| Estimator on the same 52 valid nominal observations | MAE (m) | RMSE (m) |
| --- | ---: | ---: |
| All-candidate mean | 2.677 | 3.826 |
| All-candidate median | 0.221 | 0.266 |
| Robust foreground median | **0.168** | **0.194** |

Robust median absolute error was 0.167 m, P95 absolute error 0.261 m, and signed bias +0.168 m. Accuracy was evaluated on matched valid surfaces. On stress scenes, 84 of 156 matched detections yielded distances (53.85%), with 0.149 m conditional MAE. Per-range, per-class and candidate-count results are in the distance metrics (local evidence).

## Tracking and interruption results

The world-aligned constant-velocity state is `[px,py,vx,vy]`. The transition uses measured timestamp intervals and the process covariance uses the discrete random acceleration model. A linear solve and Joseph update preserve covariance stability. Hungarian assignment uses class compatibility, predicted Mahalanobis distance, an absolute distance gate, and a small box IoU cost. Three hits confirm a track. Prediction-only outputs explicitly carry age and uncertainty and expire after 0.8 s. The ego pose rotates and translates positions and velocities, and ego yaw rate accounts for rotation of the output axes. Positive closing speed is negative relative longitudinal velocity.

| Nominal compared subset | Samples | Raw longitudinal MAE (m/s) | Kalman longitudinal MAE (m/s) |
| --- | ---: | ---: | ---: |
| All fresh samples with a finite-difference baseline | 41 | 0.477 | 0.155 |
| After 1.0 s track initialization | 23 | 0.352 | **0.093** |

Post-initialization lateral MAE was 1.561 m/s raw and 0.230 m/s Kalman on the same 23 samples. World-aligned longitudinal errors projected onto ego forward agreed with relative longitudinal errors under the straight-road motion, where the ego term cancels in the comparison. Confirmed fresh tracks covered **34/264** nominal eligible observations (12.88%), with 10 fragments and zero observed identity switches among matched tracks. Mean time to first matched confirmation was 1.05 s, and nominal longitudinal position RMSE was 0.213 m. The multiple-vehicle scene had two concurrently confirmed fresh tracks. Low coverage limits the interpretation of the identity-switch count.

Independent RGB and LiDAR replay suppression each passed. During the four-frame outage, measurement age rose from 0.1 to 0.4 s and prediction uncertainty increased. The same ID resumed a fresh update at frame 1654353. The longer interruption expired that ID at frame 1654366 after 0.8 s without a valid measurement. LiDAR loss preserved camera-only detections with invalid range. RGB loss supplied no detections. These were controlled post-acquisition omissions in actual recorded frames. Live listener disconnect behavior was outside these tests. Interruption timeline (local evidence) · Velocity metrics (local evidence) · Tracking metrics (local evidence)

## Calibration sensitivity

Eight perturbations were evaluated on the same nominal detections. The 0.5°, 1° and 2° yaw cases each yielded 57 of 178 valid distances. At 5° yaw, only 9 of 178 remained valid and fresh confirmed track coverage dropped from 12.88% to 1.52%. Lateral offsets of 0.02–0.20 m yielded 55–57 valid distances. Small offsets admitted additional points into the box insets on this sample. This is a sensitivity observation, and the nominal transform remains the reference. The selected-point fraction outside the associated actor's ego-frame axis-aligned cuboid plus 0.35 m tolerance was zero for the supported nominal cases. That proxy does not prove point provenance. Calibration sensitivity CSV (local evidence)

## Live throughput, latency and resources

| Run | Complete frames | Wall time (s) | Simulated time (s) | Results/s | RTF | Peak RAM (GiB) | Peak VRAM (MiB) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Initial-length instrumented benchmark | 110/110 | 4.056 | 10.90 | 27.12 | 2.69 | 12.37 | 3,656 |
| Longer benchmark | 220/220 | 5.697 | 21.90 | 38.61 | 3.84 | 12.30 | 3,657 |
| Paced interactive demo | 80/80 | 10.083 | 7.90 | 7.93 | 0.78 | 12.32 | 3,664 |

Both unpaced benchmarks had zero drops, zero overflows, at most 6 of 24 occupied buckets, and zero measured timestamp skew. The initial-length benchmark P95s were **25.36 ms GPU inference, 0.78 ms projection, 1.06 ms association, 2.33 ms total fusion, 2.85 ms tracking, and 310.05 ms end to end** from the source tick return. The longer run's end-to-end P95 was 207.56 ms. Only 3/110 and 2/220 results, respectively, were delivered within 100 ms. Throughput exceeded 10 Hz in both short workloads, but the pipelined latency did not meet a one-tick deadline.

The 55 capture samples peaked at 12.32 GiB RAM and 3,684 MiB VRAM. Across capture and final benchmarks, the lowest sampled free RAM was 2.84 GiB and the lowest free VRAM was 4,216 MiB. The guardrails were respected. These are system-wide samples at approximately one-second intervals and stage boundaries. Paging was not separately measured. Synchronous settings, actor cleanup and the original asynchronous world settings were verified per scene. A fresh independent Town01 snapshot found none of the 143 checked actor IDs.

## Visuals, files and commands

RGB fusion overlay (local evidence) · Combined tracking and bird’s-eye view (local evidence) · CARLA chase-camera image (local evidence) · Distance error plot (local evidence) · Velocity comparison plot (local evidence)

All images come from recorded or live CARLA frames. The GUI ran for 80 evaluated frames with paced playback. It showed RGB, YOLO boxes, support points, IDs, estimated distance and velocity, predicted-only status, sensor health, timing, and a LiDAR view. CARLA's spectator followed the scripted ego, and the chase camera captured the external view. The pacing and rendering were kept separate from benchmarking.

[Historical machine-local commands or console output omitted.]
Q or Escape exits the OpenCV demo through the normal cleanup scopes. Ctrl+C is also supported.

Added `configs/{fusion,tracking}.yaml`, the `src/fusion/` and `src/tracking/` modules, four Phase 5 scripts, seven Phase 5 test files, and the engineering guide (local evidence). Updated `README.md` and wrote both validation reports, structured per-frame and metric CSVs, and the images linked above. Prior source, tests, and evidence were preserved.

Executed dedicated-environment preflight and hash checks, `python -X faulthandler -B -m scripts.integrated_perception_test benchmark` twice, the same module with `capture` twice, `long`, and `demo --seconds 8 --pace 0.08`. Ran `python -B -m scripts.fusion_evaluation` twice and `python -B -m pytest -q -p no:cacheprovider`. A dedicated-environment inline CARLA probe verified actor absence and restored settings. PowerShell cross-checked the recording size and saved evidence. All Python commands ran through `conda run -n smart_vehicle --no-capture-output`.

The first capture stopped before actor creation because its short-scene tick budget fell below the inherited 66-tick minimum. The corrected budget preserves the existing minimum. Both attempts were retained. Both completed evaluations failed the unchanged coverage gate. The second included pre-confirmation velocity samples and saved a representative visual frame. A standalone preflight regression run passed **114 tests**. Both full-suite runs passed **128**, including 14 new tests.

## Acceptance and limits

| Acceptance criterion | State |
| --- | --- |
| Verified input frames, calibrated projection and robust association | PASS |
| Explicit missing and insufficient range behavior | PASS |
| Nominal conditional distance MAE ≤1.5 m | PASS |
| Nominal valid distance rate ≥90% of eligible matched detections | **FAIL — 29.21%** |
| Nominal post-initialization conditional relative velocity MAE ≤1.5 m/s | PASS |
| Persistent IDs, independent actor evaluation and target-data separation | PASS |
| Controlled camera and LiDAR interruptions | PASS |
| Calibration sensitivity and negative controls | PASS |
| Integrated live benchmark, bounded resources, cleanup and settings restoration | PASS |
| Automated tests and visual demonstration | PASS |
| One-tick delivery at P95, informational | FAIL |
| Live turning and collision-event generation | NOT RUN |

Phase 2 had no target detections at the fixed confidence. Phase 4 accuracy supported cars and people only, with four unsupported target classes and under-width crossing annotations. CARLA lens post-processing remains uncharacterized, extrinsic recovery was verified with controlled synthetic correspondences, and no physical or closed-loop performance is validated. The low in-box support count motivates a separate development experiment on LiDAR sampling density and candidate selection, followed by validation on fresh held-out scenes. The current nominal gate remains unchanged. Phase 6 was not started.

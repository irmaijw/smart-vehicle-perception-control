# Phase 7B corrective engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**Not ready for approval.** The frozen corrective matrix recorded 16 passes, 10 failures, 1 blocked and 0 not run. The original Phase 7 matrix remains 8 passes, 18 failures and 1 blocked, with its supplemental attempts reported separately. The original 100 ms late-response gate remains in force.

## Lane correction

The initial probe reproduced the reported sidewalk problem on the seed-42 turn. The initial pose was within the lane and steering departed as the route curved. The corrective controller pursues an interpolated point ahead of the projected ego position along a denser route, with speed-dependent lookahead. The chase camera did not change. The evaluator uses local map geometry and samples corners, edge midpoints and the center of the oriented bounding rectangle. Its lateral metrics are relative to the nearest mapped driving lane. A continuous independent lane-ID route polygon was not implemented, so ambiguous junction boundaries are a limitation.

| Run | Lateral RMSE m | Peak lateral m | Outside footprint frames | Sidewalk frames | Invasion events | Lane gates |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| p7blanedevspeed_control42 | 0.882 | 2.399 | 54 | 38 | 2 | FAIL |
| p7blanedevspeed_control43 | 0.150 | 0.393 | 0 | 0 | 0 | PASS |
| p7blanedevspeed_control47 | 0.087 | 0.228 | 0 | 0 | 0 | PASS |
| p7blanecorrectedspeed_control42 | 0.301 | 0.852 | 1 | 12 | 0 | FAIL |
| p7blanecorrectedspeed_control43 | 0.118 | 0.393 | 0 | 0 | 0 | PASS |
| p7blanecorrectedspeed_control47 | 0.068 | 0.228 | 0 | 0 | 0 | PASS |
| tc001s42 | 0.227 | 0.628 | 0 | 0 | 0 | PASS |
| tc001s43 | 0.111 | 0.393 | 0 | 0 | 0 | PASS |
| tc001s47 | 0.067 | 0.228 | 0 | 0 | 0 | PASS |

## Corrective matrix

| Case | Seed | Frames | F1 | Valid range | Range MAE m | Velocity MAE m/s | AEB activations | Collision events | P95 ms | Status |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| TC-001 | 42 | 180 | N/A | N/A | N/A | N/A | 0 | 0 | 125.309 | PASS |
| TC-001 | 43 | 180 | N/A | N/A | N/A | N/A | 0 | 0 | 120.602 | PASS |
| TC-001 | 47 | 180 | N/A | N/A | N/A | N/A | 0 | 0 | 122.422 | PASS |
| TC-002 | 42 | 120 | 0.865 | 0.936 | 0.348 | 0.151 | 0 | 0 | 126.803 | PASS |
| TC-002 | 43 | 120 | 0.939 | 0.983 | 0.173 | 0.200 | 0 | 0 | 127.214 | PASS |
| TC-002 | 47 | 120 | 0.967 | 0.655 | 0.161 | 0.096 | 0 | 0 | 127.840 | FAIL |
| TC-003 | 42 | 110 | 0.725 | 1.000 | 0.355 | 0.224 | 0 | 0 | 127.692 | FAIL |
| TC-003 | 43 | 110 | 0.778 | 1.000 | 0.192 | 0.073 | 0 | 0 | 125.604 | FAIL |
| TC-003 | 47 | 110 | 0.000 | N/A | N/A | N/A | 0 | 0 | 127.452 | FAIL |
| TC-004 | 42 | 80 | N/A | N/A | N/A | N/A | 0 | 0 | 125.207 | FAIL |
| TC-004 | 43 | 80 | 0.956 | 0.950 | 0.075 | 0.110 | 0 | 0 | 126.037 | FAIL |
| TC-004 | 47 | 80 | 0.980 | 0.938 | 0.069 | 0.035 | 1 | 0 | 131.039 | FAIL |
| TC-005 | 42 | 0 | N/A | N/A | N/A | N/A | N/A | N/A | N/A | BLOCKED |
| TC-005 | 43 | 85 | 0.762 | 0.826 | 0.186 | 0.451 | 0 | 0 | 127.640 | FAIL |
| TC-005 | 47 | 85 | 0.387 | 0.857 | 0.181 | 0.126 | 0 | 0 | 128.673 | FAIL |
| TC-006 | 42 | 85 | 0.877 | 0.972 | 0.179 | 0.109 | 0 | 0 | 127.015 | PASS |
| TC-006 | 43 | 85 | 0.943 | 0.932 | 0.200 | 0.141 | 0 | 0 | 128.781 | PASS |
| TC-006 | 47 | 85 | 0.936 | 0.836 | 0.164 | 0.126 | 0 | 0 | 127.659 | PASS |
| TC-007 | 42 | 85 | 0.893 | 0.861 | 0.174 | 0.112 | 0 | 0 | 131.373 | PASS |
| TC-007 | 43 | 85 | 0.948 | 0.829 | 0.201 | 0.140 | 0 | 0 | 128.855 | PASS |
| TC-007 | 47 | 85 | 0.947 | 0.753 | 0.156 | 0.123 | 0 | 0 | 126.909 | PASS |
| TC-008 | 42 | 100 | 0.820 | 0.725 | 0.142 | 0.088 | 0 | 0 | 128.134 | PASS |
| TC-008 | 43 | 100 | 0.980 | 0.068 | 0.134 | 0.042 | 0 | 0 | 125.021 | PASS |
| TC-008 | 47 | 100 | 0.970 | 0.000 | N/A | N/A | 0 | 0 | 124.280 | FAIL |
| TC-009 | 42 | 100 | 0.886 | 0.928 | 0.468 | 0.092 | 0 | 0 | 127.263 | PASS |
| TC-009 | 43 | 100 | 0.902 | 0.990 | 0.154 | 0.161 | 0 | 0 | 126.926 | PASS |
| TC-009 | 47 | 100 | 0.970 | 0.774 | 0.230 | 0.108 | 0 | 0 | 132.530 | PASS |

## Fault protocol comparison

| Run | Sensor | Original full-run availability | Revised nominal availability | Unexpected fault-window misses | Response ticks | Recovery ticks | Revised fault result |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| tc006s42 | rgb | 0.988 | 1.000 | 0 | 2 | 0 | PASS |
| tc006s43 | rgb | 0.988 | 1.000 | 0 | 2 | 0 | PASS |
| tc006s47 | rgb | 0.988 | 1.000 | 0 | 2 | 0 | PASS |
| tc007s42 | lidar | 0.988 | 1.000 | 0 | 2 | 0 | PASS |
| tc007s43 | lidar | 0.988 | 1.000 | 0 | 2 | 0 | PASS |
| tc007s47 | lidar | 0.988 | 1.000 | 0 | 2 | 0 | PASS |

## AEB and cut-in

| Trial | Initial ego m/s | Initial gap m | AEB activations | Minimum gap m | Deceleration delay s | Collisions |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| tc003s42 | 1.621 | 5.710 | 0 | 4.158 | N/A | 0 |
| tc003s43 | 1.621 | 5.710 | 0 | 4.113 | N/A | 0 |
| tc003s47 | 1.621 | 5.710 | 0 | 5.592 | N/A | 0 |
| p7baebdevaeb42 | 1.741 | 5.686 | 0 | 4.647 | N/A | 0 |
| p7baebdevaeb43 | 1.741 | 5.686 | 0 | 4.020 | N/A | 0 |
| p7baebdevaeb47 | 1.741 | 5.686 | 0 | 4.345 | N/A | 0 |

Development initialization is separate from the frozen acceptance outcomes. A collision-free run with no AEB activation does not establish emergency braking repeatability. The seed-42 cut-in setup remains blocked by CARLA’s spawn collision check. The original failed attempts are preserved.

## Fusion and calibration

The nominal detector, 640 × 480 camera, 32-channel 100,000-point/s LiDAR and three-point minimum were unchanged in live runs. The diagnostics distinguish accepted matched range coverage and end-to-end coverage. Live association diagnostics cover all accepted YOLO predictions, so their failure counts are not a substitute for ground-truth matched coverage. Original Phase 7 raw telemetry cannot reconstruct every association reject. The paired calibration CSV reports pixel RMSE on common projected points and valid-only error estimates. Missing valid estimates have unavailable MAE. Replay shows sensitivity to misalignment without establishing downstream live control behavior or an online calibration fault detector.

Read-only cut-in start geometry is saved from the reconstructed lane-relative target position. The map classification describes the spawn center and cannot identify which physical mesh caused the server rejection.

| Seed | Mapped surface at spawn center | Driving-lane projection offset m |
| ---: | --- | ---: |
| 42 | Sidewalk | 4.298 |
| 43 | Sidewalk | 4.105 |
| 47 | Sidewalk | 4.265 |

Town01 contained 3266 sampled waypoints at 2 m spacing. The non-junction same-direction adjacency search found 0 distinct lane pairs. The invalid sidewalk fixture remains outside road-to-road cut-in acceptance.

The established Phase 5B holdout replay result was PASS. Exact match for the saved distance, velocity and tracking summary was True.

- Paired calibration, nominal. Valid range 285/291 matched and 285/294 eligible observations.
- Association screening, nominal. Valid range 285/291 matched and 285/294 eligible observations.
- Association screening, full_box. Valid range 285/291 matched and 285/294 eligible observations.

## Full-screen demonstrations

The display result scores full duration, full-screen/F11/Escape, zero collision and the measured lane gates. It does not establish uninterrupted operation. Motion threshold was 0.1 m/s. Q uses the same close handler as Escape and was not independently injected. Both demonstrations use the identical control policy and distinct road sites.

| Seed | Frames | Wall s | Distance m | Moving % | Stopped % | Longest stop s | Lane RMSE m | Sidewalk / outside samples | Display and lane gates |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |
| 42 | 1200 | 126.697 | 180.511 | 44.417 | 55.583 | 24.000 | 0.229 | 0 / 0 | PASS |
| 43 | 1200 | 130.432 | 114.108 | 27.333 | 72.667 | 40.200 | 0.240 | 0 / 0 | FAIL |

- Seed 42 state durations in simulated seconds were {'FOLLOWING': 3.0, 'CAUTION': 41.2, 'CRUISE': 75.2, 'SAFE_STOP': 0.6000000000000001}.
- Seed 43 state durations in simulated seconds were {'FOLLOWING': 3.8000000000000003, 'CAUTION': 73.2, 'CRUISE': 42.400000000000006, 'DEGRADED': 0.1, 'SAFE_STOP': 0.5}.

The seed-42 run stopped for up to 24 seconds. Most frames in that interval recorded an unresolved corridor detection and CAUTION. The user-observed zero target speed is consistent with this deliberate safety response. Recovery and later cruise were observed, while long-stop behavior remains an operational limitation. The demonstrations did not use scripted ego motion.

## Latency, resources and regression

Corrective run P95 ranged from 120.60 to 132.53 ms. 0/26 runs met 100 ms. Queue wait includes the intact preceding paced tick. NMS and lead selection remain grouped with detector postprocessing and control timing. No latency improvement is attributed to the steering changes or the association screening.

Peak measured system RAM was 12.01 GiB and peak VRAM was 3295 MiB. Recorded collision events totaled 0 and actuator violations totaled 0. Completed live cases verified advancing asynchronous ticks, settings restoration and the absence of experiment actors.

The baseline suite passed 146 tests. Final suite output follows.

[Historical machine-local commands or console output omitted.]
## Reproduction

Run commands from the project root against the recovered idle Town01 instance. Use a new alphanumeric batch tag for live reproduction to preserve existing files.

[Historical machine-local commands or console output omitted.]
Phase 7B added dedicated live, matrix, calibration and reporting modules and focused tests. Existing control and scenario entry points retain their previous defaults. The original reports and raw evidence were retained. No new large capture was written.

Root causes (local evidence) · Fault protocol (local evidence) · Detailed traceability (local evidence) · [Lane trajectories](../results/phase_7b_lane_trajectory.png) · [Calibration sensitivity](../results/phase_7b_calibration_sensitivity.png)

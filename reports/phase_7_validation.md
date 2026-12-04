# Phase 7 engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**Not ready for approval.** 28 of 30 planned acceptance experiments completed. 8 passed, 20 failed, 2 were blocked and 0 were not run. The pass rate among completed trials was 28.6%. The run pass rate excludes the separately traced engineering latency target.

## Preflight and frozen configuration

The existing CARLA 0.9.16 client and server used an idle asynchronous Town01 world. The preflight ran a CUDA tensor and torchvision CUDA NMS, loaded the existing YOLO weights and exercised inference. The accepted Phase 5B camera and LiDAR settings and Phase 6 control YAML were retained. The 20-frame development smoke run is outside the acceptance denominator. The original rendering crash remains unresolved. See the frozen plan and raw preflight for details.

## Acceptance matrix

| Case | Seed | Road/lane | Frames | F1 | Range valid | Range MAE m | Velocity MAE m/s | AEB activations | Collisions | P95 ms | Result |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| TC-001 | 42 | 24/-1 | 180/180 | N/A | N/A | N/A | N/A | 0 | 0 | 126.52 | FAIL |
| TC-001 | 43 | 12/-1 | 180/180 | N/A | N/A | N/A | N/A | 0 | 0 | 124.44 | PASS |
| TC-001 | 47 | 4/-1 | 180/180 | N/A | N/A | N/A | N/A | 0 | 0 | 151.57 | PASS |
| TC-002 | 42 | 24/-1 | 120/120 | 0.77 | 0.79 | 0.18 | 0.08 | 0 | 0 | 129.09 | FAIL |
| TC-002 | 43 | 12/-1 | 120/120 | 0.95 | 0.92 | 0.19 | 0.08 | 0 | 0 | 140.19 | PASS |
| TC-002 | 47 | 4/-1 | 120/120 | 0.97 | 0.71 | 0.15 | 0.10 | 0 | 0 | 125.47 | FAIL |
| TC-003 | 42 | 24/-1 | 110/110 | 0.80 | 0.98 | 0.16 | 0.19 | 0 | 0 | 122.69 | FAIL |
| TC-003 | 43 | 12/-1 | 110/110 | 0.83 | 0.96 | 0.15 | 0.15 | 0 | 0 | 126.85 | FAIL |
| TC-003 | 47 | 4/-1 | 110/110 | 0.62 | 0.95 | 0.17 | 0.22 | 0 | 0 | 124.50 | FAIL |
| TC-004 | 42 | 24/-1 | 80/80 | N/A | N/A | N/A | N/A | 0 | 0 | 121.74 | FAIL |
| TC-004 | 43 | 12/-1 | 80/80 | 0.98 | 0.75 | 0.07 | 0.02 | 1 | 0 | 122.55 | FAIL |
| TC-004 | 47 | 4/-1 | 80/80 | 0.99 | 0.79 | 0.06 | 0.05 | 1 | 0 | 125.32 | FAIL |
| TC-005 | 42 | N/A | 0/85 | N/A | N/A | N/A | N/A | N/A | N/A | N/A | BLOCKED |
| TC-005 | 43 | 12/-1 | 85/85 | 0.85 | 0.87 | 0.17 | 0.47 | 0 | 0 | 127.09 | FAIL |
| TC-005 | 47 | 4/-1 | 85/85 | 0.39 | 0.89 | 0.22 | 0.13 | 0 | 0 | 125.00 | FAIL |
| TC-006 | 42 | 24/-1 | 85/85 | 0.87 | 0.85 | 0.17 | 0.10 | 0 | 0 | 123.68 | FAIL |
| TC-006 | 43 | 12/-1 | 85/85 | 0.97 | 0.95 | 0.15 | 0.13 | 0 | 0 | 127.12 | FAIL |
| TC-006 | 47 | 4/-1 | 85/85 | 0.94 | 0.62 | 0.12 | 0.09 | 0 | 0 | 126.64 | FAIL |
| TC-007 | 42 | 24/-1 | 85/85 | 0.93 | 0.80 | 0.17 | 0.13 | 0 | 0 | 126.84 | FAIL |
| TC-007 | 43 | 12/-1 | 85/85 | 0.96 | 0.87 | 0.16 | 0.13 | 0 | 0 | 124.78 | FAIL |
| TC-007 | 47 | 4/-1 | 85/85 | 0.94 | 0.57 | 0.12 | 0.09 | 0 | 0 | 122.82 | FAIL |
| TC-008 | 42 | 24/-1 | 100/100 | 0.94 | 0.72 | 0.12 | 0.06 | 0 | 0 | 127.71 | PASS |
| TC-008 | 43 | 12/-1 | 100/100 | 0.98 | 0.07 | 0.13 | 0.04 | 0 | 0 | 126.20 | PASS |
| TC-008 | 47 | 4/-1 | 100/100 | 0.96 | 0.00 | N/A | N/A | 0 | 0 | 123.42 | FAIL |
| TC-009 | 42 | 24/-1 | 100/100 | 0.82 | 0.92 | 0.20 | 0.11 | 0 | 0 | 127.26 | PASS |
| TC-009 | 43 | 12/-1 | 100/100 | 0.95 | 0.71 | 0.18 | 0.13 | 0 | 0 | 126.90 | PASS |
| TC-009 | 47 | 4/-1 | 100/100 | 0.95 | 0.99 | 0.17 | 0.19 | 0 | 0 | 124.49 | PASS |
| TC-005 | 44 | N/A | 0/85 | N/A | N/A | N/A | N/A | N/A | N/A | N/A | BLOCKED |
| TC-005 | 45 | 19/-1 | 85/85 | 0.45 | 0.46 | 0.82 | 0.32 | 0 | 0 | 136.23 | FAIL |
| TC-005 | 46 | 12/1 | 85/85 | 0.72 | 0.93 | 0.47 | 0.07 | 0 | 0 | 133.76 | FAIL |

## Timing, safety and resources

Run P95 source-to-command latency ranged from 121.7 to 151.6 ms. 0/28 measured runs met the 100 ms target. Simulation-time sensor age and host elapsed time are separate fields.
Observed collisions totaled 0. Observed actuator-bound or simultaneous-command violations totaled 0.
Peak system RAM was 12.11 GiB and peak VRAM was 3254 MiB across completed telemetry traces.

## Control and fault results

### TC-001

| Run | steady error kmh | overshoot percent | cross track mae |
| --- | ---: | ---: | ---: |
| tc001s42 | 18.00 | 0.00 | 0.21 |
| tc001s43 | 1.48 | 0.00 | 0.08 |
| tc001s47 | 1.48 | 0.00 | 0.05 |

### TC-002

| Run | mean gap m | mean headway s | track continuity | id switches |
| --- | ---: | ---: | ---: | ---: |
| tc002s42 | 13.99 | 7.41 | 0.66 | 0 |
| tc002s43 | 14.64 | 18.59 | 0.87 | 0 |
| tc002s47 | 18.54 | 31.22 | 0.69 | 0 |

### TC-003

| Run | aeb activations | aeb response s | minimum ttc s | min independent gap m |
| --- | ---: | ---: | ---: | ---: |
| tc003s42 | 0 | N/A | 6.39 | 5.69 |
| tc003s43 | 0 | N/A | 3.17 | 5.69 |
| tc003s47 | 0 | N/A | 9.23 | 5.69 |

### TC-004

| Run | tp | minimum ttc s | min independent gap m |
| --- | ---: | ---: | ---: |
| tc004s42 | 0 | N/A | 13.72 |
| tc004s43 | 48 | 0.46 | -0.34 |
| tc004s47 | 47 | 0.58 | -0.25 |

### TC-005

| Run | track continuity | id switches | minimum ttc s | min independent gap m |
| --- | ---: | ---: | ---: | ---: |
| tc005s42 | N/A | N/A | N/A | N/A |
| tc005s43 | 0.71 | 0 | 6.88 | 10.25 |
| tc005s47 | 0.32 | 1 | 10.96 | 11.37 |
| tc005s44 | N/A | N/A | N/A | N/A |
| tc005s45 | 0.17 | 1 | 9.83 | 11.33 |
| tc005s46 | 0.74 | 5 | 7.77 | 11.38 |

### TC-006

| Run | fault response ticks | recovery ticks |
| --- | ---: | ---: |
| tc006s42 | 2 | 0 |
| tc006s43 | 2 | 0 |
| tc006s47 | 2 | 0 |

### TC-007

| Run | fault response ticks | recovery ticks |
| --- | ---: | ---: |
| tc007s42 | 2 | 0 |
| tc007s43 | 2 | 0 |
| tc007s47 | 2 | 0 |

### TC-008

| Run | calibration deg | mean projection error px | distance mae |
| --- | ---: | ---: | ---: |
| tc008s42 | 1 | 7.91 | 0.12 |
| tc008s43 | 3 | 23.15 | 0.13 |
| tc008s47 | 5 | 38.77 | N/A |

### TC-009

| Run | f1 | valid distance rate | distance mae | track continuity |
| --- | ---: | ---: | ---: | ---: |
| tc009s42 | 0.82 | 0.92 | 0.20 | 0.89 |
| tc009s43 | 0.95 | 0.71 | 0.18 | 0.66 |
| tc009s47 | 0.95 | 0.99 | 0.17 | 0.96 |

## AEB interpretation

The three frozen sudden-lead trials remained collision-free under normal arbitration and did not activate AEB. The pedestrian runs on roads 12 and 4 did activate AEB. Their minimum longitudinal gap became negative while the scripted walker crossed laterally. This one-axis quantity is not the minimum physical clearance. No collision event was recorded in either trial. The run data establish cross-site activation against a pedestrian fixture and do not establish repeatability for a stopping vehicle or physical clearance during the crossing.

The first cut-in spawn at seed 42 failed before control acquisition. Actor and world restoration were reported, and the next independently acquired run confirmed that the simulator again met the idle-world preconditions. Supplemental sites retain a separate batch and leave the original blocked result in the frozen denominator.

## Regression and traceability

The frozen matrix had 8 PASS, 18 FAIL, 1 BLOCKED and 0 NOT RUN. 8 of 26 completed frozen runs passed (30.8%). With supplemental attempts included, 8 of 28 completed runs passed (28.6%).
The baseline suite passed 142 tests. The final suite passed 146 tests, including four new tests for seed/configuration identity, independent fault intervals, missing metric handling and outcome classification. Earlier evidence and the original dashboard are preserved.

New implementation files are `scripts/phase_7_validation.py`, `scripts/phase_7_report.py` and `tests/test_phase_7_validation.py`. The existing live runner gained optional evaluation hooks. Phase 7 results include docs, reports, 11 CSV exports, plots, tagged raw telemetry, exact-frame perception tables and representative actual screenshots.

## Evidence and reproduction

The requirements CSV contains the four outcomes `PASS`, `FAIL`, `BLOCKED` and `NOT RUN` and links each executed requirement to saved evidence. The failure analysis CSV retains failed gates across all runs. The field tests measured simulation behavior within the frozen fixtures. The perturbation angle is confounded with site and is not an isolated dose-response experiment. The test has no calibration drift monitor. An ACC-only avoidance outcome does not establish AEB activation.

- [Frozen test plan](../docs/phase_7_test_plan.md)
- [Procedures and exact commands](../docs/phase_7_test_procedures.md)
- Requirements traceability (local evidence)
- Run metrics (local evidence)
- Fault analysis (local evidence)
- Raw evidence and screenshots (local evidence)

## Final simulator verification

All 28 completed experiments verified settings restoration and resumed asynchronous ticks with no remaining dynamic actors. An independent final RPC verified that Town01 was still advancing with asynchronous settings and the default variable timestep. The simulator was left idle. The initial development preflight incorrectly assumed the available-map API returned path strings. The installed server returns bare map names, and the corrected smoke and acceptance batches verified Town01 availability. The original smoke attempt was excluded from acceptance.

Final cleanup evidence (local evidence)

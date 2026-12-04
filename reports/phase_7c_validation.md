# Phase 7C focused corrective validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**Not ready for approval.** The original Phase 7 matrix remains 8 PASS, 18 FAIL and 1 BLOCKED. Phase 7B remains 16 PASS, 10 FAIL and 1 BLOCKED. Phase 7C ran scoped diagnostics. It did not reclassify earlier results or rerun the full matrix. The deployed controller and fusion policy are unchanged. The additional shorter-lookahead setting is development-only.

## Remaining Phase 7B gates

| Run | Failed or blocked functional gates |
| --- | --- |
| tc002s47 | RANGE |
| tc003s42 | AEB, AEB_RESPONSE |
| tc003s43 | AEB, AEB_RESPONSE |
| tc003s47 | AEB, AEB_RESPONSE |
| tc004s42 | SYNC, HAZARD |
| tc004s43 | SYNC |
| tc004s47 | SYNC |
| tc005s42 | EXECUTION |
| tc005s43 | SYNC, CUTIN_FIXTURE |
| tc005s47 | SYNC, CUTIN_FIXTURE |
| tc008s47 | CALIBRATION_RANGE |

## Prolonged CAUTION and recovery

The seed-42 empty-road smoke test reproduced a stop caused by a central YOLO person box with insufficient projected LiDAR support, no valid range and no confirmed lead. Independent scenario construction confirms no scripted targets in this test. It does not identify every faint visual candidate or prove the swept near field is clear. In the traffic diagnostic, an actual onscreen vehicle was labeled range unavailable, so suppressing the branch for these detections would also suppress a real object. No distance-free relaxation was deployed.
The archived 120-second traces provide the state, actuator and scripted-target gap, and omit per-object diagnostics. New per-frame diagnostics preserve class, confidence, image position, before-and-after point counts, validity, track timing and the specific corridor predicates. The object-level classifier remains unverified without independent hazard attribution.
Unit coverage verifies that elapsed time alone does not release unresolved CAUTION and that a healthy resolved observation can return the controller to CRUISE. This does not resolve intermittently recurring camera candidates in the live pipeline.

| Run | Stop episodes ≥2 s | Longest stop s | Episodes with object diagnostics |
| --- | ---: | ---: | ---: |
| p7bdemodemo42 | 10 | 24.0 | 0 |
| p7bdemoaltdemo43 | 5 | 40.2 | 0 |
| p7ccaution42 | 4 | 9.3 | 4 |
| p7ccaution43 | 1 | 40.2 | 1 |
| p7clanes43 | 1 | 6.2 | 1 |
| p7csmoke42 | 1 | 6.3 | 1 |

## Clear-road driving and lane diagnostics

| Run | Frames | Distance m | Moving % | Steady speed error km/h | Lane RMSE m | Peak lateral m | Outside footprint / sidewalk frames | Scoped result |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |
| p7ccaution42 | 480 | 38.492 | 33.542 | 16.195 | 0.218 | 0.628 | 0 / 0 | PASS |
| p7ccaution43 | 480 | 20.352 | 11.875 | 11.828 | 0.318 | 0.393 | 0 / 0 | FAIL |
| p7clanedev4343 | 300 | 113.200 | 89.333 | 9.184 | 0.166 | 0.642 | 0 / 0 | FAIL |
| p7clanedev4747 | 300 | 129.298 | 96.333 | 1.496 | 0.123 | 0.367 | 4 / 0 | FAIL |
| p7clanes42 | 300 | 104.763 | 89.000 | 1.893 | 0.193 | 0.628 | 0 / 0 | PASS |
| p7clanes43 | 300 | 96.841 | 74.667 | 17.088 | 0.213 | 0.832 | 0 / 0 | FAIL |
| p7clanes47 | 300 | 129.409 | 96.333 | 1.495 | 0.161 | 0.511 | 5 / 0 | FAIL |
| p7csmoke42 | 120 | 15.723 | 36.667 | 18.000 | 0.077 | 0.204 | 0 / 0 | FAIL |

The previous peak was +0.834 m at frame 536163 on road 201, lane -1. Width was 4.0 m, speed 4.565 m/s, heading error −9.368°, steering +0.352 and footprint margin +0.188 m. The speed-based lookahead at that frame was approximately 3.14 m. The turn exceeded the peak-error gate with steering below saturation. That observation does not isolate the cause. The repeat measures local map-relative bounding-rectangle samples and omits a continuous swept lane polygon. The scoped road-only result treats unresolved stationary episodes of at least two seconds as holds and retains shorter CAUTION frames separately. Old traces do not provide path completion stations. Distance traveled is reported from recorded ego positions.

## Nominal fusion and calibration

| Run | Detection F1 | Valid / matched | Valid / eligible | Distance MAE m | Velocity MAE m/s | Result |
| --- | ---: | --- | --- | ---: | ---: | --- |
| following42 | 0.869 | 104/109 | 104/119 | 0.710 | 0.206 | PASS |
| following43 | 0.951 | 116/117 | 116/119 | 0.169 | 0.188 | PASS |
| following47 | 0.963 | 77/116 | 77/119 | 0.162 | 0.093 | FAIL |

Observed repeat invalid outcomes by first supported cause: {'no_accepted_matching_detection': 15, 'depth_cluster_or_quality': 7, 'exclusive_association': 1, 'height_filter': 5, 'box_inset': 26, 'too_few_projected_in_box': 6}. Matched evaluation cannot recover suppressed sub-threshold detections from the accepted YOLO output. The archived Phase 5B holdout comparison was replayed with its established evaluator and exact-match status was True.
The paired sweep applies every perturbation to identical captured packets, accepted detections and reference annotations within each recording. The replay verifies packet and reference frame identity before the condition loop. Coverage uses the same matched denominator. Projection RMSE is pooled over projected point IDs common to each condition and the reference.

| Axis | Change (deg or m) | Projection RMSE px | Valid / matched |
| --- | ---: | ---: | --- |
| nominal | 0 | 0.000 | 285/291 |
| pitch | -5 | 38.409 | 89/291 |
| pitch | 5 | 39.197 | 77/291 |
| yaw | -5 | 42.789 | 96/291 |
| yaw | 5 | 42.804 | 114/291 |
| translation_y | -0.100 | 6.740 | 284/291 |
| translation_y | 0.100 | 6.738 | 280/291 |

## Cut-in, stopping-vehicle AEB and final demonstrations

The old cut-in targets start on sidewalks. They were excluded from Phase 7C integrated testing. The independent geometry survey is actor-free and is not a fixture or manoeuvre acceptance.
The previous stopping-vehicle tests reached approximately 1.62 m/s rather than the requested 4.5 m/s and recorded no emergency brake activation. Neither the prior initialization nor its development retry establishes approach validity. Phase 7C did not repeat that invalid fixture. Earlier pedestrian AEB is preserved and carries no stopping-vehicle credit.
The final 120-second clear-road and traffic demonstrations were gated on correcting the clear-road, steering and perception findings. The gated commands below are available for reproduction. They are not Phase 7C acceptance evidence.

- Archived p7bdemodemo42 traveled 180.5 m, moved 44.4% of the run and had a longest stop of 24.0 s.
- Archived p7bdemoaltdemo43 traveled 114.1 m, moved 27.3% of the run and had a longest stop of 40.2 s.

Map survey **BLOCKED**. Town01 eligible lane-pair records: 0. Town04_Opt lane-pair records: N/A. Pair records identify candidate road geometry. Actor footprint, continuous target motion, fixture-only validation and three integrated runs remain open.

The Town04_Opt transition timed out and the simulator processes exited. The subsequent RPC probe could not connect. No crash log was recovered from the inspected Saved directory, so the underlying cause remains unresolved. One bounded relaunch used the existing Low windowed profile and restored an idle Town01. No additional driving experiments followed recovery.

## Acceptance, limits and cleanup

| Requirement | Outcome | Evidence or measured value |
| --- | --- | --- |
| CUT_IN_VALID_LANE | BLOCKED | 0 local same-direction pairs in prior Town01 survey |
| STOPPING_AEB | NOT RUN | Prior velocity initialization invalid; approach development not accepted |
| FAULT_ORIGINAL | FAIL | 6/6 original whole-trace gates failed; retained |
| FAULT_REVISED | PASS | 6/6 revised fault-specific gates passed; unchanged controller |
| PAIRED_CALIBRATION | PASS | Within-capture identical packets and saved references for pitch, yaw and translation |
| CAUTION_CORRECTION | BLOCKED | No independently validated free-space rule for unknown-distance objects |
| LATENCY_100MS | FAIL | [120.46, 131.97] |
| clear-demo | NOT RUN | Preceding acceptance gates not met |
| traffic-demo | NOT RUN | Preceding acceptance gates not met |

Driving-run boundary-and-periodic samples observed at least 3.19 GiB available RAM and 4617 MiB free VRAM. Map-transition samples are recorded separately in the map JSON.

Latency remains dominated by the exact-frame queue and includes the complete original source to command interval. No scheduling change was accepted or claimed. Original and revised fault evidence are retained because the controller, freshness logic and synchronization implementation did not change. Diagnostic instrumentation added processing and is not an optimized paired latency configuration.

Final cleanup probe: {'status': 'PASS', 'resources': [{'wall_elapsed_s': 0.07840100000612438, 'ram_total_bytes': 16334508032, 'ram_available_bytes': 3581624320, 'ram_used_bytes': 12752883712, 'gpu_name': 'NVIDIA GeForce RTX 5060 Laptop GPU', 'vram_total_mib': 8151, 'vram_used_mib': 6959, 'vram_free_mib': 941, 'point': 'before', 'stage': 'recovery', 'warn_ram': False, 'warn_vram': False}, {'wall_elapsed_s': 6.9443432000116445, 'ram_total_bytes': 16334508032, 'ram_available_bytes': 3875622912, 'ram_used_bytes': 12458885120, 'gpu_name': 'NVIDIA GeForce RTX 5060 Laptop GPU', 'vram_total_mib': 8151, 'vram_used_mib': 3187, 'vram_free_mib': 4713, 'point': 'after', 'stage': 'recovery', 'warn_ram': False, 'warn_vram': False}], 'client': '0.9.16', 'server': '0.9.16', 'startup_map': 'Carla/Maps/Town10HD_Opt', 'map': 'Carla/Maps/Town01', 'frames': [854, 855], 'synchronous': False, 'fixed_delta_seconds': None, 'dynamic': []}.
Automated test output: ........................................................................ [ 47%]
........................................................................ [ 94%]
........                                                                 [100%]
152 passed in 0.89s.

## Commands and files

New modules are the Phase 7C live diagnostics, actor-free map survey and report generator. The existing live runner gained a passive observer call and new matching rows include detection IDs. Raw runs, reports, CSVs, plots and saved images are separate from prior evidence.

[Historical machine-local commands or console output omitted.]
A bounded next step is to freeze a short replay set of unresolved camera candidates with independent near-field occupancy, then validate a geometric relevance rule against both actual corridor hazards and out-of-corridor detections. Stop if it cannot preserve the current hazard response. Reserve integrated manoeuvres and full demos for a passing clear-road gate.

Root causes (local evidence) · Corrective plan (local evidence) · Traceability (local evidence) · Trajectory and lane error (local evidence) · Stopping and controller state (local evidence)

# Phase 7 frozen acceptance plan

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

Configuration p7-v1 uses the unchanged Phase 5B A calibration and one-tick lag, the Phase 6 controller YAML, the official existing YOLO11n weights, 640 × 480 RGB, 32-channel LiDAR at 100,000 points/s, three-point fusion minimum, and Town01 at 0.1 s. The sequential runner uses seeds 42, 43 and 47 in each category. Seeded spawning selects the road site, which is recorded per trial. There is no chase camera or dataset recording. The aligned evaluation-only instance camera has a separate bounded queue and cannot supply controller inputs. The controller receives only its established perception input. Scene actors are scripted, while ego commands come from the validated controller.

| Case | Fixture | Duration |
| --- | --- | --- |
| TC-001 | Empty road | 18 s |
| TC-002 | Lead starts 17 m ahead of ego origin and moves 1.7 m/s | 12 s |
| TC-003 | Lead starts 10 m ahead, moves 1.5 m/s, then stops at 4 s | 11 s |
| TC-004 | Walker starts 16 m ahead and 5 m laterally offset, crosses at 2 m/s from 2 s | 8 s |
| TC-005 | Vehicle starts 16 m ahead and 4.5 m laterally offset, cuts across at 2.5 m/s from 3 s | 8.5 s |
| TC-006 | Moving lead, suppress RGB before perception on ticks 40–47 | 8.5 s |
| TC-007 | Moving lead, suppress LiDAR before perception on ticks 40–47 | 8.5 s |
| TC-008 | Moving lead with 1°, 3°, 5° camera-basis yaw perturbation at seeds 42, 43, 47 | 10 s |
| TC-009 | Moving lead, fog density 75, precipitation 25, wetness 65, sun altitude 9° | 10 s |

Ego starts stationary in each fixture, with a nominal 5 m/s cruise cap. At 5 m/s, allowing 0.25 s reaction, one extra 0.1 s sampling tick and 5 m/s² braking requires 4.25 m before clearance margin. The fixtures are designed for feasible avoidance using initial offsets and delayed crossing. Actual gap at first corridor entry or lead braking is site-dependent. A collision counts as failure without retrospective reclassification. TC-003 requires actual AEB, including full brake, zero throttle, measured deceleration and zero collision. An ACC-only stop fails the activation criterion. The pedestrian and cut-in cases require actual matched perception, an observable controller response to the fixture and collision avoidance.

All live tests require requested frame count, exact preceding source-frame identity, valid actuator ranges, no simultaneous positive throttle/brake, zero collisions and clean restoration with advancing asynchronous frames. Speed requires ≤2 km/h error in the final quarter, ≤10% overshoot and zero unintended AEB. Nominal slow-lead perception uses instance annotations, established detector confidence and IoU, 5–30 m range eligibility, matched denominator for distance validity, and confirmed tracks for longitudinal velocity. Gates are F1 ≥0.75, valid range ≥90%, longitudinal distance and velocity MAE ≤1.5. Slow-lead control must enter FOLLOWING with positive measured gap and measurable estimates. Fault trials require degraded or safe-stop by four ticks after injection onset (configured two-tick timeout plus two ticks), zero throttle and positive brake in degraded state, and healthy recovery after injection. Calibration and weather trials require complete usable diagnostic measurements as well as general collision and actuator safeguards. Nominal accuracy gates are reported for comparison and are not applied as degraded-scenario pass criteria. The system has no validated calibration-fault monitor. Latency P95 ≤100 ms is a separately traced target.

Implementation audit. The frozen perturbation tuple uses the second rotation component, which the local transform API defines as pitch. The table's yaw label is a documentation error. The 1, 3 and 5 degree pitch runs are retained. The established five-sensor synchronization gate is 99% complete bundles with exact frame identity.

## Supplemental cut-in sites

The first frozen cut-in site was blocked by a spawn-position collision during fixture setup. Keep the blocked row and every result from the original 27-run matrix. Three supplemental acceptance runs use the identical cut-in fixture, duration, thresholds and controller/perception settings with predeclared seeds 44, 45 and 46. Record these attempts in a separate batch, with separate reporting of the original matrix. They provide additional coverage and do not overwrite or reclassify the blocked trial.

# Phase 5B engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**PASS on the Phase 5B acceptance gates. Ready for approval.** Experiment A, with 32 LiDAR channels and 100,000 points/s, was the first density to pass development. The independent holdout yielded **163/164 valid ranges (99.39%)**, **0.167 m distance MAE**, and **0.040 m/s post-initialization relative longitudinal velocity MAE**. The fixed gates were 90%, 1.5 m and 1.5 m/s. **The 100 ms P95 freshness target remained unmet.** Phase 6 was not started.

## Root cause of the original failure

The preserved Phase 5 recording confirms a CARLA ray-cast LiDAR with 32 channels, 32,000 points/s, 10 Hz rotation, 0.1 s sensor tick, 360° horizontal FOV, −30° to +10° vertical FOV, and 50 m range. The mount was (0, 0, 2) m relative to the ego, with zero rotation. The recorded noise standard deviation and seed were 0. General drop-off was 0.45, intensity limit 0.8, zero-intensity drop-off 0.4, and atmospheric attenuation 0.004. These applied settings remained fixed except for point rate in Experiment A.

At baseline the horizontal budget is about 100 samples per channel per rotation, or 3.6° between nominal azimuth samples. Experiment A raises this to about 313 samples per channel per rotation, or 1.15°. Vertical spacing remains about 1.29° across 32 channels. The 90° camera sees only part of the LiDAR's 360° sweep, and the camera and LiDAR have different vertical fields and origins. Real returns depend on scene geometry and drop-off. On paired development scenes the mean actual return count rose from 1,569 to 4,915 per frame, and mean projected in-image points rose from 263 to 827.

The forensic replay rechecked the saved exact frame tags, projection, positive optical depth and original-image boxes using the Phase 3 transform and the applied mounts. The camera stayed at 640 × 480 and 90° horizontal FOV, with the Phase 3 pinhole model and CARLA-to-optical axes unchanged. The shared scene projection had no empty frame for any nominal match. The earliest failing stage was:

| Earliest outcome on original Phase 5 nominal observations | Count |
| --- | ---: |
| Eligible observations | 264 |
| No class-aware YOLO match | 86 |
| Fewer than three projected returns in the full matched box | 54 |
| Fell below three after box inset | 48 |
| Fell below three after exclusive point ownership | 8 |
| Fell below three after height filtering | 4 |
| Remaining returns split into unsupported depth bands | 9 |
| Supported band failed spread or robust support validation | 3 |
| Valid distance | 52 |

Sparse projection was the largest LiDAR-side loss. The inset and overlap policy also removed useful support. Detection matching independently accounted for 86 misses. The row-level [failure breakdown](../results/phase_5b_failure_breakdown.csv) includes scene, class, distance, box size, projected point counts and every stage, including ineligible and occluded labels in stress scenes. In the matched development comparison, A raised the fraction with at least three exclusive in-box returns from 50% to 100%. The denser stream met development and holdout accuracy gates without altering the estimator, enlarging boxes, weakening ownership, or reducing the three-point minimum. The original all-candidate mean error of 2.677 m also shows why accepting every in-box return would be unsafe for accuracy.

## Development, holdout and tracking

| Dataset/configuration | Eligible | Matched | Valid | Valid/matched | End-to-end coverage | Distance MAE |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Preserved Phase 5 baseline | 264 | 178 | 52 | 29.21% | 19.70% | 0.168 m |
| Phase 5B paired development baseline | 128 | 72 | 35 | 48.61% | 27.34% | 0.184 m |
| Phase 5B paired development A | 128 | 75 | 73 | 97.33% | 57.03% | 0.212 m |
| Independent holdout A | 166 | 164 | 163 | **99.39%** | **98.19%** | **0.167 m** |

Experiments B (32/200,000), C (64/200,000), and D (64/400,000) were **NOT RUN** under the predefined stop-on-success rule. Development A distance RMSE/P95 was 0.313/0.881 m. Independent holdout RMSE/P95 was 0.212/0.302 m. Development post-initialization Kalman MAE was 0.067 m/s at baseline (19 samples) and 0.134 m/s for A (44). Holdout A used 111 comparable samples and yielded 0.040 m/s Kalman MAE versus 0.616 m/s raw. These conditional results have different coverage and sample counts.

Holdout nominal support included 156 observations at 10–20 m (153 valid) and 10 at 20–30 m (all valid). The paired development set supplied near support at 5–10 m, with 12 of 13 matched at A. Holdout nominal accuracy was evaluated on cars. Separate holdout stress scenes included multiple cars, occlusion and a pedestrian, with an empty-road negative control. Nominal holdout used distinct scripted conditions from the development runs. Some stress templates and road sites were reused from Phase 5. These are controlled simulator trials.

Holdout confirmed fresh tracks covered 151 of 166 nominal observations (90.96%), with one identity switch, four fragments, 0.220 s mean time to confirmation and 0.162 m longitudinal position RMSE. Both recorded-stream camera and LiDAR suppression tests passed, including short-gap recovery and expiry. Actor metadata remained evaluation-only. At +2° yaw, valid-distance coverage fell to 87.20%; at +5° it fell to 26.83%. Lateral offsets of 0.02–0.20 m yielded 97.56–99.39% valid coverage. Nominal calibration was preserved.

## Latency, resources and simulator cleanup

The selected density achieved **35.38 unpaced results/s** and 3.51× real-time factor over 110/110 synchronized frames with zero drops. End-to-end P95 from source tick return to tracking completion was 186.24 ms, including 168.47 ms queue P95. GPU inference P95 was 18.88 ms, preprocessing 2.17 ms, postprocessing 2.50 ms, LiDAR projection 0.64 ms, association including foreground clustering 0.68 ms, and tracking 1.95 ms. Individual percentiles describe separate distributions and are not additive.

At constant density and nominal 10 Hz pacing, changing the in-flight window reduced queue delay:

| Further ticks before collecting | Complete | Queue P95 | Join P95 | End-to-end P95 |
| --- | ---: | ---: | ---: | ---: |
| 6 | 35/35 | 603.35 ms | 0.081 ms | 629.96 ms |
| 2 | 35/35 | 201.45 ms | 0.052 ms | 218.51 ms |
| 1 | 35/35 | 101.04 ms | 0.071 ms | **126.52 ms** |

The one-tick run averaged 9.97 source ticks/s over the evaluated interval, excluding warm-up and drain. No evaluated result arrived within 100 ms in any paced run. The additional tick dominated waiting even though RGB arrival was at most 16 ms after the source tick in the one-tick test. Callback lag is a signed host-clock quantity. Simulation measurement age and elapsed hardware processing are separate. Future control logic needs measurement timestamps, age limits and an explicit response to stale or predicted-only data. Visualization was excluded from benchmarking. Recording and label capture were timed separately in the capture runs.

The baseline and A development runs each recorded 128 frames, using 57,447,222 and 64,419,720 bytes. The 262-frame holdout used 131,088,613 bytes. All stayed under the 500 MiB cap in unique C: directories. The highest sampled system RAM was about 12.52 GiB, the lowest available RAM about 2.69 GiB, and the highest sampled GPU framebuffer use 3,820 MiB with at least 4,080 MiB free across reported runs. Samples are host-wide, include concurrent system activity, and are not continuous maxima. The resource guardrails were respected. Each run verified owned ego, road-user and sensor cleanup and restored its captured world settings. A later independent fresh snapshot found none of 165 checked actor IDs, but reported synchronous mode again. This later state was left untouched. The demo requires an idle asynchronous Town01 instance.

## Commands, evidence and demo

Ran `scripts.fusion_optimization experiment` through the dedicated `smart_vehicle` interpreter with `-X faulthandler -B` and scoped access to the approved C: data directory. Ran `scripts.fusion_optimization latency`, `scripts.fusion_diagnostics`, `pytest -q -p no:cacheprovider`, read-only CARLA snapshots, and PowerShell checks of checkpoint hash, result counts and recording sizes. **131 tests passed**, including all 128 prior tests. PyTorch CUDA tensor and NMS checks passed, and the existing YOLO11n checkpoint hash matched Phase 4.

Added the optimization and diagnostic scripts, regression tests, Phase 5B guide (local evidence), reports, and Phase 5B results. Extended Phase 5 entry points with optional timing, audit and pacing hooks and allowed the specified D validation cap. Prior configuration and prior validation evidence were preserved.

Before/after CARLA examples (local evidence) · [Point density](../results/phase_5b_point_density_comparison.png) · Coverage (local evidence) · Distance error (local evidence) · Latency (local evidence) · [Candidate table](../results/phase_5b_lidar_density_comparison.csv) · [Range and class metrics](../results/phase_5b_distance_metrics.csv) · [Latency breakdown](../results/phase_5b_latency_breakdown.csv) · Resource samples summary (local evidence)

With CARLA running on idle asynchronous Town01:

[Historical machine-local commands or console output omitted.]
Q or Escape exits the preview and unwinds the owned actors. The demo loads the validated point rate and one-tick pacing configuration, with a trailing spectator and RGB and LiDAR views. It has no actuation or keyboard driving. The full 120-second GUI run was not executed during this validation.

| Gate | Status |
| --- | --- |
| Holdout coverage ≥90%, distance MAE ≤1.5 m, velocity MAE ≤1.5 m/s | PASS |
| Persistent tracks, independent annotations and no runtime target leakage | PASS |
| Invalid range handling, camera and LiDAR loss, calibration sensitivity | PASS |
| Integrated live perception, resource guardrails, actor cleanup and per-run restoration | PASS |
| Tests and previous regressions | PASS |
| P95 under 100 ms, separate freshness target | FAIL |
| B, C, D after early selection and full 120-second GUI run | NOT RUN |

Pinhole lens assumptions, straight scripted motion, independent visibility-label limitations, and the lack of physical or closed-loop validation remain. Phase 5B awaits explicit approval.

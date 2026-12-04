# Phase 7D bounded investigation and release assessment

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**Full autonomous driving acceptance: FAIL.** The occupancy experiment provides no independently validated clear-corridor decision. CAUTION remains unchanged. The steering candidate is not promoted. Nominal fusion coverage and the 100 ms latency target remain unmet. No final Phase 7D demonstration, stopping-vehicle AEB acceptance or road-to-road cut-in acceptance was run.

**Research-oriented simulation prototype: suitable for publication with explicit limitations.** Publish the simulator setup, reproducible commands, verified capabilities and failed acceptance outcomes together. The project demonstrates a bounded perception, fusion, tracking and control pipeline in CARLA. The evidence is insufficient for general driving safety, production readiness or certification.

## Checkpoint and verification

The 14:04 checkpoint already contained occupancy replay, a 65-frame Town01 pedestrian fixture, the junction replay and a plotted confusion matrix. This resumption verified the evidence, completed the breakdowns and ran regression offline. CARLA was stopped throughout the resumed work. The checkpoint fixture recorded zero collisions and verified advancing asynchronous Town01 frames with no dynamic actors after cleanup. Its measured minimum available RAM was 2.53 GiB and minimum free VRAM was 4,767 MiB.

## Corridor occupancy and CAUTION

The confusion matrix uses 327 fresh holdout frames from ten captures. A separate geometric overlap implementation rechecked 262 archived labels against the original same-frame actor cuboids. The 65 live labels were cross-checked against the saved frame-aligned observer and telemetry. Their raw cuboids were not retained, which prevents geometric recomputation of the live labels. Development and holdout recordings use different capture directories. Adjacent frames within a capture are correlated.

| Independent reference | OCCUPIED | OBSERVED_CLEAR | UNKNOWN |
| --- | ---: | ---: | ---: |
| Occupied | 94 | 0 | 79 |
| Scripted-actor clear | 1 | 0 | 153 |
| Unknown | 0 | 0 | 0 |

Occupied-frame recall was **54.3%** and the overall UNKNOWN rate was **70.9%**. The pedestrian fixture flagged 15 of 16 occupied pedestrian frames. The archived occlusion scene flagged its 24 occupied frames, which validates neither visibility behind the near actor nor isolated unobserved space. All 66 deliberate missing/stale examples returned UNKNOWN. There were zero false clears because the estimator never emits clear. One occupied estimate disagreed with the scripted-actor-clear reference, which does not exclude static roadside material. The reference labels do not certify a fully observed empty corridor. Sensor range and occlusion still prevent clearance from being inferred from absent returns. P50/P95/P99 saved estimator runtime was 0.34/0.56/0.89 ms, separate from source-to-command latency.

The CAUTION export links 22 archived stop episodes and 16 new holdout frames with a central unavailable-range box. Seven of those 16 had an independently labeled actor in the corridor. The estimator marked four of the 16 occupied and 12 UNKNOWN. This makes a blanket release on unavailable range unsupported. Phase 7C stop durations and recovery limitations remain applicable.

## Junction lane evaluation

The four seed-47 development samples at frames 698571–698574 were assigned by the original nearest-lane audit to road 304 lane 1 or road 296 lane -1 with heading errors of 114–127° in magnitude. The reconstructed progress-local route assigned all four to road 284 lane -1 with heading errors of 2.9–5.9° and positive sampled margins of 0.654–0.667 m. The five disputed samples in the original seed-47 run similarly had compatible route headings and positive margins. The direction mismatch is confirmed and the original values are preserved.

| Saved route | Original RMSE / peak m | Route RMSE / peak m | Original negative samples | Route negative samples |
| --- | --- | --- | ---: | ---: |
| Seed 42 | 0.193 / 0.628 | 0.191 / 0.625 | 0 | 17 |
| Seed 43 | 0.213 / 0.832 | 0.211 / 0.823 | 0 | 16 |
| Seed 47 | 0.161 / 0.511 | 0.166 / 0.504 | 5 | 15 |
| Shorter lookahead, seed 43 | 0.166 / 0.642 | 0.165 / 0.636 | 0 | 16 |
| Shorter lookahead, seed 47 | 0.123 / 0.367 | 0.125 / 0.363 | 4 | 15 |

All 79 route-negative samples occurred within the first 0.502 m of the reconstructed center path. That path begins at the spawn, truncating the centerline available for projecting the rear footprint. These start-boundary margins remain in the CSV and are inconclusive. No negative route sample occurred beyond that start neighborhood, and the archived sidewalk observations were preserved. The direction-compatible evaluator resolves the disputed association locally but does not certify full-route footprint containment. Before promoting the steering candidate, an independent evaluation would need upstream lane geometry at spawn and a swept polygon check. The baseline seed-43 peak remains above 0.75 m.

## Fusion, latency and release boundaries

Seed 47 had 119 eligible references, 116 accepted detection matches and 77 valid ranges. This is **66.4% matched coverage** and **64.7% end-to-end coverage**. The breakdown independently matches all 42 invalid or unmatched outcomes to the saved diagnostics. Of the 39 matched invalid ranges, 26 first failed the box inset, six had too few points in the full projected box, five failed the height filter and two failed clustering or quality checks. Three other eligible references lacked an accepted match. The logs cannot separate below-threshold detections from absent or unmatched detections. Box inset removal was previously screened and did not improve nominal holdout coverage. No perception setting or validity rule was changed. The Phase 7C exact Phase 5B holdout replay remains applicable.

| Capability or gate | Result |
| --- | --- |
| CARLA acquisition, exact-frame fusion, holdout distance and tracking, and tests | Validated under recorded configurations |
| Custom cruise, adaptive following, waypoint steering and live full-screen display | Validated on specific recorded fixtures |
| Pedestrian AEB | Validated on earlier cross-site simulation fixtures |
| Camera and LiDAR degraded response | Six revised-protocol passes retained, alongside six original whole-trace synchronization failures |
| Safe OBSERVED_CLEAR, CAUTION release and full-route containment | Not independently validated |
| Seed-47 90% valid-range gate | FAIL |
| 100 ms latency target | FAIL, retained Phase 7C P95 120.5–132.0 ms |
| Stopping-vehicle cross-site AEB and valid road-to-road cut-in | Unvalidated |
| New 120-second final demonstration | NOT RUN, prerequisite gates did not pass |

The bounded future work is a single predeclared offline evaluation of near-field coverage with an independent static/dynamic occupancy reference, including occlusion and missing rays. Treat a failure to validate clearing as a release-scope decision. Separately, add upstream lane geometry and swept footprint reference before promoting the alternate lookahead. No further iteration was started.

## Best reproducible demonstration

Use Phase 7B seed 42. The saved run completed 1,200 ticks over 120 simulated seconds, traveled 180.5 m, moved for 44.4% of the run and stopped for up to 24.0 seconds. It recorded zero collisions, zero sampled sidewalk overlap and zero sampled outside-footprint frames under its then-current evaluator. Lane RMSE was 0.229 m and peak lateral deviation was 0.651 m. Full-screen, F11 and Escape were verified. This showcase displays actual sensor views and control behavior, including its prolonged CAUTION limitation. It does not establish continuous autonomy acceptance.

With one CARLA instance already running, idle and asynchronous on Town01:

[Historical machine-local commands or console output omitted.]
## Reproduction and evidence

The resumed commands were `conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider` and `conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7d_finalize`. **156 tests passed**, including all 152 prior tests and four Phase 7D tests. The finalizer reads the saved results without simulator access. Existing checkpoint data, plots and earlier evidence were preserved.

[Occupancy confusion matrix](../results/phase_7d_occupancy_confusion_matrix.png) · Occupancy data (local evidence) · [CAUTION analysis](../results/phase_7d_caution_analysis.csv) · [Junction evidence](../results/phase_7d_junction_evaluation.csv) · [Fusion breakdown](../results/phase_7d_fusion_failure_breakdown.csv) · [Frozen protocol](../docs/phase_7d_corridor_occupancy.md)

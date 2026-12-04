# Phase 10A root cause investigation for v1.1.0

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**The leading operational problem is repeated unavailable-range corridor evidence.** The available logs show why CAUTION engages and why it can persist. They do not establish that its stops are safe to suppress. The first candidate should be bounded offline association with independent foreground scoring and a route-aware lane evaluator. Existing safety logic remains unchanged.

## Verified baseline and scope

The working branch is `main`, which matched its local `origin/main` tracking ref. HEAD and the peeled annotated `v1.0.0` tag both resolved to `281d3b4030323fc32b6473828af657f87bc29766`. The tracked tree was clean and 642 untracked evidence or working files were present before these deliverables. No remote fetch was needed for this local audit. The only local branch was main. The proposed development branch is `development/v1.1.0-autonomous-driving`, based on the verified tag. Owner approval is required before creating or switching to it.

The existing suite returned **156 passed**. I reran the archived Phase 5B holdout offline with artifact writes disabled. Primary distance, velocity and tracking summaries matched exactly. The nine holdout capture directories and reference frame counts were also checked. CARLA was not required. No implementation, thresholds, branches, commits, tags or remote refs were changed.

| Verified finding | Result and scope |
| --- | --- |
| Phase 5B registered recorded nominal holdout | 163/164 valid matched ranges (99.39%), distance MAE 0.167 m, post-initialization longitudinal relative velocity MAE 0.040 m/s over 111 samples |
| Phase 7B seed 42 full-screen live fixture | 180.5 m over 120 simulated seconds, zero recorded collisions, 44.4% moving and a 24.0 s longest stop |
| Phase 7D preserved Phase 7C seed-47 live following | 77/116 valid matched ranges (66.4%), 77/119 eligible end-to-end (64.7%) |
| Phase 7D positive-only occupancy holdout | 94/173 independently labeled occupied frames flagged, 79 UNKNOWN and zero OBSERVED_CLEAR outputs |
| Phase 7C retained latency | P95 120.5–132.0 ms against 100 ms. Full acceptance remains failed |

[Phase 5B holdout](phase_5b_validation.md) · [Phase 7B demonstration](phase_7b_validation.md) · [Phase 7D closure](phase_7d_validation.md)

## CAUTION mechanism and frequency

The runtime joins exact-frame RGB and LiDAR. YOLO returns an image box and class. Calibrated LiDAR projection supplies candidate pixels. Inset, exclusive ownership, height and depth-cluster gates can reduce support below three returns, leaving an invalid fused range. Tracking uses valid observations for updates and marks extrapolations as predicted-only. Lead selection checks age, geometry and freshness. Separately, the live runner marks the corridor unresolved if an invalid fused box overlaps the central 39–61% RGB strip or a predicted-only track within 35 m intersects the geometric corridor. The central-strip test establishes image position, not metric occupancy.

In the healthy branch, AEB and its hold take priority. Otherwise an unresolved corridor requests CAUTION, target speed zero, zero throttle and 0.24 brake with the recorded configuration. Once a healthy frame has neither unresolved predicate and emergency hold is inactive, the controller re-enters CRUISE or FOLLOWING. Throttle may take longer to return due to acceleration slew. Missing or stale perception takes a separate timed path to DEGRADED or SAFE_STOP. Recurring observations explain continuous CAUTION episodes without a permanent state-machine latch.

| Trace | Unresolved CAUTION ticks / duration | Unresolved episodes | Longest continuous unresolved state | Separate health/age CAUTION ticks |
| --- | ---: | ---: | ---: | ---: |
| Phase 7B showcase seed 42 | 409 / 40.9 s | 84 | 11.8 s | 3 |
| Phase 7B alternate seed 43 | 729 / 72.9 s | 46 | 29.5 s | 3 |
| Phase 7C empty smoke seed 42 | 63 / 6.3 s | 5 | 5.9 s | 1 |
| Phase 7C traffic diagnostic seed 42 | 180 / 18.0 s | 44 | 1.8 s | 1 |
| Phase 7C traffic diagnostic seed 43 | 360 / 36.0 s | 25 | 24.9 s | 1 |

These are state durations, separate from stationary episodes. Across the eight Phase 7C diagnostic traces in the export, 671 unresolved frames were auditable by predicate. **576** were image-only, **84** had both predicates and **11** were predicted-only. The older two demo traces lacked per-object logging, so their 1,138 unresolved frames remain unattributed between those predicates. A representative smoke frame, 622331, had a YOLO person box at x 376.6–385.0 and y 205.9–229.1, confidence 0.325, two points both before and after inset, none after height and no valid distance or track. The source observation age was 0.10 s and brake was 0.24. No scripted traffic was present in that fixture. The frame cannot establish whether this was distant scenery, a false detection or an unmodeled physical obstacle.

The archived traffic screenshot shows a real unavailable-range car. Separately, seven of 16 Phase 7D unavailable-range holdout frames contained a labeled corridor actor. Those cases show genuine hazards can share the failure mode. The saved scripted actor longitudinal gap never identifies which individual detection activated CAUTION. The occupancy experiment emitted no clear decisions and does not support release under uncertainty. Near-field visibility, object-to-reference attribution and static clutter labels are missing for many historical frames. [Frame breakdown](../results/phase_10a_caution_breakdown.csv) · Traffic frame (local evidence)

## Seed-47 camera–LiDAR association

The per-frame audit and saved label table agree on 42 failed eligible observations, including 39 matched but invalid. The first documented stages were **26 box inset, six fewer than three full-box points, five height rejection, two clustering or quality rejection**, plus **three without an accepted match**. There were no first-stage exclusive ownership failures in this seed. The 26 inset failures had 3–8 projected points in the full box and only one or two after inset. This is loss at the validity boundary. It does not show that every removed return belonged to the object. Full-box replay on the Phase 5B nominal holdout decreased valid matched ranges from 163/164 to 162/164.

The fixed 8% inset is sensitive to narrow or partially truncated pixel boxes and can erase sparse returns from a 32-channel sensor. Depth clusters can be contaminated by background, in particular if an expansion crosses a silhouette. Distance, per-box geometry and occlusion can affect these outcomes; the saved seed-47 failure rows lack per-object absolute distance, pixel dimensions, raw cloud and occlusion labels needed to quantify those effects frame by frame. Phase 7B paired calibration showed large sensitivity at ±5°, but no evidence ties that perturbation to the nominal seed-47 failure. Exact-frame source identity is retained in the audited rows. An accepted 32-channel, 100,000 points/s configuration does not guarantee foreground coverage. Neither track prediction nor an existing track ID repairs invalid fresh range.

The failure CSV preserves first-stage counts, synchronized status, selected support and original evidence paths. The improvement plan ranks adaptive inset plus robust depth rejection ahead of more complex perception changes and defines safety checks for newly admitted estimates. Fusion breakdown (local evidence) · Prior full-box replay (local evidence)

## Steering, junctions and containment

The old seed-42 baseline reproduced inside-curve drift and 38 sampled sidewalk overlaps, reduced to zero in Phase 7B with denser, interpolated map-assisted pursuit. Spawn center was initially inside the designated lane. Phase 7C alternate seed 43 still reached 0.832 m peak before development cap 2.45 m reduced it to 0.642 m. The earlier 0.834 m alternate peak occurred on road 201 lane -1 at 4.565 m/s, heading error −9.368° and steering +0.352, below saturation. That supports a turn tracking shortfall, without isolating preview, gain or steering dynamics.

Four seed-47 development samples were originally assigned to crossing or opposing lane candidates with 114–127° heading disagreement. Progress-local reconstruction assigned them to road 284 lane -1 with compatible headings and 0.654–0.667 m positive sampled margins. The corrected path lacked upstream geometry at spawn, causing 79 negative margins within the first 0.502 m across the five traces. It does not certify a continuous swept footprint. Preserve both metrics and first fix the scoring reference. The existing continuous pursuit already adjusts lookahead with speed. Stanley offers explicit cross-track and heading feedback, but requires reliable route projection and low-speed tuning. There is no evidence to prefer that replacement over a corrected evaluator and one controlled lookahead ablation. [Junction replay](../results/phase_7d_junction_evaluation.csv)

## ACC, AEB and scenario validity

Phase 6B site 42 separately demonstrated two genuine stationary-lead activations starting at 4.44 and 4.92 m/s, with zero collisions and minimum gaps of 3.24 and 3.71 m. Prior pedestrian activation on multiple sites remains valid for those fixtures. Phase 7B stopping-lead acceptance runs instead realized roughly 1.62 m/s against 4.5 m/s requested. The development initialization moved that to approximately 1.74 m/s without activating AEB. Collision-free avoidance at these actual speeds does not exercise the intended braking envelope. A low realized approach is confirmed; the mechanism behind initialization behavior and the relative roles of ACC, CAUTION and perception at intended speeds remain unresolved. Future fixtures should use closed-loop lead-in with measured speed, gap and fresh perception before releasing the hazard. No forced AEB or disabled ACC is acceptable.

All three configured cut-in target spawn centers were on sidewalks. CARLA rejected seed 42 at spawn, and the other two successful spawns still do not qualify. The Town01 audit found zero non-junction adjacent same-direction lane pairs at 2 m sampling. A valid lane pair and continuous fixture-only merge are preconditions for integrated acceptance. The previous Town04_Opt transition timed out and the simulator exited. No alternative map was attempted during this phase. The acceptance proposal specifies measured feasibility, independent labels and stimulus-specific outcomes. [Phase 6B evidence](phase_6b_validation.md) · Town01 topology (local evidence)

## Latency diagnosis

Example Phase 7C seed-42 traffic diagnostic, 480 rows:

| Component | Saved wall-clock statistic |
| --- | ---: |
| Source tick return to command P95 | 129.12 ms |
| Queue / deliberately paced predecessor step P95 | 101.24 ms |
| Exact-frame join P95 | 0.05 ms |
| RGB conversion P95 | 0.23 ms |
| YOLO preprocessing / GPU inference / postprocess including NMS P95 | 4.64 / 19.27 / 3.63 ms |
| Projection / association / tracking P95 | 0.70 / 0.48 / 1.44 ms |
| Controller including lead selection / command submission P95 | 0.61 / 0.05 ms |
| Mean callback delay relative to tick return (RGB / LiDAR) | 5.70 / 1.63 ms |

These overlapping percentiles are not additive. Simulation age of a typical source at command was 0.10 s and is separate from wall-clock scheduling. Sensor acquisition before tick return is not separately isolated. The decode timer often logged zero at its coarse resolution. Copy cost, NMS and lead selection were not independently isolated. This scored diagnostic had no GUI or raw recording write in the measured command span. Phase 6B capped full-screen rendering measured 76.43 ms P95 per rendered update in its separate 120-second configuration; GUI is synchronous after command application and can delay later ticks. Recording and disk I/O must be measured in an explicit matched workload before attributing bottlenecks. The existing paced wait dominates, and trimming a sub-millisecond association stage cannot reliably meet 100 ms by itself. Timing series (local evidence) · [Dashboard profiling](../results/phase_6b_latency_profile.csv)

## Phase 10B recommendation

Start with the narrow offline diagnostics, adaptive inset screen and route-oracle fix. Retain current CAUTION and the existing sensor-quality settings. Budget roughly two-and-a-half to four working days for offline work and staged independent validation, subject to fixture availability. Before live work, obtain approval, verify RAM/VRAM and begin on a single idle Town01 instance with the previous DX11 Low 640 × 480 recovery profile. No live run was essential for Phase 10A.

Ranked strategies and resource plan (local evidence) · Proposed acceptance freeze (local evidence) · Machine-readable analysis (local evidence)


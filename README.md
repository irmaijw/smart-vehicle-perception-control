# Smart Vehicle Perception, Sensor Fusion & Control System

智慧車輛環境感知、感測器融合與控制系統

A simulation research prototype for studying how synchronized camera and LiDAR observations become tracked objects, speed and steering commands, and conservative responses to missing information. It uses CARLA Town01 and custom closed-loop ego control. **v1.1.0 validates offline control improvements. Integrated live acceptance remains unmet. This software is not intended for production automotive safety use.** [Release notes](RELEASE_v1.1.0.md)

![Bird’s-eye plot derived from Phase 5B recorded LiDAR](results/phase_5b_bird_eye_view.png)

*Original engineering visualization of Phase 5B recorded LiDAR. The full-screen CARLA screenshot set is retained in the local evidence archive pending media-rights review.*

## System architecture

```mermaid
flowchart LR
  S["CARLA RGB, LiDAR, GNSS, IMU and collision events"] --> J["Bounded exact-frame synchronization"]
  J --> P["YOLO11n, calibrated LiDAR projection and association"]
  P --> T["Multi-object Kalman tracking"]
  T --> C["PI speed, ACC, AEB and waypoint steering"]
  M["Map waypoints and ego state"] --> C
  C --> A["CARLA ego actuators"]
  A --> S
  T --> D["Live dashboard"]
  C --> D
  G["Simulator references"] -. evaluation only .-> E["Scoring and traceability"]
```

- **Acquisition and calibration** use a 0.1 s synchronous tick, bounded callback buffers, exact frame IDs, pinhole projection and explicit CARLA-to-optical axis conversion.
- **Perception and tracking** use GPU YOLO11n and a fixed camera–LiDAR calibration. Association needs at least three valid foreground returns. Tracks report measurement age and distinguish fresh from predicted-only state.
- **Control and fault handling** use a PI speed loop, adaptive cruise control (ACC), automatic emergency braking (AEB) and map-assisted waypoint pursuit. Missing or unresolved corridor evidence can trigger CAUTION, degraded response or safe stop. The experimental occupancy estimator has no control authority.

## Engineering Results: Successes, Failures & Lessons Learned

These gates belong to separate experiments. Historical live CARLA, recorded replay and simplified offline control have different evidence boundaries. See the [engineering journey](docs/engineering_journey.md), [successes and failures](docs/successes_and_failures.md), and [evidence index](docs/engineering_evidence_index.md).

| Engineering component | Acceptance criterion | Measured result | Status | Interpretation and evidence |
|---|---|---|---|---|
| Historical synchronous acquisition | ≥99% complete nominal bundles with exact IDs and timestamp tolerance | 100/100 captured and replayed; 0.0 s maximum measured timestamp error | PASS | Five-sensor lifecycle, bounded buffers and cleanup in the historical Town01 fixture. [Phase 2](reports/phase_2_validation.md) |
| Camera intrinsics | Validate the 640 × 480, 90° pinhole matrix | Nominal focal lengths 320 px and principal point (320, 240) | PASS | Configured simulator intrinsics. [Calibration](docs/sensor_calibration.md) |
| Camera/LiDAR extrinsics | Synthetic clean held-out RMSE ≤2 px under nominal noise and outliers | 18/18 recoveries; worst 0.321 px with 1 px noise and 0.360 px with 20% outliers | PASS | Synthetic PnP and independent mount/world checks. [Phase 3](reports/phase_3_validation.md) |
| LiDAR-to-camera projection | Independent pixel agreement within 0.1 px and 100 recorded frames | NumPy vs. OpenCV max difference 1.71 × 10⁻¹³ px; 100 frames projected | PASS | Explicit handedness and transform direction. [Projection data](results/phase_3_projection_metrics.csv) |
| YOLO11n | Nominal micro F1 ≥0.75 at IoU ≥0.50 | **0.843** at confidence 0.25 | PASS | Separate stress groups included side entry F1 0.303. [Detection report](reports/phase_4_validation.md) |
| Initial distance coverage | ≥90% valid among matched detections | 52/178 (29.21%) matched; 52/264 (19.70%) end-to-end | FAIL | Too few exclusive in-box returns was the largest LiDAR-side loss. [Failure breakdown](results/phase_5b_failure_breakdown.csv) |
| Phase 5B fusion | Holdout valid/matched ≥90% | **163/164 (99.39%)** matched; **163/166 (98.19%)** end-to-end | PASS | Increase from 32,000 to 100,000 points/s with unchanged three-return minimum. [Density study](reports/phase_5b_validation.md) |
| Distance estimation | Holdout distance MAE ≤1.5 m | **0.167 m** on valid nominal ranges | PASS | Conditional error and coverage use different denominators. [Distance metrics](results/phase_5b_distance_metrics.csv) |
| Kalman tracking | Persistent tracks, fresh measurement updates and bounded gap handling | 151/166 fresh coverage (90.96%), one ID switch and four fragments | PASS | Recorded holdout and interruption checks. [Tracking data](results/phase_5b_tracking_metrics.csv) |
| Relative velocity | Post-initialization longitudinal MAE ≤1.5 m/s | **0.040 m/s**, 111 comparable samples | PASS | Recorded nominal holdout. [Velocity data](results/phase_5b_velocity_metrics.csv) |
| ACC and lane containment | Stable following and qualified full-route footprint/cut-in tests | Offline slower-lead minimum gaps 6.87 / 7.47 m; full-route and cut-in validation open | PARTIAL | Direction compatibility and clipped geometry limited the lane claim; sidewalk starts invalidated cut-ins. [Acceptance analysis](reports/phase_7d_validation.md) |
| AEB activation | Trigger full braking in declared hazard fixtures | Historical same-site activations; close offline fixture reached full brake; four other offline activation gates failed | PARTIAL | Collision-free stopping and activation are separate outcomes. [Live AEB](reports/phase_6b_validation.md) · [Offline results](reports/phase_10c2_offline_control_validation.md) |
| Offline cruise PI | ≤2 km/h steady-state error and ≤10% overshoot | **13.29% → 1.81%** development; **13.54% → 2.54%** holdout | PASS | Releasing positive integral at target reduced modeled overshoot. [Speed plot](results/phase_10c2_speed_tracking.png) |
| Stale measurement safety | Zero unsafe commands on stale-range inputs in scored fixtures | **79 → 0** across development and holdout | PASS | Still treats unresolved range conservatively. [Scenarios](results/phase_10c2_scenario_validation.csv) |
| Brake-priority arbitration | Zero simultaneous throttle and brake at the command boundary | Conflicting **0.40 / 0.60 → 0.00 / 0.60** | PASS | Actual application boundary tested with a mocked actuator sink. [Reproduction](reports/phase_10d_final_validation.md) |
| Deterministic longitudinal harness | Frozen fixtures, independent scoring and no collisions in the evaluated feasible scenarios | Passes **5/9 → 7/9** development and **2/6 → 4/6** holdout; zero modeled collisions in either arm | PASS | Harness and scoped improvements passed verification. Four activation failures remained in the scenario totals. [Model and outcomes](reports/phase_10c2_offline_control_validation.md) |
| Current sync RGB recovery | Reproduce original consecutive synchronized acquisitions | Recurrent synchronous tick stalls, including a corrected 120 s attempt | BLOCKED | Metadata-only, resolution, postprocessing and clean installation attempts did not restore it. [Recovery evidence](docs/successes_and_failures.md#bounded-carla-recovery) |
| Alternative CARLA startup | Local 0.9.15 process reaches world RPC | Windows Code Integrity blocked `ChronoEngine.dll` before RPC | BLOCKED | Windows security settings remained in force. [Blocker report](reports/phase_10c1_carla015_startup_failure.md) |
| Scheduled asynchronous pairing | Exact pairs in all 30 independently scheduled bins | 42 RGB, 39 LiDAR, both valid in all bins; **0/30** exact pairs and 60 expired entries | FAIL | World advanced; cleanup and settings restoration passed. Pairing mechanism remains unresolved. [Telemetry](results/phase_10c1_scheduled_availability_summary.json) |
| Real-time latency | Source-to-command P95 ≤100 ms | Historical retained live P95 **120.5–132.0 ms** | FAIL | Component timings do not include all live scheduling and actuation. [Traceability](results/phase_10d_requirements_traceability.csv) |
| Full integrated autonomy | All required perception, scenario, containment and safety gates | Sustained CAUTION, unresolved synchronization and incomplete scenario validation | FAIL | The offline model does not establish integrated CARLA or real-vehicle behavior. [Phase 7D](reports/phase_7d_validation.md) |
| Regression and reproduction | Passing suite on each stated tree and exact deterministic replay | **161** release-tree and **240** development tests; **30/30** scenario rows and two actuator probes reproduced exactly | PASS | Phase 5B exact re-evaluation also passed with private recordings. [Publication verification](reports/phase_10e_publication.md) |

[Speed tracking](results/phase_10c2_speed_tracking.png) · [ACC gap](results/phase_10c2_acc_following.png) · [Offline AEB](results/phase_10c2_aeb_response.png) · [Sensor interruption](results/phase_10c2_sensor_interruption.png) · [Lessons learned](docs/lessons_learned.md)

## Reproduce on Windows

The measured platform used an AMD Ryzen 9 8940HX, 15.21 GiB usable RAM and an RTX 5060 Laptop GPU with 8,151 MiB VRAM. These are reference specifications. Lower hardware limits were not characterized. Use Windows x64, CARLA server and Python API 0.9.16, Python 3.11, CUDA-enabled PyTorch 2.7.1 / torchvision 0.22.1 (cu128), and Ultralytics 8.4.225 in the `smart_vehicle` environment. See [installation, model checksum and startup instructions](docs/reproduction_guide.md).

For the offline harness, use a Git clone containing the v1.0.0 baseline commit. The harness uses the installed CARLA Python client for the actuator probe. It does not start the simulator or load model weights.

```powershell
conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_10c2_offline_control
```

For the historical showcase command, use one idle CARLA server on Town01. Live sensor synchronization issues may prevent reproduction on the current setup.

```powershell
# Run from the root of your local project checkout.
conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7b_live "p8portfolio$(Get-Date -Format yyyyMMddHHmmss)" --mode demo --correct-steering --demo-seed 42
```

The dashboard opens full-screen. **F11** toggles display mode. **Q** or **Escape** exits. The command produces separate tagged evidence and is a showcase rather than a new acceptance test.

```powershell
conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider
```

## Limitations and next research steps

Scheduled asynchronous acquisition delivered both streams in all 30 bins but yielded 0/30 exact pairs. Live exact-frame synchronization, fixed 0.1-second asynchronous stepping, integrated autonomous acceptance and the 100 ms source-to-command P95 target remain unmet. Four offline AEB activation gates failed. Offline model results are limited to the reported fixtures, and real-vehicle behavior has not been validated.

CAUTION can stop the ego for an extended period when range is unavailable. The Phase 7D estimator never produced independently verified free-space evidence, so CAUTION behavior was retained. Full-route swept footprint containment remains unresolved. Cross-site stopping-vehicle AEB and road-to-road cut-in acceptance remain unverified. Earlier pedestrian AEB evidence applies to its specific fixtures. Priorities are independent near-field visibility reference, route-associated swept footprint evaluation and matched scenario coverage audits. [Known limitations](docs/known_limitations.md)

## Repository and evidence

| Path | Contents |
| --- | --- |
| `src/`, `configs/` | Validated implementation and configuration |
| `scripts/`, `tests/` | Simulator runners, replay, analysis and regression |
| `docs/` | Architecture, calibration, perception, control, reproducibility and portfolio materials |
| `reports/`, `results/` | Summary reports, telemetry and actual images and plots |

Read [architecture](docs/system_architecture.md), [calibration](docs/sensor_calibration.md), [perception and fusion](docs/perception_and_fusion.md), or [control](docs/vehicle_control.md). See [reproduction and backup boundaries](docs/reproduction_and_backup.md), [future research](docs/future_work.md), the [interview guide](docs/interview_guide.md) and [bilingual CV entries](docs/resume_entries.md).

CARLA, Unreal Engine, Ultralytics YOLO and PyTorch are third-party dependencies. Download simulator and model assets from their maintainers. Raw recordings live outside the source tree. Copyright © 2026 irmaijw. Original project code is licensed under [GNU AGPL-3.0](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for model provenance and separate terms. Fresh installation and a new live showcase were not performed during release preparation. The public repository destination is [smart-vehicle-perception-control](https://github.com/irmaijw/smart-vehicle-perception-control).


# Autonomous Vehicle Perception, Sensor Fusion & Control System

智慧車輛環境感知、感測器融合與控制系統

A simulation research prototype for studying how synchronized camera and LiDAR observations become tracked objects, speed and steering commands, and conservative responses to missing information. It uses CARLA Town01 and custom closed-loop ego control. **Full autonomous-driving acceptance failed. This is a research portfolio, not a production-ready autonomous driving system. No real-vehicle validation, production safety certification or real hardware calibration is claimed.**

![Bird?s-eye plot derived from Phase 5B recorded LiDAR](results/phase_5b_bird_eye_view.png)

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

## Verified evidence

| Protocol | Result |
| --- | --- |
| Current automated regression suite | 156 passed |
| Phase 2 live acquisition | 100/100 evaluated synchronized bundles |
| Phase 3 controlled synthetic extrinsic recovery | 18 trials. Worst clean held-out reprojection RMSE 0.321 px for the 1 px Gaussian-noise condition |
| Phase 4 controlled Town01 nominal YOLO evaluation | Micro F1 0.843 at confidence 0.25 and IoU ≥0.50 |
| Phase 5B recorded nominal holdout replay | 163/164 valid matched ranges (99.39%). Distance MAE 0.167 m. Post-initialization longitudinal relative velocity MAE 0.040 m/s on 111 samples |
| Phase 7B live dashboard, seed 42 | 180.5 m over 120 simulated seconds, zero recorded collisions, 44.4% moving time and a 24.0 s longest stop |
| Phase 7D retained seed-47 following evidence | 77/116 valid matched ranges (66.4%), below 90% |
| Phase 7D bounded occupancy holdout | 94/173 occupied frames flagged; 79 UNKNOWN; no OBSERVED_CLEAR outputs |
| Phase 7D retained Phase 7C latency | P95 source-to-command 120.5–132.0 ms, above 100 ms |

These are separate experiments with different denominators and configurations. The [validation index and visual gallery](docs/testing_and_validation.md) trace each result to its source.

## Reproduce on Windows

The measured platform used an AMD Ryzen 9 8940HX, 15.21 GiB usable RAM and an RTX 5060 Laptop GPU with 8,151 MiB VRAM. These are reference specifications. Lower hardware limits were not characterized. Use Windows x64, CARLA server and Python API 0.9.16, Python 3.11, CUDA-enabled PyTorch 2.7.1 / torchvision 0.22.1 (cu128), and Ultralytics 8.4.225 in the `smart_vehicle` environment. See [installation, model checksum and startup instructions](docs/reproduction_guide.md).

Once one CARLA server is idle and asynchronous on Town01, run the saved showcase configuration:

```powershell
# Run from the root of your local project checkout.
conda run -n smart_vehicle --no-capture-output python -B -m scripts.phase_7b_live "p8portfolio$(Get-Date -Format yyyyMMddHHmmss)" --mode demo --correct-steering --demo-seed 42
```

The dashboard opens full-screen. **F11** toggles display mode. **Q** or **Escape** exits. The command produces separate tagged evidence and is a showcase rather than a new acceptance test.

```powershell
conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider
```

## Limitations and next research steps

CAUTION can stop the ego for an extended period when range is unavailable. The Phase 7D estimator never produced independently verified free-space evidence, so CAUTION behavior was retained. Full-route swept footprint containment remains unresolved. Cross-site stopping-vehicle AEB and road-to-road cut-in acceptance remain unverified. Earlier pedestrian AEB evidence applies to its specific fixtures. Priorities are independent near-field visibility reference, route-associated swept footprint evaluation and matched scenario coverage audits. [Known limitations](docs/known_limitations.md)

## Repository and evidence

| Path | Contents |
| --- | --- |
| `src/`, `configs/` | Validated implementation and configuration |
| `scripts/`, `tests/` | Simulator runners, replay, analysis and regression |
| `docs/` | Architecture, calibration, perception, control, reproducibility and portfolio materials |
| `reports/`, `results/` | Summary reports, telemetry and actual images and plots |

Read [architecture](docs/system_architecture.md), [calibration](docs/sensor_calibration.md), [perception and fusion](docs/perception_and_fusion.md), or [control](docs/vehicle_control.md). See the [interview guide](docs/interview_guide.md) and [bilingual CV entries](docs/resume_entries.md).

CARLA, Unreal Engine, Ultralytics YOLO and PyTorch are third-party dependencies. Download simulator and model assets from their maintainers. Raw recordings live outside the source tree. Copyright ? 2026 irmaijw. Original project code is licensed under [GNU AGPL-3.0](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for model provenance and separate terms. Fresh installation and a new live showcase were not performed during release preparation. The public repository destination is [smart-vehicle-perception-control](https://github.com/irmaijw/smart-vehicle-perception-control).

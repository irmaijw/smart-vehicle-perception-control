# Phase 10C.1 known-good acquisition recovery

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

## Experiment C evidence

Run `rgbC20261204065842eb695d4b` used forced DX11 and the metadata-only RGB callback. CARLA client and server both reported 0.9.16. Startup observed advancing Town10HD_Opt snapshots, then Town01 after the bounded transition. A_async, B_sync_empty, and C_ego each passed 30 measured observations or ticks. D_rgb completed eight acquisition ticks and then failed in `world.tick(8.0)` at zero-based index 8. It expected frame 711. The last completed frame was 710 at 13.352450165897608 simulation seconds. The failing call took 8.023 seconds by the high-resolution clock. Attachment took 4.745 ms. No later stage ran.

| RGB evidence | Saved DX11 owned buffer | Experiment C metadata |
| --- | --- | --- |
| Completed acquisition ticks | 8 | 8 |
| Failed tick index | 8 | 8 |
| Last frame and simulation time | 747, 13.497251767665148 s | 710, 13.352450165897608 s |
| Callback arrivals | 6 | 6, frames 703 and 705–709 |
| Complete warm-up joins | 1 of 2, with one RGB miss | 1 of 2, with one RGB miss on 704 |
| Scored packets | 0 | 0 |
| Peak / final occupancy | 5 / 5 of 24 buckets | 5 / 5 of 24 buckets |
| Overflow and decode errors | 0 | 0 |
| Latest preceding launcher headroom | 6.09 GiB RAM, 5,189 MiB VRAM | 6.10 GiB RAM, 5,460 MiB VRAM |

Experiment C's measured callback durations ranged from approximately 34 to 67 microseconds. The older run recorded 32 ms for its first callback and zeros below the old timer's resolution for the other five. The timing clocks and host scheduling differ. The successful tick count, failing tick index, callbacks, missing warm-up frame offset, occupancy, and subsequent RPC failure all reproduced without Python image copying or decoding. Pixel processing is therefore unnecessary to reproduce this stall. The evidence leaves the underlying renderer, streaming, engine, or environment cause unresolved.

Preflight had 8.83 GiB RAM and 7,219 MiB free VRAM. Across worker and launcher samples, peaks were 11.76 GiB RAM used and 5,354 MiB VRAM used. Available minima were 3.45 GiB RAM and 2,546 MiB free VRAM, with zero resource warnings. These are sampled system totals. Shortly after the failed tick, a fresh bounded RPC probe timed out, as did a second probe after cleanup. RGB callback stop was acknowledged locally. Both actor destruction calls returned false and world settings restoration failed. The owned CARLA job shut down gracefully. Two checks found no CARLA process or port 2000 listener.

The 5,524-byte Unreal stdout capture was verified. It contains startup memory and Low-quality settings, an early stream connection reset, and the `M_BuildingMaterial` non-external `EmissiveMap` sampler warning also seen in the owned-buffer run. The final line sets `g.TimeoutForBlockOnRenderFence = "300000"`. The log does not record a fence timeout, device removal, allocation failure, or the effective RHI. The requested absolute engine log was absent.

Worker report (local evidence) · Tick journal (local evidence) · Worker traceback (local evidence) · Launcher and telemetry (local evidence) · Unreal stdout (local evidence)

## Acquisition comparison

| Item | Phase 2 validated path | Other live paths and current diagnosis |
| --- | --- | --- |
| Simulator startup | Already-running 0.9.16 server on Town01. Low was reported. Original command line, RHI and prior episode state were not captured. | Phase 5B exact launch flags are unavailable. Phase 6B recovered with Low/windowed 640 x 480 and no forced RHI. The latest forced-DX11 diagnostics request Town01 at launch and perform one transition when startup selects Town10HD_Opt. Default-renderer Experiment B stopped before completing readiness at 164–165 MiB free VRAM. |
| World settings | Scoped synchronous Town01, rendering enabled, fixed 0.1 s, up to ten 0.01 s physics substeps. Configured 30 s RPC and tick timeout. | The same world step and substepping apply to the RGB diagnostic, which uses an 8 s tick deadline. Phase 6B explicitly used 8 s for staged checks. Phase 5B used the configured 30 s for scene acquisition. |
| Initialization and actors | Ego, RGB, LiDAR, GNSS+IMU, combined, then a fault injection. Each stage spawns a fresh seeded Audi TT, applies brake and performs one anchor tick before attachment. Combined attachment order is RGB, LiDAR, GNSS, IMU, collision. Each actor registers its callback after spawn. | Phase 6B used the same stage runner for ego, RGB, LiDAR and combined, with Phase 5B A density. Phase 5B runs scripted scenes and attaches a separate evaluation camera for recording. Current A–D first exercises asynchronous and synchronous empty worlds, then ego and RGB with a fresh ego. |
| Camera and callbacks | Stock 640 x 480 RGB, 90-degree FOV, 0.1 s sensor tick, rigid front mount (1.5, 0, 1.6) m with zero rotation. Blueprint postprocessing defaults. Native BGRA is converted to an owned RGB array within the callback. | The recorded RGB geometry and blueprint attributes agree across the phases. Experiment C bypassed pixel processing while leaving rendering, frame transfer, and the exact-frame join in place. Optional postprocessing and resolution were unchanged in C. |
| Warm-up and queue | Eight warm-up ticks, six trailing drain ticks. One tick at a time, consume the oldest frame after the pipeline delay, 24 bounded buckets, 0.75 s join timeout, 0.0001 s timestamp tolerance. The validated combined run delivered 100/100 scored packets and tolerated one excluded warm-up timeout. | The RGB diagnostic preserves these warm-up, drain, and join parameters but uses its own loop and a 30-frame score window. Phase 5B paced live work selected one tick of lag, while throughput used six. Phase 6B used six and 16 scored packets, with one excluded warm-up timeout. |
| Traffic Manager | No Traffic Manager creation, sync toggle, or autopilot in the Phase 2 acquisition path. | The compared Phase 5B, 6B, and current diagnostic paths do not configure Traffic Manager. Phase 5B scene actors are scripted. |
| Environment | `smart_vehicle`, 64-bit CPython 3.11.18, CARLA 0.9.16, NumPy 1.26.4, OpenCV 4.11.0.86, PyYAML 6.0.4 and pytest 9.2.0. | The same versions were verified offline in the current environment. This check does not establish identical Windows, GPU driver, or firmware conditions at the time of Phase 2. |

The published v1.0.0 reference was inspected read-only. Sensor/simulation YAML, camera decoding, and synchronization code match the published baseline. The staged acquisition function is the original Phase 2 implementation with current failure instrumentation and an opt-in unsafe-cleanup-tick guard. [Phase 2 evidence](phase_2_validation.md) · [Phase 5B evidence](phase_5b_validation.md) · [Phase 6B evidence](phase_6b_validation.md) · Experiment B startup evidence (local evidence)

## Proposed recovery run

After owner approval, from initialized PowerShell with VS Code, Codex and CARLA closed:

[Historical machine-local commands or console output omitted.]
The standalone owner uses forced DX11, Low, windowed 640 x 480 and port 2000. It runs the existing readiness and single-Town01-transition path with the existing resource protection. The worker loads stock Phase 2 YAML and calls `scripts.sensor_smoke_test.run_stage` for ego, RGB, LiDAR at 32,000 points/s, GNSS+IMU and combined. It preserves the original attachment, callback, queue, and successful cleanup tick sequence. It stops at the first failing stage and checkpoints an acquisition tick failure before cleanup. After an ambiguous tick failure, it skips additional synchronous cleanup verification ticks. It can still attempt bounded owned-actor removal and settings restoration.

The original server's launch history and renderer are unknown. Forced DX11 is the smallest tested startup choice that reached Town01 with safe sampled headroom in the recent diagnostics. The original Phase 2 harness assumed an already-ready server. This test adds bounded standalone readiness, ownership, and shutdown. It omits the injected-fault stage, raw recording and replay so it can isolate nominal live acquisition and preserve existing artifacts. Removing recording also removes its wall-clock pacing cost. There is no added pacing, inference, autonomous control or visualization. The result will validate acquisition under this launch configuration. It cannot establish byte-for-byte reproduction of the historical run.

**Acceptance.** Every prerequisite stage must pass its original checks and deliver 16/16 complete scored packets. Combined must deliver **100/100** exact-frame, timestamp-valid scored packets, valid nonempty LiDAR data and bounded buffers. The original warm-up remains excluded. Actor and callback cleanup and world settings restoration must verify, followed by independent asynchronous advancement and no dynamic actors. The launcher must verify Unreal output and two clear simulator process and port samples. Any resource or render abort, timeout, or missing acceptance evidence fails the run.

Allow roughly **1–3 minutes** if healthy. The listener limit is 60 seconds and the worker limit is 360 seconds, followed by bounded cleanup. The output stem is `results/phase_10c1_phase2recovery<id>`. Review `_launcher.json` for resources, launch, verified Unreal capture and shutdown, worker `.json` for staged evidence, `.csv` for available scored-packet rows, `.log` for worker output, and `_carla_stdout.log` or `_carla.log` for engine output.

## Bounded decision

If the recovery passes, retain the launch arguments and actual timings. Compare the recovered RGB stage with the failed diagnostic and first isolate whether the 30 s timeout allowed a slow frame to complete. Only if needed, make one matched comparison varying the preceding empty-world stages or the tick deadline, one variable per run. Integrate the recovered Phase 2 stage runner and validated initialization into Phase 10C.1 after the evidence supports that choice.

If recovery fails, stop at the first failed stage and compare its logs and resource timing with Phase 2 and the saved DX11 trials. Review recorded simulator build/configuration and Windows GPU events and driver history where available. Consider one targeted camera postprocessing or resolution comparison only when the failure evidence points to rendering and the guard allows the workload. Keep the production calibration at 640 x 480. A pre-attachment resource stop does not justify camera parameter experiments.

## Offline validation

- **188 tests passed**, including recovery-stage order and stopping at the first failed stage.
- Phase 5B replay reproduced the saved distance, velocity and tracking results exactly.
- PowerShell parsing and `git diff --check` passed. The development branch is `development/v1.1.0-autonomous-driving`. HEAD, main, and the peeled v1.0.0 tag resolve to `281d3b4030323fc32b6473828af657f87bc29766`.
- CARLA remained stopped throughout preparation. Recovery is awaiting owner approval.

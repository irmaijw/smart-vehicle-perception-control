# Phase 10C.1 synchronous world tick stall diagnosis

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

## Preserved run evidence

Run `standalone20261204063441947f9668` reached CARLA 0.9.16 RPC, observed Town10HD_Opt frames 15 and 84, loaded Town01, observed advancing frames 157 and 324 there, claimed the idle world, applied and read back synchronous settings, spawned the parked Audi TT (197), and attached all five sensors (198-202).

| Question | Finding |
| --- | --- |
| Exact failure | Ninth acquisition call to `world.tick(8.0)`, zero-based index 8, expected frame 464 |
| Successful ticks | Eight acquisition ticks, frames 456-463, plus the pre-attachment ego anchor at 455. Successful acquisition tick calls totaled 56.27 ms. |
| Last frame and timestamp | Frame 463 is derived from the consecutive-frame check and the saved expected frame. Its absolute simulation timestamp was not logged. It was 0.8 simulation seconds after anchor 455 at the configured 0.1 s step. |
| Synchronized packets | Zero scored. The six-tick join pipeline collected two excluded warm-up windows. Its one timeout and one timestamp-valid sample per periodic stream establish one complete warm-up packet. |
| Callback counts and queue | Exact arrival counts were not recorded. RGB, LiDAR, GNSS and IMU each supplied one timestamp-valid measurement to the warm-up joins. Zero collision events, decode errors and overflows were recorded. Maximum and final occupancy were both 6 frame buckets of 24. |
| Resource headroom | Startup had 8.92 GiB available RAM and 7,079 MiB free VRAM. The last worker sample, just after attachment, showed 6,490,890,240 bytes (6.05 GiB) and 5,322 MiB free VRAM. The launcher continued sampling through the failure and cleanup. Across its 96 samples, minima were 3.35 GiB and 2,390 MiB, with zero resource warnings. The worker did not timestamp the failing tick, so the immediately preceding launcher sample cannot be identified precisely. |
| Cleanup | All five callback stops verified locally. All six destroy calls returned false, cleanup ticks timed out, and applying the original world settings timed out. Independent actor/settings verification was never reached. |
| Shutdown | Graceful. Both the launcher and Shipping executable were initially job-owned, and two post-shutdown samples found no CARLA process or RPC listener. A later offline inventory also found neither. |
| Engine logs | The launcher recorded the requested absolute log as missing. The run-ID output contains the worker JSON, launcher JSON and Python stdout/stderr traceback. No engine log or crash XML was found in the two installation Saved paths or the user's local CarlaUE4 Saved tree. |

Worker JSON (local evidence) · Worker log (local evidence) · Launcher JSON (local evidence)

The first observed failure is a synchronous simulator progression timeout while all sensors were attached. The first eight ticks were fast overall, and subsequent actor and settings RPCs also timed out. This establishes a broader loss of CARLA responsiveness during acquisition. It leaves the engine thread, rendering path, sensor combination and episode streaming as unresolved possibilities. The join timeout occurred during excluded warm-up and was also seen on successful runs. Graceful process closure and sampled headroom provide no evidence of a process crash or sustained memory exhaustion on this retry. Transient or internal allocation faults remain unmeasured.

## Acquisition comparison

| Run | World and launch | Sensors, sequencing and timeout |
| --- | --- | --- |
| Phase 2 | Existing 0.9.16 Town01 server, Low reported, exact launch flags unverified. Synchronous 0.1 s with rendering enabled. | Parked ego, staged attachments, 640 x 480 RGB, 32-channel 32,000 points/s LiDAR, GNSS, IMU, event-driven collision. Eight warm-up and six pipeline frames, 24 frame buckets, 0.75 s join timeout, 30 s configured RPC/tick timeout. Combined 100/100 and one warm-up timeout. |
| Phase 5B | Same configured Town01 fixed-step world and rendering for live acquisition, exact simulator launch flags unverified in the evidence reviewed. | Configuration A raises LiDAR to 100,000 points/s, retaining geometry and camera resolution. Scripted scenes used a separate instance-label camera for recorded evaluation, and unpaced throughput and paced live modes used different scheduling. The selected paced lag was one tick. Existing scene client used the configured 30 s timeout. |
| Phase 6B | 0.9.16 Town01, 0.1 s, Low/windowed 640 x 480 on port 2000, default renderer after recovery. | Same A density and project sensor callbacks. Ego, RGB, LiDAR, and combined ran incrementally before inference/fusion, with 16 scored combined frames, six-tick drain, explicit 8 s tick/RPC timeout, and one warm-up join timeout with all scored packets delivered. |
| Phase 10C.1 failure | Standalone forced DX11, Low/windowed 640 x 480, port 2000. It requested Town01 at launch, observed Town10HD_Opt, then performed the bounded Town01 transition. Sync 0.1 s, rendering on, up to ten 0.01 s physics substeps. | Same A density, same Phase 6B combined 16-frame target and six-tick queue sequencing. Started directly with the five-sensor workload after the ego anchor. Used 1 s readiness probes, up to 25 s for map-load RPC and 8 s for acquisition. |

All four acquisition paths use client-owned callbacks that decode data while the native sample is alive and feed a bounded exact-frame synchronizer. Phase 5B additionally used scene-specific callbacks and collection for its evaluation camera. No compared path creates or synchronizes a Traffic Manager, and the parked-ego stages issue a brake command without autopilot. The recovery history changed process state, map and renderer together and cannot isolate DX11 as the cause. CARLA documents camera delivery lag and single-client tick ownership. [CARLA synchrony documentation](https://carla.readthedocs.io/en/latest/adv_synchrony_timestep/)

[Phase 2 evidence](phase_2_validation.md) · [Phase 5B evidence](phase_5b_validation.md) · [Phase 6B evidence](phase_6b_validation.md)

## Approved-run instructions

After owner approval, use an initialized PowerShell with VS Code and Codex closed and CARLA stopped.

[Historical machine-local commands or console output omitted.]
The same invocation checks the branch, protected refs, resources, simulator processes and port before launch. Plan for roughly **1-3 minutes** if healthy. The launcher caps listener wait at 60 seconds, the worker at 360 seconds, and runs bounded cleanup afterward. Ctrl+C requests abort from the launcher. Let the launcher finish reporting shutdown. If verification fails, inspect the run's shutdown observations and confirm present process identity before taking any further action. Avoid concurrent CARLA clients.

| Stage | Workload |
| --- | --- |
| A | Observe 30 asynchronous advances without actors or sensors |
| B | 30 fixed-step synchronous ticks with no actors |
| C | 30 fixed-step ticks with the parked ego |
| D | Ego plus RGB |
| E | Ego plus RGB and LiDAR |
| F1 / F2 / F3 | Add GNSS, then IMU, then event-driven collision to the configured suite, with fresh actors in each stage |
| G | Fresh full-suite repeat for 30 scored exact-frame packets |

Sensor stages run eight warm-up and six drain ticks in addition to 30 scored ticks. The diagnostic records warm-up misses separately and stops on a scored miss, invalid timestamp, empty scored LiDAR scan, queue overflow, decode error, or a failed tick. Collision is event-driven and does not gate periodic synchronization. The runner uses the existing 640 x 480 sensor, 100,000 points/s LiDAR and stock mounts, bounded queues, an 8 s acquisition deadline, and no inference, visualization, raw recording or driving controller. It verifies actor cleanup and asynchronous advancement at stage boundaries. After an ambiguous acquisition timeout it probes with a fresh bounded read-only RPC before cleanup, and diagnostic actor cleanup does not send a verification tick. A completed slow tick, a timeout with a live but unresponsive job, and a process exit produce different evidence. A live but unresponsive engine still requires engine-side evidence to establish a deadlock.

Startup requires 7 GiB physical RAM and 512 MiB free VRAM. Runtime warnings remain at 2 GiB RAM or 512 MiB VRAM, with confirmed stops at 1 GiB or 256 MiB. The standalone supervisor samples during blocking calls and owns only the job it created.

Under `results/`, the launcher prints a unique `phase_10c1_tickdiag<id>` stem. Its `_launcher.json` contains resource samples, launch arguments, ownership, shutdown verification and engine log checks. The worker writes `.json` with per-stage telemetry and lifecycle, `.jsonl` with flushed stage and per-tick records for a partial run, and `.log` for worker stdout/stderr. Unreal receives absolute log and flush flags plus stdout logging flags. The launcher redirects stdout/stderr to `_carla_stdout.log` and requests an engine-owned `_carla.log`. It marks capture verified only when a file contains recognizable Unreal log categories, and reports recent error excerpts. The Windows redirection and detection were tested using a job-owned Python child. The packaged engine's actual output remains a live check. An acquisition pass without verifiable engine output is reported as an overall diagnostic failure. [Unreal Engine 4 command-line logging flags](https://dev.epicgames.com/documentation/en-us/unreal-engine/command-line-arguments?application_version=4.27)

## Offline validation

- `python -B -m pytest -q -p no:cacheprovider` in `smart_vehicle`: **181 passed**, including five new tests covering tick failure evidence with zero retry, asynchronous frame progression, exact synchronization and failure handling, and Windows job stdout capture.
- Phase 5B fixed-inset holdout replay with artifact saving disabled matched `primary_distance`, `primary_velocity`, and `tracking` exactly. Saved anchors remain 163/164 valid matched ranges, 0.167 m distance MAE and 0.040 m/s relative velocity MAE.
- The current branch is `development/v1.1.0-autonomous-driving`. HEAD, main and the peeled v1.0.0 tag resolve to `281d3b4030323fc32b6473828af657f87bc29766`.
- CARLA was not launched during preparation. Live diagnosis and verification of the engine output are pending owner approval.

# Phase 10C.1 variable-timestep acquisition recovery

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

## Archived fixed-cadence failure

Run `asyncPair202612041222117d0f6047` requested a 0.1 s simulation step indirectly via `-benchmark -fps=10`; it sent no settings RPC to enable fixed delta. Both client and server reported 0.9.16. The server actually opened Town10HD_Opt, then loaded Town01. Town01 advanced from frame 154 to 324 during readiness. Settings readback showed asynchronous mode, rendering enabled, `fixed_delta_seconds=null`, and physics substepping enabled with 10 substeps of 0.01 s. Worker JSON (local evidence) ? Launcher JSON (local evidence)

| World frame | Simulation timestamp (s) | Reported delta (ms) |
|---|---:|---:|
| 329 | 4.886521079 | 2.874 |
| 330 | 4.889768679 | 3.248 |
| 331 | 4.892817877 | 3.049 |
| 332 | 4.895281777 | 2.464 |

The four deltas had a **2.464 ms minimum, 2.962 ms median, 3.218 ms interpolated P95 and 3.248 ms maximum**. Timestamps strictly increased over 8.761 ms of simulation time. Per-snapshot wall timestamps were absent, so the historical simulation-to-wall ratio cannot be recovered. The null readback and four consecutive variable steps after readiness confirm the launcher did not establish fixed cadence. They provide no evidence of a transient bad sample or a simulator defect. The incorrect setup assumption was that Unreal launch flags would establish CARLA's episode setting. CARLA documents asynchronous fixed delta, but version-matched code reapplies episode settings and its public fixed-delta apply call can send tick cues internally. The exact point at which the flags ceased to govern this installed binary is unverified. [CARLA timing guide](https://carla.readthedocs.io/en/0.9.16/adv_synchrony_timestep/) ? [Episode initialization](https://github.com/carla-simulator/carla/blob/0.9.16/Unreal/CarlaUE4/Plugins/Carla/Source/Carla/Game/CarlaEngine.cpp#L220-L240) ? [Client settings implementation](https://github.com/carla-simulator/carla/blob/0.9.16/LibCarla/source/carla/client/World.cpp#L50-L76)

Startup had 8.25 GiB free RAM and 7019 MiB free VRAM. The observed minima were 2.94 GiB and 2346 MiB; GPU memory use peaked at 5554 MiB. Resource protection did not trigger. The worker stopped before sensor or ego spawn and before any world-settings mutation, so actor cleanup and settings restoration were unnecessary. The launcher verified graceful shutdown and port clearance. The dedicated engine log was absent; recovered Unreal stdout was verified and included a material sampler warning. Unreal stdout (local evidence)

## Live gate and command

Use the original CARLA 0.9.16 and `smart_vehicle`, Town01 with forced DX11 Low, and a parked ego. Use passive snapshots without client tick cues or world-settings mutation. The variable arm removes the benchmark flags and requests `sensor_tick=0` on both diagnostic actors for per-world-frame emission. It verifies the actor attribute readback and measures actual emission against the fixed denominator. Separate 0.1 s sensor schedules can skip world IDs at variable cadence and need not share a phase. The original 640 x 480 / 90-degree camera, both transforms, and Phase 5B LiDAR settings other than the diagnostic emission interval are retained. [CARLA sensor tick implementation](https://github.com/carla-simulator/carla/blob/0.9.16/Unreal/CarlaUE4/Plugins/Carla/Source/Carla/Sensor/Sensor.cpp#L32-L42)

- Freeze 100 consecutive expected world IDs from the post-attachment snapshot plus eight excluded warm-up frames. Require at least 99 valid exact RGB/LiDAR/world pairs, matching timestamps within 0.0001 s, zero overflow, and zero accepted stale or mismatched data. Explicitly account for missing streams against all 100 slots. Keep 24 bounded frame slots.
- Check strictly increasing observed simulation timestamps and positive steps within the existing 0.1 s physics substep budget, allowing only numerical tolerance above the bound. Validate elapsed time against reported delta on adjacent frames. An abnormal interval invalidates the timing gate. The existing 0.21 s age cap applies independently to observed simulation age and host callback age.
- Record per-frame delta, actual acquisition frequency, callback skew and age, and simulation-to-wall ratio over matched world-observation boundaries. Verify actor and settings cleanup, engine capture, graceful shutdown and port clearance. Preserve existing preflight and runtime resource guards.
- Mark the original fixed 0.1 s requirement **unmet**. The two-sensor probe can measure acquisition timing, while the original **100 ms source-to-command P95** still requires a control-enabled test.

[Historical machine-local commands or console output omitted.]
Run once after approval. Allow roughly 1?3 minutes. Worker JSON, launcher JSON and logs use `results/phase_10c1_asyncPairVar<run-id>`. If the probe passes, use measured per-stream delay and freshness to scope the five-sensor acquisition test. If it fails, inspect the slot evidence before proposing another change.

## Downstream compatibility for a separate migration

Use actual simulation elapsed time for dynamics. Maintain a separate monotonic wall clock for processing and command latency. For a proposed control scheduler, require finite positive update intervals within a validated operating envelope. Use the current 0.1 s physics budget as the initial upper bound for world steps. For controller update gaps, treat anything above the validated bound as unhealthy, inhibit integration and positive acceleration, and route through the existing degraded/safe-stop path. A physics step bound alone does not establish a safe control interval.

| Component | Existing behavior and proposed migration | Validation |
|---|---|---|
| Kalman tracking | Already predicts with timestamp differences. Guard large gaps before prediction and reset or reinitialize tracks through explicit lifecycle handling. | Irregular constant-velocity trajectory, covariance and gap recovery. |
| Relative velocity | Raw difference already uses elapsed sensor time; ego compensation uses source motion. Reject nonpositive or unvalidated association gaps. | Known closing rate with irregular samples and turning ego. |
| Longitudinal PI | Integrator and acceleration slew already use elapsed controller time after a hardcoded first 0.1 s step. Initialize without assumed integral progress and inhibit integration during invalid gaps. | Irregular step response, rate limit and stale recovery. |
| Steering | Steering helpers accept dt; live callers pass 0.1. Supply validated command intervals. | Jittered curves, steering-rate bounds and lane containment. |
| ACC | Keep gap and closing-speed logic; evaluate fresh estimates at decision time and preserve existing confidence and corridor checks. | Irregular lead approach, cut-in and unknown range. |
| AEB | TTC and stopping distance use gap, closing speed and lead age. Preserve thresholds and verify the actual sampling and actuation budget under jitter. | Valid braking fixtures and interruption during closing. |
| Freshness | Existing age checks use simulation timestamps. Preserve age at decision and add independent wall-watchdog evidence for stalled streams. | Sim clock runs faster than wall time, stalled sim clock and delayed callbacks. |
| Degradation | Existing controller has a 0.2 s failure timeout and immediate unhealthy branch. Keep the original two-tick acceptance requirement pending explicit revision. Propose immediate degraded behavior on unhealthy input and a 0.20 s maximum elapsed simulation transition deadline, with a wall watchdog if the clock stalls and the existing stopped-speed criterion. | Two-tick legacy baseline, short and long irregular steps, wall-stall and recovery. |
| Recording and replay | Metadata and replay enforce fixed delta; add explicit variable timing metadata with per-frame timestamps and missing slots, preserving legacy playback. | Round trip with jitter and gaps, plus exact fixed replay. |
| Metrics | Retain per-frame completeness and wall latency; use timestamps for exposure, CAUTION duration and braking timing rather than counts multiplied by 0.1. | Hand-calculated irregular traces and fixed-step regression. |

## Offline validation

Changed `scripts/phase_10c1_async_pairing.py`, `scripts/phase_10c1_standalone.py`, `scripts/run_phase_10c1_standalone.ps1`, `tests/test_phase_10c1_async_pairing.py` and this report. **222 tests passed**, including six new variable-timing cases and existing exact pairing, mismatch, staleness, overflow and cleanup tests. The Phase 5B holdout reproduced archived primary distance, primary velocity and tracking exactly. PowerShell parsing and `git diff --check` passed. The protected refs still point to `281d3b4030323fc32b6473828af657f87bc29766`. No live run was started.

# Phase 6B engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**Ready for Phase 6B approval under the specified simulation gates.** The 100 ms latency target failed separately. AEB repeatability across road sites remains unverified.

## Simulator recovery

The previous Low/DX11 CARLA launcher and engine (38072 and 45216) were identified by executable path and port ownership. Port 2000 had no established client and no project Python workload was present. A bounded version RPC timed out during this inspection. The GPU showed 2,567 MiB used, 5,333 MiB free and 1% utilization. No matching diagnostic log or crash XML was recovered from the inspected CARLA Saved directories. Both graceful window-close requests returned false. After a bounded wait, only the verified CARLA processes were stopped and their exit confirmed. The GPU then showed 703 MiB used and 7,197 MiB free.

CARLA was relaunched with `CarlaUE4.exe -quality-level=Low -windowed -ResX=640 -ResY=480 -carla-rpc-port=2000`. The default renderer, process reset and map transition all changed during recovery. The historical DXGI device removal and allocation error remain unresolved, and the later RPC timeout occurred with substantial free VRAM. The samples do not establish either an exhaustible resource or a renderer fault as its cause. A controlled renderer comparison was not run.

CARLA 0.9.16 client/server and advancing asynchronous snapshots were verified. The exclusive local owner loaded Town01 and scoped synchronous ticks at 0.1 s. Town10HD_Opt to Town01 moved GPU use from 6,906 to 2,905 MiB while available RAM moved from 4.96 to 4.33 GiB. Ego, RGB, LiDAR, five-sensor, YOLO and fusion/tracking stages each delivered 16 evaluated synchronized frames with restored settings. All stages with sensors recorded one bundle-wait timeout despite delivering every evaluated frame. The bounded staged runner stops on a world-tick error and avoids issuing another tick after an ambiguous timeout. Frame buffers and sensor callbacks retain their existing ownership and bounded queue behavior. Incremental stability metrics (local evidence)

## Integrated braking

The controller used the existing camera–LiDAR estimates, freshness checks and normal ACC arbitration. The obstacle pose and independent gap were used as evaluation evidence. Development and supplemental same-site trials used separately captured initial conditions. Two alternate road sites and a warmed retry did not activate AEB, despite remaining collision-free. Those runs remain failed activation attempts. Requested launch speed did not match measured speed at the alternate sites, so they contribute limited evidence about emergency braking at the declared approach conditions. Cut-in and pedestrian activation were not tested.

See [AEB measurements](../results/phase_6b_aeb_metrics.csv), the [braking plot](../results/phase_6b_aeb_response.png) and live activation screenshot (local evidence).

| Trial | Initial measured speed | AEB frames | Independent minimum gap | Collisions |
| --- | ---: | ---: | ---: | ---: |
| Development, site 42 | 4.44 m/s | 7 | 3.24 m | 0 |
| Holdout, site 47 | 1.62 m/s | 0 | 3.68 m | 0 |
| Supplemental, site 43 | 1.62 m/s | 0 | 4.08 m | 0 |
| Warmed retry, site 43 | 1.74 m/s | 0 | 4.45 m | 0 |
| Separate initial condition, site 42 | 4.92 m/s | 7 | 3.71 m | 0 |

Both activations reported `obstacle_braking_envelope`. For the supplemental trial, estimated gap was 4.01 m, closing speed 4.89 m/s, TTC 0.821 s, modeled braking distance 3.97 m and source age 0.10 s. The controller submitted full brake and zero throttle. The first measured deceleration of at least 0.3 m/s² occurred on the next tick, 0.10 s simulation time later. The controller left AEB after 0.70 s simulation time. The empty-road 120-frame speed trial recorded zero AEB activations and zero collisions.

## Performance, dashboard and cleanup

| Display run | P50 / P95 / P99 source-to-command | GUI P95 | Results/s | Peak RAM / VRAM | Unsynchronized rows |
| --- | ---: | ---: | ---: | ---: | ---: |
| 8 s, 10 Hz with chase | 127 / 218 / 855 ms | 95 ms | 8.16 | 12.25 GiB / 3,132 MiB | 1 |
| 8 s, 5 Hz without chase | 122 / 211 / 810 ms | 96 ms | 8.52 | 12.37 GiB / 3,128 MiB | 1 |
| 8 s, 5 Hz with chase | 118 / 170 / 795 ms | 69 ms | 8.92 | 12.23 GiB / 3,134 MiB | 1 |
| 120 s, 5 Hz with chase | 118 / 138 / 167 ms | 76 ms | 9.71 | 12.53 GiB / 3,181 MiB | 1 |

The paired 5 Hz capture measured an additional 6 MiB peak VRAM with chase, with one unsynchronized row in each arm and no rendering failure. The chase arm showed lower host-wide RAM and latency in this single comparison, whose variability prevents attributing those differences to the camera. Refresh throttling retains actuator updates every tick and reduced GUI render P95 in the two short chase runs. GUI composition remains synchronous. The optimized repeat improved over the earlier 171 ms P95 demo, and still exceeded the 100 ms target. Source-to-command wall time includes a queue interval of 118 ms at P95, including the intentional one-tick pacing. Simulation-time source age is typically 0.10 s. These results support paced simulation within the tested workload.

The profile includes RGB conversion, LiDAR decode, capture callback arrival relative to tick return, frame join, YOLO preprocessing and synchronized inference, projection, association, tracking, controller, actuator and GUI. NMS is included in YOLO postprocess and lead selection in controller timing. Individual NMS and lead selection percentiles and sensor-delivery percentiles were unavailable. Callback delivery mean/max remain in raw evidence. The coarse host timer produced zero-valued sub-resolution decode measurements. No FP16 or numerical optimization was introduced. [Latency percentiles](../results/phase_6b_latency_profile.csv) · Latency comparison (local evidence) · Chase overhead (local evidence)

The repeat processed 1,200 ticks over 120 simulated seconds and 123.62 seconds of paced wall time with zero collisions and 515 dashboard updates. It opened full-screen at 1707 × 1067. Programmatic F11 toggled to windowed and back, and Escape requested exit after the last tick. Q uses the same handler and was not separately injected. The demo logged cruise, following, caution, degraded and safe-stop states. AEB occurred in the dedicated integrated trials and was captured there. Available RAM stayed at or above 2.68 GiB during the repeat and sampled free VRAM stayed above 4,700 MiB. The existing resource thresholds applied throughout. Per-run cleanup evidence records ego and sensor removal and settings restoration. An independent post-demo RPC observed advancing asynchronous Town01 frames, default variable delta and all eight demo actor IDs absent.

Cruise (local evidence) · Following (local evidence) · Third-person view (local evidence) · Cleanup RPC (local evidence)

## Regression and acceptance

The accepted Phase 5B holdout was replayed from saved inputs and matched the prior distance, velocity and tracking summaries exactly. Matched valid-distance coverage was 99.39%, end-to-end coverage was 98.19%, distance MAE was 0.167 m and velocity MAE was 0.040 m/s. The 640 × 480 camera, 32 LiDAR channels, 100,000 points/s and three-point minimum were preserved.

| Criterion | Result |
| --- | --- |
| Recovery and staged stability | PASS |
| Genuine AEB and collision avoidance in feasible integrated trials | PASS |
| Alternate-site AEB activation | FAIL |
| Empty-road false AEB control | PASS |
| Previous speed, ACC and waypoint steering | PASS, retained Phase 6 evidence and unchanged control math |
| Sensor interruption and freshness | PASS, retained two-tick Phase 6 response with regression coverage |
| Perception accuracy | PASS |
| Automated suite | PASS, 142 tests including all 139 existing tests |
| Actor cleanup and world settings restoration | PASS |
| Full-screen dashboard and repeat demonstration | PASS |
| Matched chase-camera overhead measurement | PASS |
| 100 ms P95 source-to-command | FAIL, separately tracked |
| Controlled renderer comparison, cut-in and pedestrian AEB, video | NOT RUN |

New entry points are `scripts/control_recovery.py` and `scripts/control_recovery_report.py`. The live controller runner, sensor manager and smoke/integration runners gained scoped instrumentation or recovery options. `tests/test_phase_6b_recovery.py` adds braking hold/release, frame isolation and dashboard input isolation coverage. The recovery notes, demo guide, reports, CSVs, plots and tagged evidence document the changes. The original Phase 6 engineering report remains intact. Perception regression (local evidence)

## Reproduction

Run against the single idle Town01 simulator. Use F11 to toggle full-screen and Q or Escape to exit. The command retains 640 × 480 front acquisition and caps dashboard refresh at 5 Hz while running every control tick.

[Historical machine-local commands or console output omitted.]
Recovery used `netstat -ano -p tcp`, `Get-Process`, `nvidia-smi`, bounded CARLA RPC probes, `CloseMainWindow()`, `Stop-Process` for verified PIDs and `Start-Process` for the low-resource launch. The experimental entry points were `scripts.control_recovery`, `scripts.control_live` (raw evidence tags identify the trials), and `scripts.control_recovery_report`. Python commands ran with `-B` in the existing `smart_vehicle` environment. Previous Phase 0–6 evidence remains in place. No new large sensor recordings or demonstration video were produced.

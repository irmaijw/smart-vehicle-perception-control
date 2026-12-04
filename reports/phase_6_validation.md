# Phase 6 engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**Phase 6 is not ready for approval.** The saved checkpoint shows successful closed-loop speed, waypoint steering, following, interruption and 120-second GUI runs. Natural collision-avoidance trials recorded zero collisions, but the sudden-stop trial never entered emergency braking. The recovered DX11 session stopped responding to world RPCs after Town01 loaded. That blocked emergency activation validation and a second full-screen run on the recovered renderer. Phase 7 remains pending.

## Simulator recovery and ownership

The user reported a previous `DXGI_ERROR_DEVICE_REMOVED` and an out-of-video-memory rendering allocation error. After cleaning up the earlier processes, the user reported 6.57 GiB available RAM, 796 MiB GPU usage and 0% GPU utilization. The successful relaunch used:

[Historical machine-local commands or console output omitted.]
Those renderer flags and prior failure details came from the user. The resumed preflight independently observed one CARLA engine process and its launcher, with a single TCP listener on port 2000 and no established client connection at the initial inventory. Client and server compatibility was verified at 0.9.16. The runner held the local process lock, checked asynchronous settings, actor absence and advancing frames, then loaded Town01 under that lock. Map transition is explicitly permitted by `--load-town01`; the ordinary runner requires Town01 to be loaded already.

The initial driver inspection showed 5,550 MiB used and 2,350 MiB free, at 58°C. Inside the runner, the map transition changed sampled VRAM from 5,510 MiB used and 2,390 MiB free to 2,404 MiB used and 5,496 MiB free. Available RAM moved from 3.76 GiB to 3.50 GiB. The recovered smoke produced **7 of 30 requested control frames** before a 30-second world tick timeout. All five callbacks stopped locally. Actor destruction and world settings restoration timed out and remain unverified. A separate 3-second probe received the server version but could not obtain the world. The engine process remained present. These observations do not establish a second DXGI failure or the root cause of either incident. No further live test was started after the timeout. Partial telemetry (local evidence) · Recovery run evidence (local evidence)

## Implementation and runtime isolation

The controller accepts ego speed and pose, map waypoints, validated detections, tracker observations and sensor health only. Scenario-owned target actor transforms are used for scripted traffic and evaluation gap, after applying the controller decision. The ego uses custom throttle, brake and steering through CARLA physics. The separately labeled collision fixture overrides commands solely to validate the collision sensor.

PI speed control uses a 5 m/s nominal target, proportional gain 0.42 and integral gain 0.16. Saturation-aware anti-windup bounds the integral. Normal commands are rate-limited, and throttle and brake are mutually exclusive. ACC uses a 3 m standstill gap and 1.5 s headway. It filters lead objects using route corridor, height-independent ego-plane position, freshness, continuity and class. The longitudinal gap subtracts the ego front reference and accounts for closing motion and uncertainty.

AEB combines TTC, stopping distance, gap, closing speed and a half-second release hold. Braking takes priority over ACC and speed control. A perception outage immediately blocks acceleration, with degraded braking at the 0.2 s timeout. Predicted-only tracks remain separate from measured tracks. Pure pursuit uses 7 m lookahead, 2.47 m wheelbase and rate-limited steering on map waypoints. The control guide (local evidence) records the fixed gates and equations.

## Saved closed-loop evidence

| Scenario | Frames | Collision events | Measured outcome |
| --- | ---: | ---: | --- |
| Nominal speed | 120 | 0 | 1.44 km/h final-two-second mean error, 0% overshoot, 9.70 s settling |
| Independent speed seed | 120 | 0 | 1.48 km/h mean error, 0% overshoot, 4.00 s settling |
| Waypoint steering | 120 | 0 | 1.32 m maximum point-to-segment cross-track error, zero steering saturation |
| Stationary lead | 120 | 0 | 11.92 m minimum independent gap, 9.07 m following-gap MAE while following |
| Moving lead | 120 | 0 | 12.71 m minimum gap, 9.97 m following-gap MAE while following |
| Sudden lead stop | 120 | 0 | 5.69 m minimum gap, 4.18 s minimum estimated TTC, zero AEB activations |
| Cut-in, first site | 0 | — | Spawn collision blocked setup before driving |
| Alternate cut-in | 120 | 0 | 11.53 m minimum gap, with ego peak speed only 0.57 km/h |
| Pedestrian | 120 | 0 | 12.59 m minimum longitudinal reference gap |
| Camera and LiDAR suppression | 120 | 0 | Both outages reached degraded or safe stop in two ticks from first injected omission |
| Intentional low-speed contact | 22 | 1 | Live collision event verified, excluded from avoidance metrics |
| Full-screen demo from saved checkpoint | 1,200 | 0 | Guided control completed the nominal 120 s sequence, 9.73 m minimum evaluation gap |

The empty-road trial had zero unintended emergency activations. The stationary and moving-lead trials established live ACC operation but showed conservative gap tracking and frequent caution. Speed validation passed both fixed gates. The original stationary attempt hit a NumPy-to-actuator type error and was preserved. The boundary was corrected to emit native floats and has regression coverage. The initial cut-in setup failure was also preserved. The alternate run completed principally at very low speed, and supplies limited evidence for moving cut-in safety.

The controller did not exercise emergency override on a real perceived hazard in the saved driving trials. Unit tests verify override arbitration. The observed avoidance results and the intentional collision fixture cannot substitute for live AEB activation and braking-response measurement. The supplemental `aeb_validation` scenario configures a separate initial closing-speed trial. Its execution remains blocked by the recovery smoke failure.

## Freshness, resources and evidence

The pipeline advances one authoritative tick before collecting the immediately preceding exact source frame. A typical capture-to-application simulation age was 0.1 s. Host latency includes the in-flight tick, perception processing and control submission. Saved P95 latency was **125.70 ms** in nominal speed control, **128.75 ms** in moving-lead following, and **170.73 ms** in the full-screen demo. The demo processed **9.25 results/s** with **89.23 ms P95 dashboard render time**. This missed the 100 ms freshness target. The capture-to-application timestamp describes the control submission boundary; physics applies the command on subsequent stepping. Per-sensor host arrival diagnostics are recorded as signed callback delays in the run evidence.

Samples are host-wide and taken at work boundaries and approximately every second while running. Nominal speed control peaked at 12.01 GiB RAM and 3,749 MiB VRAM. Moving-lead following peaked at 11.91 GiB and 3,750 MiB. The earlier GUI run with the chase sensor peaked at 12.15 GiB and 3,861 MiB. The runs differ in length and workload. A short same-scene GUI comparison with and without the chase sensor is implemented via `--no-chase` and tagged results. It was not run after the RPC timeout, so the chase sensor's incremental cost remains unmeasured. No new large recording or demonstration video was created.

Speed telemetry (local evidence) · ACC metrics (local evidence) · AEB metrics (local evidence) · State transitions (local evidence) · Sensor failure metrics (local evidence) · Latency metrics (local evidence) · Resource samples (local evidence)

Speed response (local evidence) · Following distance (local evidence) · Brake response during sudden lead stop (local evidence) · Controller states (local evidence)

## Dashboard

The saved live run opened full-screen at **1707 × 1067**. Programmatic F11 events verified windowed then full-screen transitions. An Escape event requested cleanup after the 1,200th row. Q and window close use the same cleanup path. The 640 × 480 acquisition was preserved. The adaptive dark layout shows the perception view, annotated LiDAR, route corridor, target, third-person camera, and live actuator and health telemetry. The camera is scoped to the GUI workload.

Full-screen following (local evidence) · Cruise (local evidence) · Degraded operation (local evidence) · Third-person view (local evidence). There is no live emergency-braking screenshot because the recorded avoidance trials produced no activation.

After CARLA is responsive, idle and asynchronous on Town01, launch the demonstration with:

[Historical machine-local commands or console output omitted.]
F11 toggles display mode. Q, Escape, or the window close button requests cleanup. The demo guide (local evidence) includes manual visual checks and future dashboard requirements.

## Commands, files and acceptance

Added `configs/control.yaml`, `src/control/{__init__,controller,route,dashboard}.py`, `scripts/{control_live,control_report}.py`, `tests/test_phase_6_control.py`, both Phase 6 guides, telemetry, figures and reports. Previous phase files and the prior Phase 6 demo evidence were retained.

Commands included `conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider`, the `scripts.control_live` cases listed above, `demo --seconds 120 --verify-display`, `speed_control --load-town01 --seconds 3 --tag recovery`, and `scripts.control_report`. Ownership and recovery inspection used `netstat -ano -p tcp`, `Get-Process`, `nvidia-smi`, and a read-only CARLA RPC probe. The dedicated environment reported Python 3.11.18 x64, CUDA 12.8 with actual tensor execution, torch 2.7.1+cu128, torchvision 0.22.1+cu128, and a clean `pip check`. **139 tests passed**, including all 131 previous tests.

| Gate | State |
| --- | --- |
| Custom PI, steady error ≤2 km/h and overshoot ≤10% | PASS |
| Waypoint steering, actuator bounds, and target ground-truth isolation | PASS |
| ACC operation and zero collision events in completed noncontact trials | PASS |
| Independent nominal speed, empty-road AEB negative control and live collision sensor | PASS |
| Sensor failure response and explicit freshness | PASS |
| Live AEB hazard activation and response delay | FAIL |
| Prior live perception-to-control and prior full-screen 120 s demo | PASS |
| Recovered DX11 smoke and repeat demonstration | BLOCKED |
| Prior actor cleanup and settings restoration | PASS |
| Recovery attempt cleanup and settings readback | BLOCKED |
| Automated tests | PASS |
| Separate 100 ms freshness target | FAIL |
| Isolated chase-camera overhead and long-duration recovered stability | NOT RUN |

Phase 6 awaits a responsive simulator and completion of the outstanding live gates.

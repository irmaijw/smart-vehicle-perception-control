# Phase 10C.2 offline control validation

The focused candidate improved four of fifteen longitudinal fixture outcomes and the separate actuator boundary probe. Development passed **7/9**, up from **5/9**. The preregistered, untuned holdout passed **4/6**, up from **2/6**. Both implementations recorded zero collisions within the modeled fixtures. Four fixture-level AEB activation gates remain failed. These results support qualified offline controller claims and leave integrated autonomous driving acceptance open.

## Method and acceptance

The harness drives the actual `Controller.step` and uses a separate sensor adapter to generate timestamped production `Perception` and `Obstacle` objects. The plant's truth positions, speeds and collision results are used for measurement generation and the evaluation oracle. Runtime controller inputs include ego speed, normal perception objects and a straight corridor function. World truth gap, lead trajectory and collision status are excluded from controller inputs. The baseline executes the source at protected commit `281d3b4030323fc32b6473828af657f87bc29766`. Development cases exposed the bugs before production edits. The urgent stationary-obstacle probe was added and run on the baseline before tuning. Holdout parameters were defined before tuning and first executed on the frozen candidate.

The simplified 1D plant integrates position in metres, speed in m/s and bounded acceleration in m/s² with deterministic 0.08 or 0.10 s steps. Commands use zero-order hold with a 0.10 or 0.14 s actuator queue. Perception delay is 0.10 or 0.14 s before step quantization. Gap and closing measurements are quantized to 0.01 m and 0.01 m/s. A threshold distinguishes a stopped vehicle, with analytic stop-within-step integration and no reverse motion. The modeled ego has normalized proportional actuator response, 1.4 m/s² acceleration and 4.5 or 5.0 m/s² maximum braking. Lead trajectories are deterministic. There is no drag, grade, tire model, lateral dynamics, CARLA rendering or asynchronous sensor transport. The analytic stopping check treats the lead as frozen at the hazard start, allows acceleration over the modeled delay, then assumes full brake. All obstacle cases had positive modeled stop margin at their declared hazard start; the tightest was **0.299 m**. No claim is made outside these conditions.

Frozen gates require at most 2 km/h steady-state cruise error and 10% overshoot, no overlap or out-of-bounds controller output, no modeled collision, and zero positive throttle or absent braking on unavailable or stale input. Fault fixtures require recovery with fresh data. Declared AEB fixtures also require an emergency command and observed full-brake application. A collision-free normal stop does not pass that activation gate. Headway error is signed actual minus desired gap, averaged over the last four seconds while following.

## Confirmed changes

- **Cruise PI overshoot.** Baseline cruise kept a positive integral after crossing the requested speed. In CRUISE, the candidate drops positive integral at or above the speed target. Existing saturation anti-windup, gains, ACC control law and rate limiting remain in use.
- **Stale corridor ranges.** A healthy packet carrying a track flagged fresh but with an out-of-window range timestamp silently lost its lead and entered CRUISE. The candidate treats such nearby in-corridor evidence as unresolved and reuses CAUTION. It still rejects that range for lead selection, retains fresh AEB priority and leaves existing missing-sensor degradation intact.
- **Actuator conflict.** The baseline actuator boundary forwarded a simultaneous 0.40 throttle and 0.60 brake request. The candidate submits 0.00 throttle and preserves 0.60 brake. Normal controller decisions had zero overlap in either arm.

No AEB threshold was changed. The near-envelope trial showed activation and correct braking through the existing rule. In four more distant scenarios the controller remained collision-free through ordinary braking, but never exercised the required emergency activation. Those failures remain recorded. Historical Phase 10A CAUTION attribution and Phase 10B's rejected adaptive inset do not support weaker corridor safety or a fusion change. Phase 10A · Phase 10B

## Baseline versus candidate

| Split and fixture | Baseline | Candidate | Observed comparison |
|---|---|---|---|
| Development cruise | Fail | Pass | Overshoot 13.29% to 1.81%; steady speed error 0.057 to 0.00038 km/h |
| Development slower lead | Pass | Pass | Minimum gap 6.87 m, tail headway error +0.12 m in both |
| Development accelerating lead | Pass | Pass | Minimum gap 6.54 m, tail headway error -0.002 m in both |
| Development sudden braking | Fail | Fail | Minimum gap 2.64 m with no AEB activation in either |
| Development stationary | Fail | Fail | Minimum gap 2.41 m with no AEB activation in either |
| Development stationary inside envelope | Pass | Pass | AEB at 0.10 s, full brake at 0.20 s and minimum gap 1.40 m in both |
| Development LiDAR interruption | Pass | Pass | CAUTION, DEGRADED, SAFE_STOP; recovery 0.10 s after the interruption |
| Development stale packet | Pass | Pass | CAUTION, DEGRADED, SAFE_STOP; recovery 0.10 s after the interruption |
| Development stale range in fresh packet | Fail | Pass | Invalid-input violations 39 to 0, minimum gap 1.14 to 7.93 m, recovery 1.20 to 0.10 s |
| Holdout rolling cruise | Fail | Pass | Overshoot 13.54% to 2.54%; steady speed error 0.012 to 0.0010 km/h |
| Holdout slower lead | Pass | Pass | Minimum gap 7.47 m, tail headway error +0.13 m in both |
| Holdout sudden braking | Fail | Fail | Minimum gap 1.75 m with no AEB activation in either |
| Holdout stationary | Fail | Fail | Minimum gap 3.13 m with no AEB activation in either |
| Holdout camera interruption | Pass | Pass | CAUTION, DEGRADED, SAFE_STOP; recovery 0.20 s after the interruption |
| Holdout stale range in fresh packet | Fail | Pass | Invalid-input violations 40 to 0, minimum gap 2.18 to 8.18 m, recovery 1.10 to 0.20 s |
| Conflicting actuator request | Fail | Pass | Simultaneous 0.40/0.60 becomes 0.00/0.60 at the command boundary |

AEB braking in the urgent fixture reached 5.0 m/s² in both arms. Separate holdout fixtures are independent of tuning and share the simplified plant assumptions. The CSV and JSON contain actual gaps, recovery, actuator and safety metrics per arm.

## Evidence and release limits

- [Scenario CSV](../results/phase_10c2_scenario_validation.csv) · [JSON summary and frozen fixtures](phase_10c2_offline_control_validation.json)
- [Speed tracking](../results/phase_10c2_speed_tracking.png) · [ACC following gap](../results/phase_10c2_acc_following.png) · [AEB response](../results/phase_10c2_aeb_response.png) · [LiDAR interruption](../results/phase_10c2_sensor_interruption.png)

Reproduce with `python -B -m scripts.phase_10c2_offline_control` in `smart_vehicle`. Production changes are limited to `src/control/controller.py` and `src/simulation/vehicle_manager.py`. Added the offline runner, targeted tests and listed evidence. **45 focused tests and 240 full-suite tests passed.** Phase 5B archived holdout distance, velocity and tracking matched exactly. Calibration, sensor and simulation configuration hashes matched the protected values. HEAD, main and the peeled v1.0.0 tag remain at the baseline commit and the development branch remains checked out. Nothing was staged, committed, tagged or pushed. CARLA was not launched.

For Phase 10D, freeze these artifacts, independently replay the candidate, and publish v1.1.0 only with qualified prototype and offline-validation claims after approval. Preserve the historical CARLA fixture results separately. Current CARLA exact-frame recovery remains unresolved, as do integrated stopping-lead and cut-in trials, live controller validation and the original 100 ms source-to-command P95 requirement. No simultaneous-actuator, collision-free, or timing claim extends beyond its measured boundary.

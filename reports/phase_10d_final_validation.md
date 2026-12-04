# Phase 10D final independent validation

**Decision:** technically ready for owner-approved release preparation as **v1.1.0 — Offline Control and Safety Improvements**, a research-oriented simulation prototype. Publication awaits Phase 10E approval and review of the exact release tree. Integrated autonomous driving acceptance remains unmet.

## Deterministic reproduction

Fresh Python processes loaded the protected baseline from Git and the candidate from the current workspace. The audit compared all 15 fixture definitions, 30 scenario metric rows, the archived CSV and both actuator probes without rewriting Phase 10C.2 evidence. Every comparison was exact. A separate pass over the reproduced traces confirmed collision counts, actuator conflicts, invalid-input command counts and first AEB activation times. The nine development and six holdout fixture IDs were disjoint. No tuning was performed. [Phase 10C.2 report](phase_10c2_offline_control_validation.md) · [Machine-readable Phase 10D result](phase_10d_final_validation.json)

| Metric | Baseline | Candidate |
|---|---:|---:|
| Development scenario passes | 5/9 | 7/9 |
| Held-out scenario passes | 2/6 | 4/6 |
| Cruise error, development / holdout | 0.057 / 0.012 km/h | 0.00038 / 0.00097 km/h |
| Cruise overshoot, development / holdout | 13.29% / 13.54% | 1.81% / 2.54% |
| Slower-lead minimum gap, development / holdout | 6.87 / 7.47 m | 6.87 / 7.47 m |
| Slower-lead tail headway error, development / holdout | +0.12 / +0.13 m | +0.12 / +0.13 m |
| Unsafe stale-corridor commands, development / holdout | 39 / 40 | 0 / 0 |
| Conflicting request, applied throttle / brake | 0.40 / 0.60 | 0.00 / 0.60 |
| Close stationary AEB activation / full brake / minimum gap | 0.10 s / 0.20 s / 1.40 m | 0.10 s / 0.20 s / 1.40 m |
| Required AEB activations missed | 4 | 4 |
| Modeled collisions | 0 | 0 |

Both arms entered CAUTION, DEGRADED and SAFE_STOP under interrupted LiDAR, stale packets and interrupted camera input. Recovery after fault end was 0.10 s for LiDAR interruption and stale packet, and 0.20 s for the camera holdout. With an old corridor range in a fresh packet, recovery improved from 1.20 to 0.10 s in development and 1.10 to 0.20 s in holdout. These are model times.

## Methodology and source audit

The harness calls the production `Controller.step` using the normal `Perception` and `Obstacle` interfaces. A separate sensor adapter supplies timestamped and quantized observations via a delayed queue. Privileged plant quantities and collision outcomes enter the oracle and measurement adapter only. The harness documentation specifies units, time steps, actuator/sensor delays and braking bounds. It uses deterministic one-dimensional synthetic fixtures with common plant assumptions across development and holdout. Both splits retain failed cases. The four AEB failures explicitly remain failures even though normal braking stopped the vehicle. Model safety results and host component timings do not establish integrated CARLA control or source-to-command latency.

The controller diff matches the evidence: it prevents retained positive cruise integral from driving overshoot after reaching target, and treats explicitly supplied stale in-corridor range as unresolved while preserving fresh AEB priority. The actuator diff gives brake priority at application and retains the existing bounds checks. The same vehicle-manager worktree file carries earlier Phase 10C.1 lifecycle hunks. Those hunks are outside this release claim and should be separated during publication assembly. The audit found no additional correctness blocker within the qualified offline scope. No production source was changed in Phase 10D.

## Traceability and integrity

| Category | Status |
|---|---|
| Historical CARLA | Phase 2 synchronized capture and replay, Phase 5B calibrated fusion/tracking, and earlier CARLA control/AEB fixtures remain scoped to their recorded configurations. |
| Offline controller | Cruise overshoot, stale corridor handling, interruption response and command arbitration reproduced exactly. |
| Partial | ACC headway and close stationary AEB validated in the simplified plant. Four activation gates failed. |
| Failed or unmet | Fixed 0.1 s in the asynchronous alternative, full autonomous driving acceptance and the original 100 ms P95 source-to-command target. Retained Phase 7C live P95 was 120.5–132.0 ms. |
| Live outstanding | Reproducible exact-frame RGB/LiDAR, the original 99/100 world-frame gate, integrated stopping lead and cut-in, containment, and a qualified candidate demonstration. Current scheduled pairing was 0/30. |

[Requirements CSV](../results/phase_10d_requirements_traceability.csv) · Final availability report

**240 tests passed**, and `pip check` reported no broken requirements in `smart_vehicle`. Phase 5B distance, velocity and tracking matched exactly. Calibration, sensor, simulation and fusion configuration hashes matched the recorded baseline values. The in-use inset is still 0.08, and the pre-existing adaptive options are opt-in and outside the release scope. HEAD, main and peeled v1.0.0 remain at `281d3b4030323fc32b6473828af657f87bc29766` on the existing development checkout. The index is empty. Operations were confined to this project and read-only checks of its existing environment and archives. No CARLA process or RPC listener was observed during the check. CARLA was not launched.

Publication scope and limitations are summarized in the [release notes](../RELEASE_v1.1.0.md).

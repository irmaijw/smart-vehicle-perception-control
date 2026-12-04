# Phase 7 requirements traceability

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

The CSV is the run-level record. Each row maps a requirement ID to its case, run, threshold, measured result, status and saved evidence. The frozen matrix and supplemental rows remain separately identifiable by configuration ID. A blocked fixture is neither a pass nor a completed acceptance trial. The 100 ms latency gate is reported independently of the functional run status.

| Requirement IDs | Applicable cases | Evidence |
| --- | --- | --- |
| ACTUATORS, COLLISION, SYNC, CLEANUP, LATENCY | TC-001 to TC-009 | Frame telemetry and per-run cleanup/resource JSON |
| SPEED, OVERSHOOT, FALSE_AEB, WAYPOINT | TC-001 | Speed, cross-track error and actuator trace |
| ACC, F1, RANGE, DISTANCE, VELOCITY | TC-002 | Exact-frame instance evaluation and fused/track outcomes |
| AEB, AEB_RESPONSE | TC-003 | Estimated and independent gap, TTC, stopping distance, brake and response timing |
| HAZARD, CUT_IN_TRACK | TC-004 and TC-005 as applicable | Detection matching and controller state trace |
| FAULT, RECOVERY, FAULT_FRESHNESS | TC-006 and TC-007 | Independently injected outage and state/command trace |
| CALIBRATION, CALIBRATION_RANGE | TC-008 | Nominal-reference pixel projection and independent object distance |
| WEATHER | TC-009 | Measured detection, fusion and control in predefined weather |

Traceability CSV (local evidence) · Run metrics (local evidence) · Failure analysis CSV (local evidence)

# Future research

Development for this portfolio release is complete. The backlog below describes work that would be needed to strengthen the evidence.

| Open question | Evidence required |
|---|---|
| Can live RGB and LiDAR satisfy the original exact-frame gate again? | A reproducible environment with both frame IDs and acquisition timestamps recorded before joining, reason-coded expiry and snapshot misses, and at least 99 valid exact pairs across 100 consecutive expected frames. Confirm actual world timing and graceful teardown. [Availability outcome](../reports/phase_10c1_final_availability_analysis.md) |
| When is a corridor demonstrably clear? | Independent near-field visibility and free-space labels, including occlusion and sparse returns. Evaluate occupied, observed clear and unknown separately before changing CAUTION. [Occupancy limits](../reports/phase_7d_validation.md) |
| Does steering keep the full vehicle within the assigned route? | Continuous swept footprint against complete lane polygons and direction-compatible route choices, including intersections and upstream geometry at spawn. Verify valid road-to-road cut-ins from drivable lanes. [Geometry findings](../reports/phase_10a_root_cause_analysis.md) |
| Does AEB activate reliably under intended hazards? | Measured feasible approach speeds and gaps, cross-site stopping leads, valid cut-ins, explicit activation criteria, and independent stopping and separation data. Preserve unsuccessful activation results. [Offline preconditions](../reports/phase_10c2_offline_control_validation.md) |
| Can the integrated system meet 100 ms source-to-command P95? | Timestamped capture-to-actuator profiles on matched live scenarios, separately accounting for sensor transport, queueing, inference, tracking and actuator handoff. [Requirements traceability](../results/phase_10d_requirements_traceability.csv) |

The existing offline harness supports controlled regression work. Integrated CARLA and real-vehicle acceptance require separate validation.

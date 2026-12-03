# Known limitations

- Full autonomous-driving acceptance failed. The prototype is scoped to CARLA and map-assisted route tracking.
- Seed 47 valid matched range was 66.4% against 90%. Phase 5B nominal holdout performance applies to its saved conditions.
- The corridor experiment emitted no OBSERVED_CLEAR decisions. It retained CAUTION and did not establish safe release under unobserved space. The live pedestrian cuboids were unavailable for independent recomputation. The historical showcase had a 24-second longest stop.
- Direction-compatible junction replay resolved disputed lane assignments locally. Truncated start geometry and discrete footprint sampling leave full-route swept containment unresolved.
- Earlier fixtures produced live emergency braking, including cross-site pedestrian activation. Cross-site stopping-vehicle repeatability and feasible road-to-road cut-in remain unvalidated.
- Six fault trials passed the revised protocol and failed the original full-trace synchronization gate. Both outcomes are retained.
- Retained source-to-command P95 was 120.5–132.0 ms against 100 ms. Hardware and configuration limit the inference to the recorded workload. No hard real-time result was established.
- CARLA previously exited during the Town04_Opt transition. Root cause remained unresolved. Town01 is the saved showcase configuration.

Bounded next work is an independent occupancy reference including occlusion and missing rays, then route-associated swept footprint scoring with upstream lane geometry. Repeat measurable following cases before changing association or safety thresholds. [Phase 7D closure](../reports/phase_7d_validation.json)

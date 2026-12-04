# Phase 7 live procedures

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

Use the existing recovered CARLA engine on Town01. Check port 2000, CARLA processes and established clients before starting. The live runner verifies the idle asynchronous world and local exclusive ownership before each scenario, applies the existing guardrails before GPU work and during each scenario, and checks actor absence and advancing asynchronous ticks afterward. Rendering uses the Phase 6B Low windowed profile. If the engine becomes unresponsive, preserve diagnostics and follow the approved recovery procedure before a separate attempt.

[Historical machine-local commands or console output omitted.]
Use fresh alphanumeric batch identifiers when reproducing a run. The saved p7accept batch is immutable. Reports read existing batch evidence and recompute the summary. The runner emits raw control CSVs with a legacy phase_6 prefix and distinct batch/run suffix. Run JSON, independent perception rows and actual screenshots live within the batch directory. Selection of road sites is deterministic by seed but actual road and lane IDs come from the run evidence. The mode name aeb uses a scripted lead stop and the existing actuation path. Instance camera measurements are used solely for evaluation. Faults suppress the selected measurement delivered to perception and do not simulate sensor electrical failure. The live dashboard remains available through the separate Phase 6B launch procedure.

After all p7accept runs finish and the server is idle, run the separately predeclared cut-in sites.

[Historical machine-local commands or console output omitted.]

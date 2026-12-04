# v1.1.0 — Offline Control and Safety Improvements

Smart Vehicle Perception, Sensor Fusion & Control System is a **research-oriented simulation prototype**. This release adds a deterministic one-dimensional longitudinal test harness and three evidence-based control changes. It preserves the v1.0.0 camera/LiDAR calibration, YOLO detection, fixed-inset fusion, Kalman tracking, PI controller architecture, ACC and AEB thresholds.

## Changes from v1.0.0

- Prevent accumulated positive cruise integral from continuing to drive overshoot once the vehicle reaches the target.
- Treat an expired or future-dated in-corridor range carried as fresh as unresolved. Continue to give valid emergency braking priority.
- Apply brake priority when a command requests both throttle and brake.
- Add development and held-out synthetic scenarios with actuator delay, perception delay, interruptions and traceable outcome gates.
- Publish the offline report, scenario dataset, four plots and requirements traceability.

## Validation

Development improved from 5/9 to 7/9 passes and the separate holdout improved from 2/6 to 4/6. Cruise overshoot fell from 13.29% to 1.81% in development and from 13.54% to 2.54% in holdout. Unsafe stale-range commands fell from 39 and 40 to zero in the respective sets. A conflicting 0.40 throttle / 0.60 brake request now applies 0.00 throttle / 0.60 brake. Both arms recorded zero collisions in these simplified scenarios. One close stationary-obstacle fixture activated full AEB with a 1.40 m minimum gap. Four other required activation gates failed.

Historical Phase 5B recorded holdout evidence showed 99.39% matched distance coverage, 0.167 m distance MAE and 0.040 m/s post-initialization relative longitudinal velocity MAE. Those results are distinct from this release's offline controller model. [Offline validation](reports/phase_10c2_offline_control_validation.md) · [Final reproduction](reports/phase_10d_final_validation.md) · [Requirements](results/phase_10d_requirements_traceability.csv)

## Compatibility and reproduction

Use Windows x64 and Python 3.11 with the documented project dependencies. The CARLA Python client is needed by the actuator probe; a running CARLA server and model weights are unnecessary for the offline harness. Use a history-bearing Git clone that includes protected commit `281d3b4030323fc32b6473828af657f87bc29766`. Source ZIP downloads do not contain its Git objects. The separate historical replay needs the original local Phase 5B capture manifest and recordings. [Installation and reproduction](docs/reproduction_guide.md)

```powershell
git cat-file -t 281d3b4030323fc32b6473828af657f87bc29766
python -B -m scripts.phase_10c2_offline_control
python -B -m pytest -q -p no:cacheprovider
python -m pip check
```

## Known limitations

Live RGB/LiDAR exact-frame synchronization remains unresolved. The scheduled asynchronous experiment delivered valid RGB and LiDAR in all 30 bins but paired **0/30**. Fixed 0.1-second asynchronous world stepping remains unmet. Integrated autonomous driving acceptance and the 100 ms source-to-command P95 requirement remain unmet. Simplified offline dynamics do not establish equivalent behavior in CARLA or a real vehicle. This software is not intended for production automotive safety use.

Original project source is licensed under [GNU AGPL-3.0](LICENSE). Obtain simulator binaries, Unreal assets, and model weights from their publishers under the applicable terms. [Third-party notices](THIRD_PARTY_NOTICES.md)

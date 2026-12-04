# Phase 2 engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**PASS. Ready for approval.** On 2026-12-02 at 17:15 Taipei time, the final run passed every staged CARLA workload. The combined suite captured 100 of 100 complete synchronized packets and replayed all 100 successfully. The controlled interruption produced one explicit missing-LiDAR packet. Sensor and ego cleanup and world settings restoration passed.

The run reused the running CARLA 0.9.16 server on Town01 and the matching 0.9.16 client in `smart_vehicle` with CPython 3.11.18 x64, NumPy 1.26.4, OpenCV 4.11.0.86, PyYAML 6.0.4, and pytest 9.2.0. The world settings readback confirmed synchronous mode, a 0.1 s fixed delta, and rendering enabled. The existing simulator was supplied as Low graphics. This run did not relaunch it or independently inspect the graphics quality preset.

## Applied sensor configuration and lifecycle

The Audi TT local bounding-box top was 1.3853 m. The camera, LiDAR, and GNSS mounts cleared that height. The configured mounts were used without adjustment. The ego stayed parked under brake during acquisition. Each stage used a newly spawned owned ego and cleaned it up after its sensor actors.

| Sensor | Combined actor ID | Applied CARLA attributes | Rigid mount (x, y, z), metres |
| --- | ---: | --- | --- |
| RGB | 253 | `sensor.camera.rgb`, 640 × 480, 90° FOV, 0.1 s tick | 1.5, 0, 1.6 |
| LiDAR | 254 | `sensor.lidar.ray_cast`, 32 channels, 50 m range, 32,000 points/s, 10 Hz, 0.1 s tick | 0, 0, 2.0 |
| GNSS | 255 | `sensor.other.gnss`, 0.1 s tick | 0, 0, 1.8 |
| IMU | 256 | `sensor.other.imu`, 0.1 s tick | 0, 0, 0 |
| Collision | 257 | `sensor.other.collision`, event-driven | 0, 0, 0 |

All six-axis mount fields and observed actor attributes are in the recording metadata and JSON. All rotation fields were zero. Periodic payloads retained measurement world poses and original timestamps. Collision listener registration, stop, and destruction passed live. The nominal run emitted zero collision events. The decoder was tested with a synthetic fixture and live collision-event generation was **NOT RUN**.

## Acceptance and frame synchronization

| Criterion | Status | Evidence |
| --- | --- | --- |
| Ego-only baseline | PASS | 16/16 evaluated ticks and verified ego cleanup |
| RGB-only acquisition | PASS | 16/16 valid RGB frames |
| LiDAR-only acquisition | PASS | 16/16 valid finite point arrays |
| GNSS and IMU acquisition | PASS | 16/16 complete packets with valid GNSS and IMU payloads |
| Five-sensor lifecycle | PASS | All five attached. Each listener stopped and each sensor was absent from a fresh snapshot before ego cleanup. |
| Nominal synchronization | PASS | 100 complete, 0 incomplete, **100%** against the ≥99% target |
| Exact frame and timestamp matching | PASS | Frames 411085–411184, exact ID join, 0.0 s measured maximum sensor-to-world timestamp error with 0.0001 s tolerance |
| RGB and LiDAR representation | PASS | RGB uint8 480 × 640 × 3, 1,554–1,687 finite float32 LiDAR rows per packet with four columns |
| GNSS and IMU payload validity | PASS | 100 valid measurements for each in the combined run |
| Bounded capture and resource guardrails | PASS | Nominal peak occupancy 6 of 24 frame buckets, no periodic or collision overflows, and no resource warnings in the final run |
| Controlled interruption | PASS | Dropped LiDAR at frame 411366. 15/16 complete, exactly one missing LiDAR, zero stale, zero overflows, peak 7 of 24 buckets, and normal cleanup. |
| Recording and independent offline replay | PASS | All 100 rows and payloads validated. Disk bytes matched the writer accounting. |
| Actor cleanup and settings restoration | PASS | Each stage verified cleanup and restored settings. Independent fresh readback confirmed no remaining test actor IDs and asynchronous Town01 with no fixed delta. |
| Automated tests | PASS | 66 passed, including 32 Phase 1 tests. The separate Phase 1 regression run also passed all 32. |
| Live collision-event generation | NOT RUN | No deliberate collision. Synthetic decoder test passed. Event generation was optional. |

The combined run recorded zero missing measurements for each periodic sensor, zero duplicates, zero stale or out-of-order arrivals, zero discarded measurements, and zero decode errors. The combined join recorded one timeout during the excluded warm-up. Eight warm-up frames and six trailing pipeline ticks are outside the 100-frame denominator. The largest observed callback delay after world tick return was 16 ms for every periodic stream. Mean delays were 5.24 ms for RGB and 0.73 ms for LiDAR, GNSS and IMU, across 107 accepted measurements per stream including warm-up. This is a host-side arrival delay across overlapping work, with a coarse monotonic clock and no hardware timing interpretation.

## Recording and visual evidence

- Final recording directory is `[local path]`.
- The recording used **46,227,345 bytes (44.09 MiB)** under the 500 MiB cap, including 100 PNGs, 100 NPY arrays, and the manifest and metadata. The separate replay command returned 100 complete packets, no errors, and zero collision events.
- Representative RGB (local evidence) and LiDAR top view (local evidence) were exported from recorded frame 411085. The top view is sensor-local and uses a 10 m grid.
- [Frame synchronization CSV](../results/phase_2_synchronization.csv), system resource CSV (local evidence), and [machine-readable validation](phase_2_validation.json) contain the measured evidence.

## Resource and performance results

Total Windows-usable RAM was 15.21 GiB. The RTX 5060 Laptop GPU reported 8,151 MiB total VRAM. The first final-run sample measured 11.85 GiB RAM used and 3.36 GiB available, with 3,217 MiB VRAM used and 4,683 MiB free. Across the 28 final-run samples, peak used RAM was **11.89 GiB** and peak used VRAM was **3,221 MiB**.

| Stage | Samples | Lowest available RAM (GiB) | Peak used VRAM (MiB) | Lowest free VRAM (MiB) |
| --- | ---: | ---: | ---: | ---: |
| Ego only | 4 | 3.357 | 3,217 | 4,683 |
| RGB only | 4 | 3.341 | 3,219 | 4,681 |
| LiDAR only | 4 | 3.343 | 3,219 | 4,681 |
| GNSS and IMU | 4 | 3.321 | 3,219 | 4,681 |
| Combined | 7 | 3.383 | 3,221 | 4,679 |
| Interruption | 5 | 3.372 | 3,218 | 4,682 |

The nominal 1 s sampling interval was supplemented by before-world, before-attachment, after-attachment, and end-of-capture samples. The baseline includes the already-running simulator. RAM and VRAM values are system-wide and GPU-wide. Samples can miss short transients, and paging was not measured separately.

The combined run covered **9.900 s** of simulation time in **2.688 s** of elapsed wall time between first and last evaluated tick returns, for **3.68× RTF**. Full stage wall time was 4.288 s. Across the stage, summed world-tick RPC calls took 0.195 s, packet collection took 0.760 s (including the warm-up timeout), and frame encoding and writing took 2.548 s. These measurements overlap asynchronous callback activity. The recorder was the largest of the three timed foreground components.

Phase 1 peaked at 11.89 GiB RAM and 7,119 MiB VRAM in its initial Town10HD_Opt-to-Town01 run. Its corrected Town01 run peaked at 3,205 MiB VRAM and reached 28.79× RTF without sensors or recording. The maps, workload, timing windows, and sampling points differ. Phase 2 only validates the short parked-ego acquisition workload. Simultaneous YOLO inference and long-duration performance remain untested.

## Failures, corrections and limitations

- First pytest attempts encountered temporary-directory creation and ACL errors. The synthetic recording fixtures now create unique writable directories under the project's ignored cache. Final suite and separate regression tests passed.
- The first live RGB stage collected 16 valid frames but failed to verify callback stop because the installed binding exposes `is_listening` as a method. The cleanup now calls the binding when callable and verifies the fresh actor snapshot.
- The first corrected incremental run passed ego, RGB, LiDAR, and GNSS plus IMU, then the workspace sandbox blocked creation of the user-authorized C: recording directory. Scoped execution access enabled recording.
- Two subsequent Python processes exited with Windows access violation while using the borrowed LiDAR buffer. They wrote 99 and 9 manifest rows in distinct partial recordings, both preserved. Fault tracing identified the failure in NumPy's NPY write path. The LiDAR decoder now makes one owned copy while the native callback sample is alive. A unit test mutates the borrowed source buffer and verifies the decoded points remain intact.
- The initial crash readback listed no actors before the client had a fresh synchronous snapshot. A later fresh tick found the sensor groups and parents from both interrupted runs. After restoring asynchronous settings, recovery matched the IDs to each partial recording's metadata, destroyed the ten matched sensors and two matched ego actors, and verified absence. The corrected final run independently verified its own cleanup.
- No live collision was triggered. CARLA cached map assets during normal use. The initial virtual transforms provide repeatable inputs for Phase 3 geometric calibration. Calibration, perception, fusion, tracking, and autonomous control remain outside this phase.

## Files and commands

Added `configs/sensors.yaml`, `src/sensors/{__init__,config,measurement,sensor_manager,camera,lidar,gnss,imu,collision,synchronizer,recorder,replay}.py`, `scripts/{sensor_smoke_test,replay_sensor_data}.py`, `tests/conftest.py`, the five `tests/test_sensor_*.py` modules, and the Phase 2 acquisition guide (local evidence). Updated `README.md` and `.gitignore`. Wrote the two Phase 2 reports, the two CSVs, and the two representative PNG files. Phase 0 and Phase 1 source, tests, reports, and recorded evidence were preserved.

- Inspected the existing workspace, Phase 0/1 implementation and reports with `rg`, `Get-Content`, and `Get-ChildItem`. Checked the server and installed environment with `conda run -n smart_vehicle --no-capture-output python -B -m scripts.smoke_test --preflight`.
- Ran `conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider`. Early attempts used `--basetemp .pytest_cache/phase2`. The independent regression run used the final command with `tests/test_simulation_config.py`.
- Ran `conda run -n smart_vehicle --no-capture-output python -B -m scripts.sensor_smoke_test` to verify the initial workloads. Scoped recording runs used the same command, with `-X faulthandler` for diagnosis and the corrected validation.
- Used dedicated-environment `python -B -c` CARLA checks to inspect the listener binding, verify simulator state, and recover exact project-owned actor IDs following the crashes. Verified the final asynchronous world and actor absence on a fresh frame.
- Ran `conda run -n smart_vehicle --no-capture-output python -B -m scripts.replay_sensor_data <recording-path>` for the independent offline replay. Used PowerShell to validate CSVs, count recording bytes, and cross-check the JSON.

Phase 2 ends here. Phase 3 requires explicit approval.

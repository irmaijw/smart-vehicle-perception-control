# Phase 1 engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**PASS. Ready for approval.** On 2026-12-02 Taipei time, CARLA 0.9.16 loaded Town01 from Town10HD_Opt. The corrected smoke test verified a complete ego lifecycle, fixed-step timing, acceleration, braking, and restoration of world settings on Town01. See the [machine-readable report](phase_1_validation.json) and [66-frame CSV](../results/phase_1_smoke_test.csv).

## Verified environment

The test ran from `[local path]` using the Python 3.11.18 x64 interpreter in `smart_vehicle`. The simulator executable existed at `[local path]`. The CARLA client and server both reported 0.9.16 on localhost port 2000. The test reused the running simulator.

| Package | Installed version |
| --- | --- |
| carla | 0.9.16 |
| numpy | 1.26.4 |
| opencv-python | 4.11.0.86 |
| scipy | 1.17.1 |
| pandas | 3.0.6 |
| matplotlib | 3.11.2 |
| PyYAML | 6.0.4 |
| pytest | 9.2.0 |

All eight imports succeeded. `pip check` reported no broken requirements.

## Integration results

| Criterion | Status | Evidence |
| --- | --- | --- |
| Dedicated environment and compatible RPC connection | PASS | Python 3.11.18 x64, matching client and server versions |
| Town01 availability and load | PASS | First run loaded `Carla/Maps/Town01` from `Carla/Maps/Town10HD_Opt`. Corrected run reused Town01. |
| Synchronous fixed timestep | PASS | Settings readback confirmed synchronous mode, 0.1 s fixed delta, and ten physics substeps of up to 0.01 s. |
| Ego spawn and spectator updates | PASS | `vehicle.audi.tt` spawned on attempt 1. Spectator transform updates completed during the run. |
| Movement under throttle | PASS | Settled at 0.0055 m/s. After throttle, horizontal displacement was 2.940 m and speed reached 1.166 m/s (4.198 km/h), a gain of 1.161 m/s. |
| Deceleration under braking | PASS | Speed dropped by 1.166 m/s to 0.000 m/s. |
| Frame and timestamp integrity | PASS | 66 consecutive frames, IDs 83008–83073. Timestamps 81.264400–87.764400 s. Maximum timestep error 1.49 × 10⁻⁹ s against a 0.0001 s tolerance. |
| Ego cleanup | PASS | CARLA acknowledged actor 198 destruction. At cleanup frame 83074, the actor was absent. |
| World settings restoration | PASS | All captured fields matched after cleanup, including asynchronous mode and no fixed delta. The map remained Town01. |
| Resource and performance evidence | PASS | Five samples in the corrected run, with no pressure threshold crossed. |
| Automated configuration and actuator tests | PASS | 32 passed with no failures, errors, or skips in the corrected run. |

The measured frame window simulated 6.500 s in 0.2258 s of wall time, for a real-time factor of **28.79×**. Total smoke command work measured inside the script took 4.202 s, including preflight and settings handling. The RTF applies only to this short run with one car, no attached sensors, and Town01 already loaded.

## Resource measurements

Windows reported 15.21 GiB usable physical RAM. The RTX 5060 Laptop GPU reported 8,151 MiB total VRAM. Values below are system-wide RAM and total NVIDIA framebuffer usage, with no attribution to individual processes.

| Sample | RAM used | RAM available | VRAM used | VRAM free |
| --- | ---: | ---: | ---: | ---: |
| First-run baseline on Town10HD_Opt | 11.19 GiB | 4.03 GiB | 7,119 MiB | 781 MiB |
| First run after Town01 load | 11.88 GiB | 3.33 GiB | 3,628 MiB | 4,272 MiB |
| Corrected-run baseline, Town01 already loaded | 11.87 GiB | 3.35 GiB | 3,204 MiB | 4,696 MiB |
| Corrected-run brake phase | 11.86 GiB | 3.35 GiB | 3,205 MiB | 4,695 MiB |

Across the first run, the sampled peaks were 11.89 GiB used RAM and 7,119 MiB used VRAM. The corrected run peaked at 11.87 GiB used RAM and 3,205 MiB used VRAM. Both baselines were taken with CARLA running. The nominal tick-loop sampling interval was 1 s, with additional samples at each phase end. These are sampled peaks and the blocking map load can hide transients. NVIDIA's reported total, used, and free counters can differ by the framebuffer reservation.

## Errors and limits

- The first pytest run had 28 passes and four fixture setup errors because pytest could not create locks in the default Windows temporary directory. The invalid YAML cases now supply in-memory text to the same configuration loader.
- The first live run recorded 66 frames and restored world settings, but failed its immediate actor lookup after CARLA acknowledged destruction of actor 197. The corrected cleanup waits for a new synchronous snapshot and verifies actor absence there. An independent readback confirmed that both actor 197 and actor 198 were absent and Town01 was running asynchronously with no fixed delta.
- CARLA logged Town01 navigation and cache misses. This workload uses neither pedestrians nor Traffic Manager. Their behavior remains untested.
- Map replacement discarded the previous world and its actors. Settings restoration reapplies captured settings on the active Town01 world. The former map and its actors remain outside restoration.
- The launcher was syntax-checked and the already-running CARLA instance was reused. No screenshots were captured. Combined sensor and YOLO workloads, deterministic replay across runs, and performance under load remain untested.

## Commands run

- `Get-Location`, workspace listing, and `Test-Path` for the simulator executable.
- `nvidia-smi --query-gpu=memory.total,memory.used,memory.free --format=csv,noheader,nounits`.
- An initial inline `conda run ... python -c` RPC probe failed due to PowerShell argument quoting. The module-based preflight succeeded.
- `conda run -n smart_vehicle python -B -m scripts.smoke_test --preflight`.
- `conda run -n smart_vehicle --no-capture-output python -B -m scripts.smoke_test`, executed twice.
- `conda run -n smart_vehicle python -B -m pytest -q -p no:cacheprovider` and the same command with `--no-capture-output` after the fixture fix.
- `conda run -n smart_vehicle --no-capture-output python -B -m pip --disable-pip-version-check check`.
- The piped-stdin snapshot probe returned no output. A read-only inline snapshot check using `conda run -n smart_vehicle --no-capture-output python -B -c` confirmed actor absence and the restored settings. PowerShell checked the CSV and launcher syntax, and `conda run -n smart_vehicle --no-capture-output python -B -m json.tool reports/phase_1_validation.json` validated the final report.

## Files and engineering scope

Added `.gitignore`, `requirements.txt`, `README.md`, `configs/simulation.yaml`, both `src` package initializers, and `src/simulation/{config,carla_client,world_manager,vehicle_manager}.py`. Added `scripts/launch_carla.ps1`, `scripts/smoke_test.py`, `tests/test_simulation_config.py`, `docs/phase_1_setup.md`, this report, its JSON companion, and the measured CSV. Created `results/` and `screenshots/`. Phase 0 files remain in place.

The foundation uses validated configuration, RPC version matching, fixed-step physics, seeded spawn retries, frame-consistent telemetry, bounded manual actuator commands, and scoped actor cleanup. This is an educational simulation project. Phase 2 remains pending explicit approval.

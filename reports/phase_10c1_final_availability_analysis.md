# Phase 10C.1 final availability analysis

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

Run `asyncAvail2026120413053077da9348` showed that scheduled asynchronous RGB and LiDAR can both deliver valid data while Town01 advances. It failed the exact-frame diagnostic at **0/30**. The simulator stayed responsive through teardown. Worker JSON (local evidence) · Worker traceback (local evidence) · Launcher JSON (local evidence) · Unreal stdout (local evidence)

## Live evidence

| Stage | Verified observations |
|---|---|
| A, passive | Frames 271 to 275 before attachment. CARLA version RPC returned 0.9.16. |
| B, RGB only | RGB actor 198 attached with 0.1 s emission. Frame 282 immediately after attachment, then 349. Three valid RGB-only images. |
| C, LiDAR attachment | World frame 349 before attachment, 352 immediately after, and 354 at the advancement check. LiDAR actor 199 read back 0.1 s emission. |
| D, dual delivery | Continued advancement to frame 417. Cumulative valid counts reached six RGB and three LiDAR. |
| E, pairing | Scored simulation time [6.455420, 9.455420) s. Last acquisition snapshot frame 1307 at 9.757304 s. Final counters were 1,036 world callbacks, 42 decoded and valid RGB deliveries, and 39 decoded and valid LiDAR deliveries. Last valid RGB was frame 1297 at 9.715590 s and last valid LiDAR was frame 1305 at 9.750006 s. |
| F, cleanup | Both callbacks stopped locally and RGB, LiDAR and ego destruction returned true. Independent passive snapshots advanced from 1311 to 1312 with no dynamic actors left and settings matching pre-acquisition readback. Graceful process exit and port 2000 clearance verified. |

| Interval in ms | Minimum | Median | P95 | Maximum |
|---|---:|---:|---:|---:|
| World step | 2.840 | 3.891 | 5.595 | 40.141 |
| Valid RGB interval | 97.043 | 99.848 | 102.361 | 103.798 |
| Valid LiDAR interval | 97.245 | 99.940 | 102.957 | 103.682 |

Peak inbox occupancy was two sensor records and six pending frame IDs. No overflow was recorded. Version RPCs succeeded through Stage E, the two-second watchdog did not trigger, and there was no resource abort. Startup headroom was 8.59 GiB RAM and 7050 MiB VRAM. Across launcher and worker samples, peak use was 11.99 GiB RAM and 5524 MiB VRAM, and minimum available headroom was 3.22 GiB and 2376 MiB respectively. The dedicated engine log was absent; the launcher verified Unreal stdout. The worker JSON contains the final cumulative stage checkpoints, with no separate checkpoint files for this run.

## Failure mechanism and scope

**Category C is the confirmed outcome.** The world and both streams continued progressing, every bin contained at least one valid delivery from each stream, and none yielded a usable exact-frame pair. Sixty pending frame entries expired and zero pairs reached acceptance. No timestamp mismatch was recorded. Because the worker only measures timestamp skew after matching IDs and finding a snapshot, an absent mismatch counter does not show that sensor timestamps matched. Pair ages and callback skew are unavailable. The saved evidence does not retain all pre-join frame IDs and arrival times, so it cannot quantify different sensor IDs versus same-ID candidates lost to snapshot availability or age. Independent sensor scheduling is consistent with the outcome, but its contribution to each bin and any scoring defect remain unproven. The primary failure was the explicit coverage gate. No secondary cleanup failure was reported.

The original fixed 0.1 s requirement remains unmet and the historical 99/100 consecutive-world-frame gate was not evaluated by this diagnostic. The result supplies no live source-to-command latency measurement.

## Simulator recovery disposition

| Evidence | Outcome |
|---|---|
| Historical synchronous acquisition | Phase 2 recorded and replayed 100/100 complete synchronized packets. Phase 5B and Phase 6B preserved live synchronous evidence in their recorded configurations. [Phase 2](phase_2_validation.md) · [Phase 5B](phase_5b_validation.md) · [Phase 6B](phase_6b_validation.md) |
| Current synchronous RGB recovery | Forced-DX11 owned-buffer and metadata-only runs stalled after RGB attachment. Later bounded timeout and initialization variants did not restore acquisition; the clean 0.9.16 install did not restore synchronous RGB. [Tick diagnosis](phase_10c1_tick_stall_diagnosis.md) · [Final recovery strategy](phase_10c1_final_recovery_strategy.md) |
| Asynchronous RGB only | Official Test A inspected 100 valid 640 x 480 RGB buffers. [Test A](phase_10c1_official_a_pixel_verification.md) |
| Every-frame asynchronous RGB/LiDAR | Warm-up delivery occurred. Last observed world frame 332 preceded scoring at 337. Pairing was 0/100, and actor destruction timed out before verified process exit. [Every-frame analysis](phase_10c1_async_pairing_failure_analysis.md) |
| Scheduled asynchronous RGB/LiDAR | Both sensors and the world advanced, but exact pairing was 0/30. Cleanup passed in the final run. |
| CARLA 0.9.15 | Windows Code Integrity blocked ChronoEngine.dll before the RPC listener opened. Acquisition was never exercised. [Startup evidence](phase_10c1_carla015_startup_failure.md) |

Conclude equivalent simulator experiments. The current blocker is reproducible live exact-frame acquisition suitable for integrated acceptance. The offline completion plan (local evidence) preserves historical evidence and defines work that can proceed independently.

## Offline integrity

235 regression tests passed. Phase 5B archived holdout primary distance, velocity and tracking matched exactly. Sensor and simulation configuration hashes match previously verified values; `configs/calibration.yaml` matches the baseline Git blob `516d9a342ae4aaf8a94b4402de964601d09425e9`. HEAD, `main` and peeled `v1.0.0` remain at `281d3b4030323fc32b6473828af657f87bc29766`, with the development branch checked out and no staged changes. Only the two requested documents were authored. No simulator was launched during this analysis; no active CARLA process or port 2000 listener was observed.

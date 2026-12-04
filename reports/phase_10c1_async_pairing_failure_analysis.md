# Phase 10C.1 asynchronous pairing failure analysis

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

Run `asyncPairVar20261204123818e065385a` completed timing setup and the full scoring loop. **Zero of 100 expected frames paired.** Cleanup then failed independently. Worker JSON (local evidence) · Traceback (local evidence) · Launcher JSON (local evidence) · Unreal stdout (local evidence)

| Evidence | Observed result |
|---|---|
| Timing setup | Town01, asynchronous variable-step, rendering enabled. Setup frames 317–320 had a 2.398 ms minimum, 2.535 ms median, 4.697 ms P95 and 5.056 ms maximum step. Setup simulation-to-wall ratio was 0.992. |
| Actors and callbacks | Ego 197, RGB 198, LiDAR 199. Both sensors read back `sensor_tick=0`. Both delivered data after the post-attachment anchor. The worker counted 4 world callbacks, 2 decoded RGB deliveries and 4 decoded LiDAR deliveries in its scoring inbox, all before the first eligible frame. Callbacks before that inbox was installed are excluded from those counts. |
| Window and last frames | Anchor 328. Scored frames 337–436 all timed out over 30.063 s. Last observed world frame was 332 at 5.454828009 s. Last individual sensor frame IDs were not retained. |
| Buffers and pairing | Zero scored valid RGB buffers, zero scored valid LiDAR buffers and 0/100 pairs. Warm-up deliveries passed decoding; the scored RGB pixel and nonempty LiDAR checks were never applied to them, so warm-up validity against the full gate is unknown. |
| Timing and bounds | Scored timestep distribution, sensor timestamp gap, callback gap and measurement age are unavailable. Peak scored queue occupancy was 0 of 24, with no recorded overflow. |
| Resources | Startup 8.41 GiB free RAM and 7080 MiB free VRAM. Minimum sampled headroom was 3.04 GiB and 2405 MiB respectively. Peak sampled VRAM use was 5495 MiB. No resource warnings or abort occurred. |

## Failure ordering and cleanup

The evidence shows an acquisition failure before teardown. CARLA stopped delivering observed world snapshots at frame 332, before the scoring window. The traceback contains only the sensor cleanup exception because the original probe checked the pairing gate after leaving the acquisition scope. There is no evidence of an earlier Python exception in this run. The cleanup ordering also allowed an exception during teardown to replace a body exception in a future run.

The stop path recorded `callback_stopped=true` for both sensors. This verifies the local post-stop listening state with no reported stop exception. It does not establish server-side streaming state or exclude an in-flight callback. LiDAR, RGB and ego destruction each timed out at 8 s and returned false. A passive 5 s snapshot wait subsequently failed, so actor absence and world-settings equality could not be verified. The worker had made no world-settings mutation. Transport and snapshot failures confirm unresponsiveness to those operations; they do not identify an engine-level cause. The loss of observed advancement preceded sensor shutdown, so the evidence does not support attributing the initial stall to teardown ordering.

Official asynchronous RGB Test A successfully used stop, destroy and passive snapshot verification. Phase 2 uses the same sensor and ego managers, with its original synchronous harness able to verify removal on an owned tick. The probe retains the shared lifecycle and passive verification. The launcher verified graceful exit of its owned CARLA processes and port 2000 clearance. The dedicated engine log was absent. Captured Unreal stdout contained a material sampler warning and render-fence timeout setting, with no recorded fatal rendering error or render-fence timeout event.

## Correction and validation

The probe now evaluates the frozen coverage gate and checkpoints acquisition totals before teardown. It records acquisition, lifecycle teardown and passive cleanup verification errors independently. With simultaneous acquisition and cleanup failures, the acquisition failure remains primary. Cleanup-only failure still fails the run. No ownership, retry, calibration or acceptance changes were made. The fixed 0.1 s requirement remains unmet.

Changed `scripts/phase_10c1_async_pairing.py`, `tests/test_phase_10c1_async_pairing.py` and this report. **23 focused tests and 228 full-suite tests passed.** Phase 5B holdout primary distance, velocity and tracking matched the archived objects exactly. Production sensor and simulation configuration hashes matched previously verified values. The protected refs still resolve to `281d3b4030323fc32b6473828af657f87bc29766`. The current offline process and port check was clear.

Recommended next action, subject to owner approval, is one bounded comparison against the proven asynchronous RGB setup. Keep the original 0.1 s RGB emission and add LiDAR at a 0.1 s interval as the sole change, while logging passive world advancement and short RPC health around attachment and the first deliveries. Treat this as an availability diagnostic: independent sensor emission schedules may place their captures on different world frames. It cannot substitute for the existing 99/100 exact-frame gate. Stop on loss of advancement or failed health check rather than repeating the every-frame run.

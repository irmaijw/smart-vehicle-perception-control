# Phase 10C.1 asynchronous RGB pixel verification and next recovery gate

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

## Official asynchronous Test A

Run `officialA2026120407411313a576aa` passed on Town01 with client/server CARLA 0.9.16. The owned job used Low graphics, windowed 640 x 480, and requested DX11. The worker validated actual delivered image buffers.

| Item | Observed result |
| --- | --- |
| RGB buffers | **100/100** delivered, inspected, and journaled. Every buffer was **640 x 480 BGRA**, **1,228,800 bytes**, with nonuniform color values. |
| Pixel changes | All image color minima were 0. The maximum was 255 for 58 frames and 254 for 42. This proves pixel values were not identical across all buffers. No image hashes or raw images were retained, so per-frame uniqueness or the amount of scene change cannot be established. |
| Ordering | CARLA frame IDs increased from **152 to 2718**; sampled frame increments were 22–28. These are camera samples of an independently advancing world, not consecutive synchronous world ticks. |
| Timing | Image simulation timestamps increased from **5.235384252 s** to **15.134177454 s**, a **9.899 s** span, with 97.05–103.65 ms between samples. The journal did not log per-image wall-clock timestamps, so exact wall acquisition duration is unavailable. Engine stdout creation to final launcher report took **28.22 s**, including startup and shutdown. |
| Resources | Initially **7.89 GiB RAM** and **6,882 MiB VRAM** free. Peak sampled usage was **12.18 GiB system RAM** and **5,687 MiB VRAM**. The run-wide minima were 3.03 GiB RAM and 2,213 MiB VRAM free, with zero resource warnings. This profile did not collect CPU load or GPU utilization. |
| Cleanup | Settings readback matched the original asynchronous world. Cleanup snapshots advanced from frame 2725 to 2726. Actor destruction had no failures and no owned actors remained. |
| Process and port | Worker exited **0**. Simulator shutdown was graceful. The launcher recorded two clear process/RPC port 2000 checks. A later offline check also found no CARLA process or listeners on ports 2000–2002. |
| Engine evidence | Verified 5,524 bytes of Unreal stdout. The absolute log was absent. Stdout includes the recurring material sampler warning and render-fence timeout setting, with no recorded fatal rendering or allocation error. |

Worker JSON (local evidence) · Pixel journal (local evidence) · Worker log (local evidence) · Launcher and telemetry (local evidence) · Unreal stdout (local evidence)

## Test A versus Test B

Test A used the parked ego and one front RGB camera at 640 x 480, 90-degree FOV and a 0.1 s capture interval, with the world's asynchronous variable timestep. The worker attached the camera and registered one bounded image queue. It consumed ordered images while CARLA advanced on its own. It neither required a matching world snapshot per sample nor sent tick cues.

Test B used the official 30 Hz fixed-step procedure with the stock 800 x 600 RGB and semantic cameras attached behind the parked ego before transition. The official class applies synchronous settings, registers world snapshot, RGB and semantic queues in that order, sends one tick cue and then reads those queues sequentially for the exact returned frame. It discards mismatching IDs and completes an iteration only when all three exact-frame items are present. The first world tick returned, but the worker failed inside a queue read. The traceback does not identify which stream timed out, and the worker logged neither that returned frame ID nor queue-level arrival times. Evidence of asynchronous delivery from A does not determine what B's semantic camera or snapshot queue did. Neither harness starts Traffic Manager or enables autopilot. The only synchronous tick owner in B is its worker. [Official example](https://github.com/carla-simulator/carla/blob/0.9.16/PythonAPI/examples/synchronous_mode.py) · Test B failure analysis (local evidence)

CARLA documents that GPU camera output can lag world advancement by a few frames. Additional advances could make pending camera data available, whereas the official example waits for the current frame before sending another cue. This is a testable explanation for a first-iteration queue failure, not proof of the missing stream or that a further cue would have delivered it. The separate project DX11 diagnostic already used a six-tick score pipeline and repeatedly timed out on the ninth tick, even after J removed the preceding warm-up wait. The official first-join failure and project ninth-tick RPC stall should therefore remain separate observations until one test directly links them. The A/B comparison also changes the camera load, geometry and timestep. [CARLA synchrony and camera timing](https://carla.readthedocs.io/en/0.9.16/adv_synchrony_timestep/) · Experiment J comparison (local evidence)

## Next approved experiment

[Historical machine-local commands or console output omitted.]
The command is ready. It preserves forced DX11, Low, Town01, the original calibrated 640 x 480 RGB camera and owned-buffer callback, fixed 0.1 s timestep and original warm-up join. The ninth D_rgb acquisition call alone requests **120 seconds**. Other ticks and the client RPC timeout stay at 8 s. An internal cue RPC can therefore fail sooner. Failed ticks are never reissued. The launcher's 60 s listener gate and **360 s worker limit** leave time for the one long call and bounded cleanup.

The worker flushes per-tick start/end/duration and callback events to its journal. The supervisor samples host CPU utilization, NVIDIA GPU and memory utilization, GPU temperature, RAM and VRAM throughout the wait and monitors the owned job and engine logs. The resource and render-abort paths keep the existing guard thresholds and terminate only the owned simulator. The offline sampler returned all requested activity fields without launching CARLA. Those offline values do not describe Test A.

Allow **2–4 minutes** if the tick stalls to its deadline, potentially less if it completes or fails early. Reports use a unique `results/phase_10c1_rgb120<id>` stem.

- **Observed response:** record the ninth tick's return time and expected/actual matching frame. If it returns late, record the actual delay. A late response does not meet real-time performance criteria.
- **Acquisition pass:** after the ninth tick, complete 30 consecutive scored RGB packets, with warm-up excluded, normal six-frame processing lag, exact frame and timestamp checks, bounded queues, settings and actor cleanup, engine capture and verified shutdown.
- **Timeout or early failure:** classify the actual error and elapsed time. If the ninth call never returns a matching snapshot and bounded health probes time out, report persistent nonresponse within the observed window. Callback arrivals or activity counters can establish partial activity during that wait. They do not establish successful world advancement.
- **Abort:** owner cancellation, confirmed low RAM/VRAM, fatal engine output, or unexpected owned job exit. Retain the partial logs and verify owned shutdown and RPC port clearance. Simulator production settings remain unchanged.

## Conditional recovery if the extended tick fails

Prepare one diagnostic-only **camera-before-sync initialization** arm against the owned-buffer forced-DX11 baseline. Attach the stock RGB camera to the parked ego while the world is asynchronous, then wait for up to three strictly increasing, valid RGB frames within a fixed short deadline. With the same camera still attached, enter fixed 0.1 s sync using the single tick owner, fence and discard all pre-transition frames, and use the existing six-tick delay before consuming the first eligible exact-frame bucket. Exclude the fixed warm-up and stop on the first missing or invalid scored frame. Record the final async camera frame, first sync snapshot, arrival timing by frame, per-tick duration and cleanup. Use 30 strict scored packets as the gate.

This varies camera initialization across the transition while keeping the production camera, callback, cue ownership and scored synchronization criteria fixed. It avoids repeating J's warm-up-only wait change. Do not issue additional cues from a second client or advance after an ambiguous tick failure. If the comparison points instead to the official first-queue barrier, a later independent diagnostic can instrument separate world/RGB/semantic arrival timelines and introduce a bounded six-tick lead while retaining exact frame ID matching. Neither candidate is an automatic production change or authorized live experiment.

## Offline validation

- **196 tests passed**. In particular, the regression test verifies only the ninth tick receives the 120 s override and the ordinary tick sequence resumes if it returns.
- Phase 5B holdout replay matched the saved distance, velocity and tracking summaries exactly.
- PowerShell parsed successfully and `git diff --check` passed. The development branch is `development/v1.1.0-autonomous-driving`. HEAD, main and the peeled v1.0.0 tag resolve to `281d3b4030323fc32b6473828af657f87bc29766`.
- CARLA was not launched. Prior evidence, production algorithms, configuration and resource thresholds were preserved. Awaiting approval before executing the extended diagnostic.

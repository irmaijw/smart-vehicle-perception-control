# Phase 10C.1 Experiments L and M failure analysis

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

Both arms passed the preceding A, B and C stages at 30 measured observations or ticks per stage. Both completed eight RGB acquisition ticks and failed inside the ninth `world.tick()`. The controlled changes to postprocessing and resolution therefore did not remove the recurrent stall on this installation and launch configuration.

| Evidence | L, postprocessing disabled | M, reduced resolution |
| --- | --- | --- |
| Run ID | `rgbL20261204081129979bdd13` | `rgbM20261204081326c88a826d` |
| Effective RGB readback | 640 x 480, 90-degree FOV, 0.1 s interval, `enable_postprocess_effects=false` | 320 x 240, 90-degree FOV, 0.1 s interval, `enable_postprocess_effects=true` |
| Last successful frame / simulation time | 749 / 13.811877854168415 s | 670 / 13.51284770667553 s |
| Failed tick, zero-based | Index 8, expected frame 750 | Index 8, expected frame 671 |
| Wall duration of failed RPC | 8.005468 s | 8.006351 s |
| Valid decoded callbacks | 6, for 742 and 744–748 | 6, for 663 and 665–669 |
| Exact-frame packets | One valid excluded warm-up join (742), one missing RGB (743), zero scored | One valid excluded warm-up join (663), one missing RGB (664), zero scored |
| Queue | Peak and final 5 of 24; no overflow or decode errors | Peak and final 5 of 24; no overflow or decode errors |
| Initial headroom | 8.21 GiB RAM, 6,720 MiB VRAM | 8.33 GiB RAM, 6,742 MiB VRAM |
| Eight samples during failing tick | 5.61–5.79 GiB RAM, 4,986–4,987 MiB VRAM free, 3.90–8.39% host CPU, 0% sampled GPU activity | 5.68–5.86 GiB RAM, 4,982 MiB VRAM free, 4.76–8.28% host CPU, 0% sampled GPU activity |
| World restoration | Timed out | Timed out |
| Simulator shutdown | Graceful, two clear owned-process/RPC-port samples | Graceful, two clear owned-process/RPC-port samples |

The owned decoder verified native dimensions and BGRA length before conversion in the six successful callbacks per arm. Neither arm reached scored pixel validation. Read-only RPC probing immediately after the tick timed out in both. Camera callbacks stopped locally, while owned ego and RGB actor destruction calls returned false. The Unreal stdout captures were both verified at 5,524 bytes. Each contained the recurring non-external material sampler warning and render-fence timeout setting, with no recorded device removal, actual fence timeout or out-of-memory error. Neither absolute Unreal log was emitted. There were no resource warnings in 53 launcher samples for L or 52 for M. CPU/GPU counters describe the host or device, without per-process attribution.

L worker and telemetry (local evidence) · L tick journal (local evidence) · L launcher (local evidence) · L Unreal stdout (local evidence)

M worker and telemetry (local evidence) · M tick journal (local evidence) · M launcher (local evidence) · M Unreal stdout (local evidence)

The repeated ninth-tick failure under both changes does not establish a common internal cause. Experiment K failed earlier after its asynchronous camera initialization. Official asynchronous Test A verified actual pixels on this machine, while the official synchronous example failed after its first world tick returned, inside a queue wait. These prior distinctions remain relevant to the clean-install comparison. There is no basis to repeat these same experiments on the original installation now.

## Installation and storage findings

The original Windows ZIP was present under `[local path]`, **7,812,252,810 bytes**. All members passed a read-only full CRC check. For all **31,417 files**, the extracted `[local path]` content matched the archive in file count, individual sizes and individual CRCs. There were no missing or extra files in that comparison. The read-only ZIP SHA-256 was `0972f26fa3f1c741fbfcb4602b4ccf520415b8f8cf3d06cb83c9502fe8118bd2`.

The official release page identifies [the Windows CARLA 0.9.16 ZIP](https://github.com/carla-simulator/carla/releases/tag/0.9.16) at `https://downloads.carlasim.com/Windows/CARLA_0.9.16.zip`. No published SHA-256 was found alongside that link. The local proxy blocked the remote HEAD probe. A fresh download is preferred to re-establish source provenance if the URL is reachable in the owner's session. The audited local ZIP is suitable as a corruption-checked fallback with the provenance limitation documented. The evidence does not show corruption of the current extracted files.

C: had **491.39 GiB free**, and D: had **54.55 GiB free**. A fresh ZIP plus extracted files, a 2 GiB temporary allowance and a 10 GiB safety margin total **37.34 GiB**. Reserve **40 GiB on C:**. Estimated transfer is approximately **11 minutes at 100 Mbps** or **4 minutes at 300 Mbps**, plus **3–10 minutes** to verify and extract. Actual network throughput was not measured. The clean destination did not exist and was not created.

## Recommended next action

Approve side-by-side extraction into `[local path]` using the execution plan. A genuinely useful comparison also needs a fresh project user directory per run, because both executables can otherwise load the same Unreal Saved settings. The launcher supports a scoped `-UserDir=` request and verifies observed INI placement and shared configuration fingerprints. Windows graphics settings and the driver's per-user caches will still be shared. No automatic reset or driver change is part of the plan.

After preparation and separate live approval, start with the first independent camera-validation arm:

[Historical machine-local commands or console output omitted.]
Then use the separate `Async` and `Sync` arms if the earlier check passes. Each arm has an estimated **1–3 minute** runtime. Sync requires **30/30 consecutive exact-frame RGB buffers**, with 640 x 480 pixels, 90-degree FOV and a fixed 0.1 s timestep. The first failure stops the arm, and existing resource, render and job protections remain active. Verified actor cleanup where applicable, world restoration, isolation, engine capture and port clearance are required. See the execution plan for exact preparation commands, acceptance, staged runs and rollback. Clean-installation execution plan (local evidence)

**Offline validation:** 204 tests passed. Phase 5B matched saved distance, velocity and tracking results exactly. Production fusion and calibration fingerprints were unchanged during preparation. Control and calibration paths show no diff versus protected HEAD and existing development work was preserved. HEAD, main and v1.0.0 resolve to `281d3b4030323fc32b6473828af657f87bc29766`. PowerShell parsing and diff checks passed. No CARLA process or listener on ports 2000–2002 was observed. No archive was downloaded or extracted and no live experiment ran during this turn. Machine-readable findings (local evidence)

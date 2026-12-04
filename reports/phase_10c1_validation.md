# Phase 10C.1 targeted live evidence preparation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**Smoke test blocked during CARLA startup by sustained system RAM pressure.** A single authorized launch was attempted. No accepted simulator frames or raw recordings were produced. The failure evidence has been retained. No second launch, longer recording or Phase 10C.2 work was performed.

| Check | Observed result |
| --- | --- |
| Branch | development/v1.1.0-autonomous-driving |
| HEAD, main, peeled v1.0.0 | 281d3b4030323fc32b6473828af657f87bc29766 |
| Tests before launch | 164 passed. The earlier 160-pass run preceded the four later Phase 10B test cases |
| Tests after evaluation-only preparation | 166 passed, including two new semantic correspondence tests |
| Fixed-inset Phase 5B replay | Saved primary distance, velocity and tracking summaries matched exactly |
| Prelaunch RAM and VRAM | 5.12 GiB available RAM, 6,673 MiB free VRAM |
| Prelaunch free disk | 491.46 GiB on C:, 54.59 GiB on D: |
| Startup guard | 0.33 GiB available RAM, then 0.78 GiB on confirmation. Both below the existing 1 GiB stop limit. No VRAM stop threshold crossed |
| After shutdown | 5.79 GiB available RAM, 6,840 MiB free VRAM. No CARLA process or listener on port 2000 |

The launch used the installed CARLA executable with Town01 requested directly, DX11, Low, windowed 640 × 480 and RPC port 2000. The server later had a listener, but the smoke guard stopped before completing connectivity and map verification or acquiring synchronous control. Sensor synchronization, actor removal and world restoration were therefore not exercised. The child process did not exit after a bounded graceful-close attempt. Only the verified launcher and engine started for this test were terminated. No unrelated processes were touched. No crash diagnosis is inferred from RAM measurements alone.

The new evaluation-only correspondence helper requires exact frame, timestamp and sensor pose, plus a unique spatial match in both directions. Missing and ambiguous points remain unknown. It was tested on synthetic inputs and has not been calibrated on live CARLA semantic returns. The scoring plan keeps these labels outside the runtime pipeline and explains distinct development and holdout site selection, recording caps, trajectory and control metrics, and the known Town01 cut-in constraint.

The next gate is a separately approved smoke retry after checking additional available RAM headroom. An observed reduction of about 4.8 GiB during this attempt makes the available prelaunch figure alone insufficient to certify startup. The 2 GiB warning and 1 GiB protected stop limits remain in place. Longer recordings remain gated on a passing smoke and separate owner approval.

Preflight JSON (local evidence) · Aborted smoke JSON (local evidence) · Proposed capture protocol (local evidence)

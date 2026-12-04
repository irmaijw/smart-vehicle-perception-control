# Phase 10B offline development results

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

Development branch: `development/v1.1.0-autonomous-driving`, created at `281d3b4030323fc32b6473828af657f87bc29766`. Main, the published tag and all earlier local evidence were retained. Changes are unstaged. No CARLA session, commit or push occurred.

## Shadow association

The optional 2 px inset cap limits the largest box-edge inset per detection. The live runner does not opt in. Foreground clustering, three-point minimum, height limits, point ownership and exact-frame input remain shared with the baseline. The screen uses independent cuboids only for evaluation, with the same accepted detections and frames from the Phase 5B candidate A development recordings.

| Development metric | Baseline | 2 px cap |
| --- | ---: | ---: |
| Eligible references | 128 | 128 |
| Valid matched ranges | 73/75 | 74/75 |
| Distance MAE | 0.212 m | 0.283 m |
| Largest range overestimate | 0.982 m | 1.462 m |

One newly valid sample overestimated range by 1.289 m. No matched valid samples were lost. The loose padded-AABB diagnostic reported zero out-of-box selected points in both arms. It cannot certify precise foreground ownership or safe clearance. The increased error and overestimation do not support promotion. No candidate holdout run was opened. The unchanged default path reproduced the locked Phase 5B distance, velocity and tracking summaries exactly. The recorded association timings are exploratory and execution order was fixed, so no latency improvement is attributed to the cap.

## Lane evaluator

The separate evaluator constrains projection by route progress and compatible heading, interpolates supplied lane widths and samples the footprint edges. It returns UNKNOWN when the supplied route ends under the vehicle rather than assigning a false departure at a clipped spawn boundary. Tests cover a clipped spawn, a spawn with upstream geometry, a real lateral excursion, a conflicting direction and a later nearby path segment. This is a sampled metric. A full swept polygon/map validation and an independent live route capture remain open. No steering or CAUTION code uses this evaluator.

## Verification

`conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider` returned **160 passed**. Git whitespace checks passed. The prior full acceptance failure and 100 ms latency failure remain recorded. No live result was needed to reject this offline association candidate.

Per-frame screen (local evidence) · Screen summary (local evidence) · Phase 10A plan (local evidence)

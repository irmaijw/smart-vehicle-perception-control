# Validation and visual evidence

```mermaid
flowchart LR
  R["Freeze scenario, seed, denominator and thresholds"] --> S["Short live preflight or offline replay"]
  S --> E["Independent reference and saved per-frame telemetry"]
  E --> G["Score functional gates, latency and cleanup"]
  G --> P["Preserve passes, failures and blocked runs"]
  P --> D["Release assessment"]
```

| Protocol | Interpretation and source |
| --- | --- |
| Phase 2 live acquisition | 100/100 complete evaluated bundles. [Report](../reports/phase_2_validation.json) |
| Phase 3 synthetic recovery | 18 synthetic trials, 0.321 px worst clean held-out RMSE at 1 px Gaussian noise. Recorded projection is a separate diagnostic. [Report](../reports/phase_3_validation.json) |
| Phase 4 live controlled detection | Nominal micro F1 0.843 at confidence 0.25 and IoU ≥0.50. [Report](../reports/phase_4_validation.json) |
| Phase 5B offline recorded holdout | Valid matched coverage, robust distance and post-initialization longitudinal velocity use separate denominators. [Report](../reports/phase_5b_validation.json) |
| Phase 6B integrated live control | Same-site AEB in two stationary-lead fixtures with different initial conditions, full brake and zero throttle. [Report](../reports/phase_6b_validation.json) |
| Phase 7 and 7B live matrices | Phase 7 had 8 pass, 18 fail and 1 blocked in the frozen matrix. Phase 7B had 16 pass, 10 fail and 1 blocked. [Phase 7](../reports/phase_7_validation.json) · [Phase 7B](../reports/phase_7b_validation.json) |
| Phase 7C and 7D diagnostics | Scoped investigation, replay and short live cases. They did not grant full acceptance. [Phase 7C](../reports/phase_7c_validation.json) · [Phase 7D](../reports/phase_7d_validation.json) |

## Actual portfolio visuals

| Visual | What it shows |
| --- | --- |
| Dashboard on curve (local archive; rights review) | Phase 7B seed 42 live RGB, chase view, LiDAR and actuator telemetry |
| Following dashboard (local archive; rights review) | Same run, one captured FOLLOWING frame including detected car and range. The instantaneous speed in this frame is zero |
| Fused camera overlay (local archive; rights review) | Phase 5B recorded holdout replay of projected LiDAR and detections |
| [LiDAR bird’s-eye view](../results/phase_5b_bird_eye_view.png) | Phase 5B replay geometry |
| Track visualization (local archive; rights review) | Phase 5B recorded track overlay and bird’s-eye view |
| Nominal and perturbed projection (local archive; rights review) | Phase 3 actual sensor imagery with deliberate transform perturbation |
| AEB activation (local archive; rights review) | Phase 6B supplemental same-site live stationary-lead braking trial |
| [Sensor interruption and state response](../results/phase_7_fault_transitions.png) | Phase 7 measured camera and LiDAR interruption traces |
| [Calibration sensitivity](../results/phase_7b_calibration_sensitivity.png) | Phase 7B same-capture replay comparisons |
| [Lane trajectories](../results/phase_7b_lane_trajectory.png) | Phase 7B measured lane-development and acceptance trajectories |
| [Occupancy matrix](../results/phase_7d_occupancy_confusion_matrix.png) | Phase 7D holdout against scripted-actor references. Scripted-actor clear is not a full free-space label |

Run the current suite using the [reproduction guide](reproduction_guide.md). A synthetic calibration result, an offline holdout and a live control trial each answer different questions. Keep their evidence separate when presenting results.

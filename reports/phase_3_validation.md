# Phase 3 engineering validation

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

**PASS. Ready for approval.** The 2026-12-02 17:28 Taipei run projected all 100 synchronized CARLA frames, completed the prescribed perturbation sweeps, and recovered the extrinsic parameters in all 18 controlled trials. The 1 px noise condition had a worst clean held-out RMSE of **0.321 px**, and the 20% outlier condition had a worst value of **0.360 px**, against the predeclared 2 px limit. The complete suite passed 89 tests, including 66 Phase 1 and Phase 2 regressions.

## Camera model and nominal extrinsics

The accepted dataset was `[local path]`, selected through the passing Phase 2 validation report. Its observed RGB attributes were 640 × 480 with 90° horizontal FOV. The square-pixel model gives 320 px focal lengths, principal point (320, 240), and 73.740° vertical FOV.

[Historical machine-local commands or console output omitted.]
The mount-relative rotation was identity and sensor baseline was 1.552417 m. The frame-by-frame world-pose solution agreed with the independent mount result within 1.20 µm and 0° measured rotation. The maximum first-frame transform/inverse identity residual was 2.22 × 10⁻¹⁶. Mixed-angle matrix reconstruction also passed against the CARLA Python API. The CARLA camera-to-optical basis and LiDAR handedness basis each had determinant −1. Combined with the same-handed relative rotation, the PnP rotation had determinant +1. The independently implemented NumPy projection and OpenCV agreed to 1.71 × 10⁻¹³ px in maximum absolute coordinate difference.

The [nominal calibration JSON](../results/phase_3_nominal_calibration.json) retains unrounded transforms and lens metadata. CARLA reported `lens_k=-1`, `lens_kcube=0`, lens sizes 0.08, zero lens-circle multiplier, and enabled post-processing. Recorded RGB overlays use the pinhole model for geometric diagnostics. No image-feature residuals or lens corrections were inferred from those recordings.

## Recorded projection

All frames 411085–411184 were processed with no replay errors. Of 161,821 LiDAR returns, all were finite. The minimum depth of 0.1 m rejected 95,256, and a further 40,050 fell outside the image. **26,515** projected into the images, or **16.39% mean per-frame return coverage**. Frames contained 237–293 in-image projections. Mean raster coverage was 0.0863% of image pixel bins. The nearest-depth step removed zero same-pixel collisions in these data. It assigns the nearest return to a pixel and does not model complete scene visibility.

Original RGB (local evidence) · LiDAR top view (local evidence) · Nominal projection (local evidence) · Injected-error projection (local evidence) · Overlay comparison (local evidence) · [Per-frame metrics](../results/phase_3_projection_metrics.csv)

Raw RGB beside nominal projection is available for frames 411085 (local evidence), 411134 (local evidence), and 411184 (local evidence). They sample the beginning, middle and end of the recording. The ego was parked, so these frames do not provide varied camera motion. Every overlay shares a 0–50 m optical-depth scale.

## Perturbation and sensitivity

Each rotation axis used 0 and ±0.5°, ±1°, ±2°, ±5°. Each translation axis used 0 and ±0.02, ±0.05, ±0.10, ±0.20 m. A combined case used (1°, −2°, 5°) roll/pitch/yaw and (0.10, −0.20, 0.05) m translation. All perturbations are expressed in camera actor axes. The sensitivity statistics pool within-frame matches of the original LiDAR row IDs over all 100 frames. The denominator for the valid intersection excludes lost IDs and the counts of these boundary changes are retained separately.

| Case | RMSE (px) | P95 (px) | Comparable | Entering | Leaving |
| --- | ---: | ---: | ---: | ---: | ---: |
| +5° roll | 18.68 | 28.44 | 26,063 | 784 | 452 |
| +5° pitch | 39.28 | 57.49 | 26,515 | 2,515 | 0 |
| +5° yaw | 43.19 | 57.68 | 24,518 | 2,657 | 1,997 |
| +0.20 m X | 9.53 | 21.35 | 26,515 | 2,111 | 0 |
| +0.20 m Y | 13.40 | 25.78 | 26,295 | 321 | 220 |
| +0.20 m Z | 13.50 | 26.37 | 26,515 | 1,372 | 0 |
| Combined | 32.97 | 46.30 | 24,663 | 2,179 | 1,852 |

For +0.20 m camera Y, displacement RMSE fell from 20.59 px at 0–5 m to 2.25 px at 20–50 m. For +5° yaw, it fell from 48.48 to 32.12 px over those depth groups. Lateral displacement for a given translation scales with inverse depth. Rotation sensitivity varies with the ray direction and the set of returns that remain inside the image. The depth bins contain different scene geometry.

Rotation CSV (local evidence) · Translation CSV (local evidence) · Rotation and depth plot (local evidence) · Translation and depth plot (local evidence)

## Synthetic extrinsic estimation

Each of the three independent seeds generated 120 calibration and 180 held-out points from separate random streams. Optical depths were 5–45 m with non-degenerate lateral and vertical extent. OpenCV generated clean pixels. The solver used iterative PnP for Gaussian-only trials and EPNP RANSAC with inlier-only LM refinement for outliers. No true pose was passed as an initial guess. The deliberately misaligned calibration was evaluated independently on every held-out set. All held-out points retained positive depth in all trials.

| Condition | Successful | Worst clean held-out RMSE (px) | Mean noisy held-out RMSE (px) | Worst translation error (m) | Worst rotation error (°) | Inliers / 120 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Noiseless | 3/3 | 1.70 × 10⁻¹³ | 1.69 × 10⁻¹³ | 1.65 × 10⁻¹⁵ | 1.71 × 10⁻⁶ | 120, 120, 120 |
| 0.5 px Gaussian | 3/3 | 0.161 | 0.719 | 0.0116 | 0.0442 | 120, 120, 120 |
| 1 px Gaussian | 3/3 | 0.321 | 1.438 | 0.0232 | 0.0883 | 120, 120, 120 |
| 2 px Gaussian | 3/3 | 0.642 | 2.875 | 0.0464 | 0.1765 | 120, 120, 120 |
| 20% outliers + 1 px | 3/3 | 0.360 | 1.445 | 0.0224 | 0.0977 | 96, 96, 92 |
| Stress, 50% outliers + 2 px | 3/3 | 1.921 | 3.280 | 0.1622 | 0.3704 | 43, 47, 45 |

The mean misaligned baseline held-out RMSE was 34.63 px. The minimum per-trial relative improvement was 99.08% at 1 px Gaussian noise, 98.94% with 20% outliers, and 94.50% in the stress case. For the 1 px condition, the worst held-out median and P95 were 0.271 and 0.672 px. The 20% outlier condition had a mean calibration-set RMSE of 127.39 px across all observations and 1.419 px across selected inliers. This difference captures the deliberately corrupted calibration pixels. The full trial CSV includes all calibration and held-out metrics, inlier ratios, and trial seeds.

[Per-trial metrics](../results/phase_3_estimation_metrics.csv) · Estimated matrices and baseline (local evidence) · [Held-out comparison plot](../results/phase_3_estimation_comparison.png)

## Performance and verification

Windows reported 15.21 GiB usable RAM and 8,151 MiB total GPU VRAM. The baseline had 4.13 GiB RAM and 4,653 MiB VRAM free. Across nine system-wide samples taken about once per second and at phase boundaries, peak use was 11.12 GiB RAM and 3,247 MiB VRAM. The pipeline used CPU-based NumPy and OpenCV. The GPU reading includes the rest of the system, including the existing simulator, and is not attributed to calibration.

The two nominal projection calls per frame, with and without nearest-depth selection, took 0.974 ms mean and 1.273 ms P95. The full recorded projection and sensitivity sweep took 6.212 s including replay and representative export. Controlled PnP and its evaluation took 0.175 s. The experiment took 7.937 s including sampling, figures and artifact generation before the final report write.

| Acceptance gate | Status |
| --- | --- |
| Intrinsics, rigid transforms and basis checks | PASS |
| Inverse consistency within 1e−6 and world/mount agreement within 0.1 mm and 0.001° | PASS |
| Independent projection agreement within 0.1 px | PASS |
| 100 actual recorded frames, quantitative sensitivity and representative figures | PASS |
| Five distinct magnitudes per sweep and three trials per condition | PASS |
| Noiseless estimation with clean held-out RMSE ≤0.1 px in each trial | PASS |
| Nominal Gaussian and 20% outlier conditions with clean held-out RMSE ≤2 px in each trial | PASS |
| Improvement over misaligned calibration and positive held-out depths | PASS |
| Resource sampling and automated regression testing | PASS |
| Physical target calibration and real-world validation | NOT RUN, outside this phase |

## Commands, files and limits

Inspected the accepted recording metadata, first manifest row, replay implementation, configuration and earlier reports with `Get-Content` and `rg --files`. Executed `conda run -n smart_vehicle --no-capture-output python -B -m scripts.calibration_experiment` twice. Both runs passed. The second regenerated the figures after improving the estimation chart scale. Executed `conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider` with 89 passes and repeated it with the six Phase 1/2 test files with 66 passes. There were no failed trials, failed tests or skipped tests. Cross-checked CSV totals and read the final JSON with Python's `json.tool`.

Added `configs/calibration.yaml`, the eight files under `src/calibration/`, `scripts/calibration_demo.py`, `scripts/calibration_experiment.py`, the five Phase 3 test modules, and the calibration guide (local evidence). Updated `README.md` and created the two reports plus the `results/phase_3_*` evidence linked above. Phase 0–2 source and evidence were preserved. The experiment ran entirely offline using the existing recording.

The held-out evaluations quantify controlled synthetic recovery. Actual CARLA frames validate synchronized playback and nominal pinhole projection. Lens characterization, independent measured 3D–2D image correspondences, and physical calibration remain untested. Phase 4 requires explicit approval.

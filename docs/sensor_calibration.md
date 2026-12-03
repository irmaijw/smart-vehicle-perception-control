# Camera–LiDAR calibration

The nominal virtual camera is 640 × 480 with a 90° horizontal field of view. The pinhole model has focal lengths of 320 px and principal point (320, 240). With the convention T_camera_from_lidar, a LiDAR point is mapped into the CARLA camera frame, then into optical axes. Filter points behind the camera and outside the image before associating pixels. The nominal geometry comes from CARLA mounts and is cross-checked against world poses.

```mermaid
flowchart LR
  L["LiDAR local points"] --> T["T_camera_from_lidar"]
  T --> B["CARLA camera to optical axes"]
  B --> D["Positive depth"]
  D --> K["Pinhole intrinsics and image bounds"]
  K --> O["RGB pixel overlay"]
  R["Independent synthetic correspondences"] -.-> P["PnP recovery and held-out scoring"]
```

The recorded RGB comparison is retained in the local evidence archive pending media-rights review.

The 18 recovery trials use controlled synthetic correspondences. The 0.321 px result is worst clean held-out RMSE under the 1 px Gaussian-noise condition. It does not measure real sensor calibration accuracy. The Phase 7B paired replay varies pitch, yaw and translation separately on identical recorded inputs. It does not establish an online calibration monitor. [Phase 3 report](../reports/phase_3_validation.json) · [Phase 7B sensitivity](../results/phase_7b_calibration_sensitivity.png)

# v1.0.0 ? Research Prototype

**Autonomous Vehicle Perception, Sensor Fusion & Control System**

A Windows CARLA Town01 simulation research prototype covering synchronized virtual sensors, camera–LiDAR calibration, YOLO11n fusion, multi-object tracking, PI/ACC/AEB control, waypoint steering and sensor-fault diagnostics. Full autonomous-driving acceptance failed. No real-vehicle validation or production safety certification is claimed.

The portfolio includes reproducible setup instructions, original engineering plots, recorded validation summaries and a regression suite with 156 passing tests on the existing environment. Historical replay requires separate recordings, and fresh installs and live demonstrations were not re-executed during release preparation. Known limits include low range coverage on a live following site, conservative CAUTION holds, incomplete cross-site stopping-vehicle AEB and cut-in acceptance, and a missed 100 ms P95 target.

CARLA and YOLO weights are obtained separately under applicable terms. Original project code is licensed under GNU AGPL-3.0. Copyright ? 2026 irmaijw. See [LICENSE](LICENSE) and [third-party notices](THIRD_PARTY_NOTICES.md).

**GitHub description** — CARLA research prototype for synchronized camera–LiDAR perception, tracking, PI/ACC/AEB control and reproducible engineering validation.

**Topics** — autonomous-driving, carla, sensor-fusion, lidar, camera-calibration, yolo, computer-vision, vehicle-control, kalman-filter, python, adas, engineering-validation

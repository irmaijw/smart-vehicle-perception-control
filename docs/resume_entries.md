# Bilingual CV entries

Choose a variant that matches the role. These entries describe an independent simulation research project.

## D300 sensor calibration and autonomous driving

**English** — Built a CARLA camera–LiDAR calibration and fusion pipeline with explicit frame transforms, pinhole projection and held-out synthetic PnP validation. Ran 18 synthetic extrinsic recovery trials with 0.321 px worst clean held-out reprojection RMSE under 1 px Gaussian noise. Reproduced a recorded holdout with 99.39% matched distance coverage, distance MAE of 0.167 m and relative longitudinal velocity MAE of 0.040 m/s.

**繁體中文** — 在 CARLA 建置相機與光達標定及融合流程，實作座標轉換、針孔投影與合成資料留出驗證。完成 18 組外參回復試驗，在 1 像素高斯雜訊條件下，乾淨留出點的最差重投影 RMSE 為 0.321 像素。重現歷史留出資料上的配對測距覆蓋率 99.39%、距離平均絕對誤差 0.167 公尺，以及相對縱向速度平均絕對誤差每秒 0.040 公尺。

## D400 vehicle systems and control

**English** — Built a deterministic longitudinal harness around the production PI/ACC/AEB controller. Reduced held-out cruise overshoot from 13.54% to 2.54%, eliminated 40 unsafe stale-range commands in the held-out fixture, and added brake-priority arbitration. Reproduced results with automated regression tests.

**繁體中文** — 建立可重現的離線縱向動力學測試，驗證既有比例積分、主動跟車與自動緊急煞車控制。留出案例的巡航超調由 13.54% 降至 2.54%，過時測距引發的不安全命令由 40 次降為零，並在油門與煞車衝突時保留煞車優先。以自動化回歸測試重現結果。

## C500 electrical integration and vehicle testing

**English** — Integrated simulated RGB, LiDAR, GNSS, IMU and collision events into exact-frame acquisition and replay. Completed a 100/100 evaluated bundle synchronization run and documented controlled sensor interruption, degraded response, resource monitoring, cleanup and regression traceability.

**繁體中文** — 在 CARLA 整合虛擬相機、光達、GNSS、IMU 與碰撞事件，建立影格同步擷取及重播流程。完成 100/100 組評估影格的同步驗證，並記錄感測器中斷、降級反應、資源監控、場景清理與回歸測試追溯資料。

Evidence is limited to CARLA, offline recording replay and controlled synthetic tests. [Validation index](testing_and_validation.md)

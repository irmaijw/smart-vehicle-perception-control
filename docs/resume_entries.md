# Bilingual CV entries

Select the entry that fits the role. The role names are targeting labels supplied for this portfolio. These entries describe the project rather than employment or work performed for ITRI.

## D300 sensor calibration and autonomous driving

**English** — Built a CARLA camera–LiDAR calibration and fusion pipeline with explicit frame transforms, pinhole projection and held-out synthetic PnP validation. Ran 18 synthetic extrinsic recovery trials with 0.321 px worst clean held-out reprojection RMSE under 1 px Gaussian noise. Audited live range-coverage failures against independent reference geometry.

**繁體中文** — 在 CARLA 建置相機與光達標定及融合流程，實作座標轉換、針孔投影與合成資料留出驗證。完成 18 組外參回復試驗，在 1 像素高斯雜訊條件下，乾淨留出點的最差重投影 RMSE 為 0.321 像素，並以獨立參考資料分析即時測距覆蓋不足的原因。

## D400 vehicle systems and control

**English** — Implemented PI speed control, waypoint steering, ACC and emergency brake arbitration in CARLA. Verified full brake and zero throttle in live simulated AEB fixtures. Instrumented TTC, sensor freshness and recovery and documented long CAUTION stops and unresolved cross-site stopping-vehicle validation.

**繁體中文** — 在 CARLA 實作比例積分車速控制、路徑點轉向、主動跟車與緊急煞車仲裁。在即時模擬測試中驗證緊急煞車時全力制動且油門為零，並記錄碰撞時間估計、量測新鮮度、故障恢復與長時間警戒停車等限制。

## C500 electrical integration and vehicle testing

**English** — Integrated simulated RGB, LiDAR, GNSS, IMU and collision events into exact-frame acquisition and replay. Completed a 100/100 evaluated bundle synchronization run and documented controlled sensor interruption, degraded response, resource monitoring, cleanup and regression traceability.

**繁體中文** — 在 CARLA 整合虛擬相機、光達、GNSS、IMU 與碰撞事件，建立影格同步擷取及重播流程。完成 100/100 組評估影格的同步驗證，並記錄感測器中斷、降級反應、資源監控、場景清理與回歸測試追溯資料。

Evidence is limited to CARLA, offline recording replay and controlled synthetic tests. [Validation index](testing_and_validation.md)

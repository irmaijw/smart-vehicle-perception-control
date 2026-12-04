# Interview practice

Use these questions to explain the CARLA work and its limits. Each Traditional Chinese prompt is paired with Hanyu Pinyin and a concise technical answer.

| Topic | 繁體中文提問 | Hanyu Pinyin | Answer |
| --- | --- | --- | --- |
| Calibration | 什麼是相機內參？ | Shénme shì xiàngjī nèicān? | Intrinsics map normalized optical coordinates to pixels. Here the nominal focal lengths are 320 px and the principal point is (320, 240). |
| Extrinsics | 什麼是感測器外參？ | Shénme shì gǎncèqì wàicān? | A rigid rotation and translation express points from one sensor coordinate frame in another. |
| Transform direction | 為什麼要標示轉換方向？ | Wèishénme yào biāoshì zhuǎnhuàn fāngxiàng? | T_camera_from_lidar expects LiDAR-frame input. Applying its inverse in the same place sends points into the wrong frame. |
| Camera axes | 為什麼要轉換光學座標？ | Wèishénme yào zhuǎnhuàn guāngxué zuòbiāo? | Simulator axes differ from pinhole optical axes. Explicit basis conversion defines which axis is depth and which directions increase pixel coordinates. |
| Projection | 如何將光達點投影到影像？ | Rúhé jiāng guāngdá diǎn tóuyǐng dào yǐngxiàng? | Transform into optical axes, reject nonpositive depth, apply the intrinsic matrix and check image bounds. |
| PnP | 如何驗證外參估計？ | Rúhé yànzhèng wàicān gūjì? | Solve from known synthetic 3D–2D correspondences and report error on held-out clean points under controlled noise. Separately inspect recorded overlays. |
| Calibration result | 零點三二一像素代表什麼？ | Líng diǎn sān èr yī xiàngsù dàibiǎo shénme? | Worst clean held-out reprojection RMSE in the synthetic 1 px Gaussian-noise condition. It does not measure physical sensor accuracy. |
| Synchronous stepping | 為什麼採用同步模擬？ | Wèishénme cǎiyòng tóngbù mónǐ? | One client advances a fixed simulation step and associates observations with the authoritative frame. |
| Frame join | 感測器順序不同怎麼辦？ | Gǎncèqì shùnxù bùtóng zěnme bàn? | Buffer callbacks by exact frame and verify timestamps. Report unavailable measurements when the bounded wait expires. |
| Buffer bounds | 為什麼要限制緩衝區大小？ | Wèishénme yào xiànzhì huǎnchōngqū dàxiǎo? | Bounded storage limits backlog and resource use. Overflow and stale packets are explicit diagnostics. |
| YOLO | YOLO 在系統中做什麼？ | YOLO zài xìtǒng zhōng zuò shénme? | It supplies image boxes, classes and confidence from RGB. LiDAR association supplies metric range when supported. |
| NMS | 為什麼需要非極大值抑制？ | Wèishénme xūyào fēi jídàzhí yìzhì? | Overlapping predictions may refer to one object. NMS keeps stronger boxes according to its score and overlap rules. |
| Detection metrics | 精確率與召回率有何差別？ | Jīngquèlǜ yǔ zhàohuílǜ yǒu hé chābié? | Precision divides true positives by accepted predictions. Recall divides them by reference positives. F1 balances both. |
| LiDAR | 為什麼光達量測會不足？ | Wèishénme guāngdá liángcè huì bùzú? | Sparse returns, occlusion, box inset, height rejection and clustering can each remove support. The audit records the first evidenced stage. |
| Association | 如何減少背景點干擾？ | Rúhé jiǎnshǎo bèijǐng diǎn gānrǎo? | Use exclusive assignment, box filtering and foreground depth clustering. Preserve invalid outcomes when the remaining support is insufficient. |
| Kalman filter | 卡爾曼濾波如何追蹤物體？ | Kǎ'ěrmàn lǜbō rúhé zhuīzōng wùtǐ? | Predict the motion state and uncertainty, then update with an associated valid measurement when available. |
| Freshness | 預測值可以當作新量測嗎？ | Yùcèzhí kěyǐ dàngzuò xīn liángcè ma? | A predicted-only track carries age and uncertainty and is excluded from fresh valid-range credit. |
| Matched coverage | 為什麼要說明分母？ | Wèishénme yào shuōmíng fēnmǔ? | Matched coverage uses matched detections. End-to-end coverage uses eligible references. At seed 47 the values were 77/116 and 77/119. |
| PI control | 為什麼使用比例積分控制？ | Wèishénme shǐyòng bǐlì jīfēn kòngzhì? | Proportional action responds to speed error and integration handles persistent offset. Anti-windup bounds accumulated error under saturation. |
| Steering | 車輛如何沿車道行駛？ | Chēliàng rúhé yán chēdào xíngshǐ? | Map waypoints define the route. A lookahead point informs curvature and the requested steer is limited. The system does not infer lanes from vision. |
| ACC | 跟車距離如何決定？ | Gēnchē jùlí rúhé juédìng? | A standstill gap plus a speed-dependent time-headway term sets desired spacing. A relevant tracked lead informs longitudinal control. |
| TTC | 何時能估計碰撞時間？ | Héshí néng gūjì pèngzhuàng shíjiān? | A positive closing rate supports a finite gap-over-closing-rate estimate. Validity and measurement age determine whether it can be used. |
| AEB | 緊急煞車如何取得優先權？ | Jǐnjí shāchē rúhé qǔdé yōuxiānquán? | When the predicted braking envelope triggers, emergency brake overrides the normal speed command and throttle is suppressed. |
| Faults | 光達中斷時系統如何反應？ | Guāngdá zhōngduàn shí xìtǒng rúhé fǎnyìng? | Timeouts and freshness checks withhold stale observations. The controller can move from CAUTION into DEGRADED or SAFE_STOP. |
| Independent scoring | 為什麼控制器不使用真值？ | Wèishénme kòngzhìqì bù shǐyòng zhēnzhí? | Actor ground truth would bypass perception and invalidate an integrated perception-driven result. Use it to label and score trials. |
| Latency | 為什麼延遲仍超過目標？ | Wèishénme yánchí réng chāoguò mùbiāo? | Recorded source-to-command P95 was 120.5–132.0 ms. Waiting through the paced preceding tick was the dominant observed component. |
| Occupancy | 沒有回波表示道路空曠嗎？ | Méiyǒu huíbō biǎoshì dàolù kōngkuàng ma? | Occlusion, sparse sampling or out-of-range objects can also produce no returns. The experiment therefore reports UNKNOWN where clearance cannot be shown. |
| Release scope | 為什麼還不能達到完整驗收？ | Wèishénme hái bù néng dádào wánzhěng yànshōu? | Range coverage, latency, safe release of CAUTION, swept lane containment and some hazard fixtures remain unresolved. The defensible scope is a CARLA research prototype. |
| v1.1.0 control | 離線驗證改善了什麼？ | Líxiàn yànzhèng gǎishàn le shénme? | Held-out cruise overshoot fell from 13.54% to 2.54%. Stale corridor range kept the controller conservative and brake took priority on a conflicting request. |
| Evidence scope | 離線結果能代表實車嗎？ | Líxiàn jiéguǒ néng dàibiǎo shíchē ma? | The production controller was exercised through its normal inputs in a deterministic one-dimensional model. CARLA sensor transport and real-vehicle behavior remain outside that evidence. |

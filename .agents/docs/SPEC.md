# RM27 PX4 — SPEC

本倉負責 PX4 固件介面、SITL 及定位／控制適配。RM27 機載目標為 RK3576；
飛控硬體與固件部署依實際配置及任務授權確認。

- 外部定位和控制資料應保留其座標、時間、有效性及來源；契約和拒收行為見
  [本地跨進程接口](../../README.md#local-cross-process-interface-contract)。
- 封包、SITL 與硬體分層驗收。合成 ODOMETRY 或指令封包通過不能代替飛行、融合與失效驗收。
- 保留既有結果的機體、固件、場景、估計來源與評分邊界。硬體操作、飛行或固件修改需當次授權。

驗收入口：[測試](../../tests/README.md)、[PX4 simulation](../../docs/PX4_SIMULATION.md)。

# RM27 PX4 — DESIGN

[定位適配](../../rm27/autopilot/px4/odometry.py) 負責對接本地估計型別與 PX4
ODOMETRY；[控制適配](../../rm27/autopilot/px4/control.py) 負責飛控輸入。
沿用 [SITL transport](../../README.md#reusable-local-px4-sitl-transport) 並分開記錄
固件、物理來源、定位來源、控制指令和故障證據。

源碼在 [rm27/](../../rm27/)，配置在 [configs/](../../configs/)，回歸在 [tests/](../../tests/)。
仿真場景與共用物理由 Sim 維護，估計算法由 VIO／SLAM 維護。
[接口測試 worker](../../interface_worker.py) 可獨立驗證轉換與封包。

`rm27_px4_sitl` 的既有 wheel 同時封裝 `control.py`，供明確的本機 SITL
消費者使用 `PX4Adapter`：FLU rate 轉 FRD，總推力以呼叫者提供的最大總推力
正規化。這只是控制量／封包適配；實際模型、時鐘與控制權驗收由消費者負責。
Onboard 的保存參考試驗使用獨立安裝目錄，不修改共用 venv 或真飛控。

固定 v1.17 的位置→角速度交接不以 SET_ATTITUDE_TARGET 發出或 ATTITUDE_TARGET echo
當作控制權確認。Onboard 使用同 epoch、新鮮 armed OFFBOARD 心跳的 STABILIZE 1→0，
確認 `vehicle_control_mode` 的姿態控制層已釋放後才開始參考時鐘；SITL 再以原生 ULog
flags 獨立核對。等待期間只送有界零角速度／固定懸停推力，最長 1 s；來源固件保持唯讀。
這是該版本的狀態證據，不是 MAVLink 命令 ACK，其他固件版本須重新核對語義。

總倉的明示 roll-reference 候選按固定內迴路／ASM2 模型預算 reference-only 前饋，仍經
既有 PX4Adapter 輸出。它對 PID、filters 和 allocator 假設作唯讀參數准入，原生 ODOMETRY
時間及映射不改寫；Sim 另核對實際本機 binary／model。該控制設計屬 Onboard，不能將
其單一保存參考保持通過視為通用三軸、接觸或硬體能力，詳見總倉 Onboard DESIGN／README。

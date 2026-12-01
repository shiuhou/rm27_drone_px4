# RM27 PX4 — ROADMAP

| 節點 | 狀態與依賴 |
|---|---|
| 定位／指令接口 | 已有合成編解碼及時鐘回歸，範圍見 [README](../../README.md#local-cross-process-interface-contract) |
| SITL 整合 | 既有場景、固件與結果見 [PX4 simulation](../../docs/PX4_SIMULATION.md)；不同模型或定位來源各自判定 |
| RK3576 與實際飛控 | 依可信感測器資料、時間映射、固件／配置及安全條件分層驗收；未有證據的組合保留未驗證 |

2026-11-30：既有 `control.py` 已納入本地 `rm27_px4_sitl` wheel，獨立安裝與 adapter
檢查 PASS，未改共用環境或韌體。總倉 `artifacts/autonomy-reference-02` 使用 142 g ASM2、
原生光流／測距估測，實際送出 64 筆 CTBR；時間准入通過，但傾角超限而中止降落，整趟 FAIL。
此結果不資格化候選追蹤、接觸／恢復或硬體；詳見總倉 Onboard README 的保存參考入口。

後續本機 `artifacts/autonomy-rate-response-01`：控制層交接＋±0.1 rad/s roll 診斷 PASS，
52.123 s 完整起降，ULog 實際 rate-only flags 在非零指令前成立。平台 RMSE 最大 0.02036 rad/s，
半幅動態響應 112–136 ms；不是固定傳輸延遲。保持同 142 g／PID／firmware，ULog 0 dropout。
來源 checkout／binary 未變；此診斷本身不轉移保存參考、接觸及硬體資格。

再後續的總倉 `artifacts/autonomy-reference-03` **PASS**：明示 roll 模型前饋及保留原
時間證據的狀態推算，51.681 s 完整閉環；原 4 cm／1 s 後的 2.008224 s 物理保持窗，
39 樣本最大三維誤差 7.939863 mm < 原 10 mm。150 軌跡 CTBR、81 唯讀參數准入、全 armed
flow/range 融合與落地停槳 PASS，ULog 0 dropout。固定 v1.17／PID／ASM2 模型未改；
這只支持具名保存參考的取樣保持，原失敗、原場地、接觸與真機資格分列。接口實作在總倉
Onboard，獨立物理評價在 Sim；詳見總倉 README 與原始 artifact。

[需求與驗收](SPEC.md)｜[設計](DESIGN.md)。本表不排程新飛行或硬體工作。

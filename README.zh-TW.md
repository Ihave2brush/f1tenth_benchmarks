# F1TENTH 即時 Frenet 雙車超車規劃

[互動展示](https://ihave2brush.github.io/f1tenth_benchmarks/?lang=zh-TW) · [部署與執行指南](docs/DEPLOYMENT.md) · [ROS 2 實車倉庫](https://github.com/weiks-solab/f1tenth) · [English](README.md)

一套閉迴路 Frenet 雙車超車規劃器，能否在 **100 ms（10 Hz）單執行緒 CPU 預算**內，完成五候選軌跡生成、三圓車體足跡檢查與兩秒動態雙車推演——並安全通過整座賽道所有彎道與實測 LiDAR 窄道？

在加速後的 `9b24294` 引擎上，**單步完整週期中位耗時由 66–205 ms 降至 4.6–5.7 ms（提速 12–38 倍、降低 91%–97%），全部 16 組複雜場景零碰撞——完整涵蓋 ESP 賽道全 7 大彎道群（15 個彎段，`|κ|` 最高 1.40 /m）、3 圈 `8.0 m/s` 最佳化線套圈與實測窄道——並於 ROS 2 480 回合核心驗證達成 100% 一致。**

![ESP 高速長緩彎 4.0 vs 3.2 m/s 超車回放](media/esp-sweeping-bend.gif)

*ESP Turn 3 高速長緩彎（`4.0 vs 3.2 m/s`、ROS 2 `weighted-fast` 權重）。圖示五條 Frenet 候選 `C1–C5`（藍＝選定、灰＝可行、紅虛線＝拒絕）、51×27 cm 三圓車體包絡、前車推演（橘色）與即時淨空。點擊[互動展示](https://ihave2brush.github.io/f1tenth_benchmarks/?lang=zh-TW)任一遙測圖表即可逐幀檢視。*

<details>
<summary>觀看另外三組場景：最急髮夾彎等待與 8 m/s 出彎、起終點跨圈縫線、實測窄道安全跟車</summary>

**ESP 最急髮夾彎等待（`170–202 m`）→ 出彎超車 → `8.0 m/s` 最佳化線**

![ESP 髮夾彎等待與出彎超車](media/esp-hairpin-wait.gif)

**ESP 起終點縫線跨圈超車（`236.91 → 0 m`）**

![ESP 起終點縫線跨圈超車](media/esp-seam-crossing.gif)

**實測 LiDAR 窄道（`my_map`，1 mm）——拒絕危險硬超、全程安全跟車**

![my_map 窄道安全跟車](media/my-map-narrow-follow.gif)

</details>

## 基準測試重點

16 組測試皆於 Docker 單執行緒實測（`Python 3.9.25`、`Numba 0.57.1`、`--warmup-steps 3`，51×27 cm 三圓車體、物理 5 cm／推演 9 cm 車間門檻）。完整機器可讀數據見 [`complex_benchmark_20261224.json`](docs/project/reports/complex_benchmark_20261224.json)。

| 測試情境（`9b24294`） | 執行結果 | 週期 p50 / P95 | 相較 PR #26 前對照 |
| :--- | :--- | ---: | :--- |
| ESP 全 7 大彎道群（`T1–T15`，`\|κ\| = 0.20–1.40 /m`） | **8 / 8 超車、0 事件** | **4.94–5.25 / 5.24–11.38 ms** | **提速 36–38×**（T3／T13 原 `185.9 ms`） |
| ESP Turn 3 高速長緩彎（`4.0 vs 3.2 m/s`，原生 vs. ROS 2） | 1 超車、0 事件 | 5.13 / 5.25 ms p50 | ROS 2 進度權重 `0.85` **快 1.4 秒**完成（淨空 `14.4` vs `28.7 cm`） |
| ESP 最急髮夾彎等待→`8.0 m/s` 最佳化線（`s=170–202 m`） | 1 超車、0 事件 | 5.22 / 9.57 ms | 彎內跟車 `11.4 s`，出區 `202.6 m` 超車、最小淨空 `13.6 cm` |
| ESP 起終點縫線跨圈（`236.91 → 0 m`，`3.5 vs 2.3 m/s`） | 1 超車、0 事件 | 4.92 / 5.27 ms | 展開 Frenet 跨線平順回正（`236.1 → 5.5 m`），最小淨空 `9.0 cm` |
| ESP 完整 3 圈 `8.0 m/s` 最佳化線＋套圈（`2,840` 步、`284 s`） | **4 超車、0 事件** | **5.38 / 7.52 ms*** | **提速 12.2×**（原 `65.9 / 98.3 ms`）；純 `plan + dec` 最大 `14.74 ms` |
| 實測 LiDAR 窄道（`my_map` 1 mm ／ `new` 5 mm 3 圈） | 0 強行超車、0 事件 | 5.74 / 4.58 ms p50 | 安全跟車不硬超（最小淨空 `46.7` / `10.8 cm`）；`new` **提速 13.0×** |

*\*2,840 步離線錄製回放中，純「規劃＋決策」維持 `1.99 / 4.46 / 14.74 ms`（p50 / P95 / max）；第 2,749 步單次 108 ms 總週期尖峰為 CPython Gen-2 GC 掃描記憶體內 `frames` 錄製陣列所致（線上 ROS 2 節點不保留該緩衝）。*

<details>
<summary>展開 ESP 全賽道 7 大彎道群（15 個彎段）完整覆蓋紀錄（ROS 2 權重、全部 0 事件）</summary>

| 彎道群 | 涵蓋彎段與弧長 `s` | 最大 `\|κ\|` | 速度（自/前） | 結果與彎中行為 | 最小淨空 | 週期 p50 / max |
|---|---|---:|---|---|---:|---:|
| **C1** | T1–T2（`22.1–31.0 m`） | 0.722 /m | 3.5 / 2.3 | 1 超車（`14.0 → 26.3 m`，直接通過） | 10.0 cm | 4.97 / 6.51 ms |
| **C2** | T3（`35.1–47.3 m`） | 0.201 /m | 4.0 / 3.2 | 1 超車（`35.7 → 52.7 m`，高速直超） | 14.4 cm | 5.25 / 6.16 ms |
| **C3** | T4–T5（`66.5–77.8 m`） | 0.605 /m | 3.2 / 2.0 | 1 超車（`60.0 → 72.9 m`，直接通過） | 11.8 cm | 4.95 / 6.48 ms |
| **C4** | T6（`87.7–92.8 m`） | 0.756 /m | 3.5 / 2.3 | 1 超車（`81.0 → 105.5 m`，彎點 0.4 s 讓行後續超） | 8.9 cm | 4.96 / 6.46 ms |
| **C5a** | T7（`109.8–114.0 m`） | 0.642 /m | 3.5 / 2.3 | 1 超車（`104.0 → 123.6 m`，彎點 0.5 s 讓行後續超） | 7.3 cm | 4.99 / 6.50 ms |
| **C5b** | T8（`126.9–133.2 m`） | 0.281 /m | 3.8 / 2.6 | 1 超車（`121.0 → 132.3 m`，直接通過） | 9.6 cm | 4.94 / 8.73 ms |
| **C6** | T9–T10（`158.0–167.6 m`） | 1.210 /m | 3.5 / 2.3 | 1 超車（`151.0 → 181.8 m`，彎點 0.2 s 讓行後續超） | 9.7 cm | 5.16 / 14.18 ms |
| **C7** | T11–T15（`168.2–206.1 m`） | 1.399 /m | 3.5 / 2.3 | 1 超車（`178.0 → 192.3 m`，3.5 m/s 下直接通過） | 9.8 cm | 4.95 / 15.87 ms |

</details>

## 如何從 185 ms 壓縮至 ~5 ms？

- **離線毫米級安全域與 `u_sites` 查表**：離線預建 1 mm / 5 mm 保守 Frenet 安全走廊（含 `±2.5 cm` 向內包絡）與弧長參數 `u_sites`，將線上反覆數值反投影與光柵射線降為 `O(1)` 查表。
- **外側向內 Hermite＋預算式 B-spline 修正**：先以三次 Hermite 直接生成 `C1–C5`（`C3` 固定純 `d = 0` 中線），利用外側通過推論省略內側冗餘邊界檢查，僅對失敗曲線在共用預算內啟動五次 SLSQP 修補。
- **5 mm 三圓牆面表＋Numba＋GC 凍結**：保守牆面查表讓精確三圓像素檢查減少 **>93%**（`my_map` `43.2 → 2.8 ms`、`new` `21.1 → 1.45 ms`）；Numba `@njit` 編譯兩秒推演與動力學核心，並以 `gc.freeze()` 消除約 83 ms 的 CPython Gen-2 停頓。
- **急彎安全邊界**：中速超車（`3.5 vs 2.3 m/s`）可於 `|κ| ≥ 0.64 /m` 彎點自動短暫讓行後安全通過全 7 大彎道群；`8.0 m/s` 高速最佳化線套圈則於最急段（`s = 170–202 m`）維持跟車等待至出彎。

## ROS 2 Humble 實車對齊驗證

規劃核心（`f1tenth_overtaking_core`，`5a8a9f4`）與五節點 ROS 2 Humble 系統（`overtaking_ros2` 四節點＋`car_control` 之 `pure_pursuit`）維護於實車倉庫 [`weiks-solab/f1tenth`](https://github.com/weiks-solab/f1tenth)。

| 驗證項目 | 測試範圍 | 實測結果 |
| :--- | :--- | :--- |
| 離線核心數值對齊（`9b24294` vs. `5a8a9f4`） | 4 場景共 480 回合（`my_map`、`new`、`esp`） | **100% 一致**（`≤ 1e-7 m` 容限），**125 / 125** 多選項成本排序完全相同 |
| 離線核心耗時與 Numba 快取 | 480 回合單執行緒；38 份 Numba 磁碟快取 | **p50 3.85–9.18 ms**、**P95 ≤ 12.80 ms**，`0 / 480 > 100 ms`；冷啟動 `~1.1 → 0.03 s` |
| 五節點容器閉迴路 | 各 120 步（`my_map` ／ `new`） | `my_map` **117–119 / 120**；`new` 固定 **118 / 120**、Odom **108 / 120**（25 Hz 發布致 5 筆 > 30 ms 過期） |

## 專案文件導覽

| 文件 | 內容 |
| :--- | :--- |
| [部署與執行指南](docs/DEPLOYMENT.md) | Docker 映像建置（`Dockerfile`）、Python 3.9 安裝、1,052 項回歸測試、基準 CLI 與地圖檢視器 |
| [ROS 2 狀態機與選路規格](docs/project/ros2_overtaking_state_machine.md) | `CRUISE / FOLLOW / PASS / RETURN / STOP` 狀態圖、`weighted-fast` 參數與 topic 診斷 |
| [介面與座標規格](docs/project/interfaces.md) | Frenet 座標語意、候選資料格式與 Phase 2 驗證門檻 |
| [模組與功能入口](docs/project/features.md) | `f1tenth_benchmarks/research/` 各模組用途對照 |
| [修改過程與完整結果](docs/project/CHANGELOG.md) | 從連續圈整合至 PR #26 與全彎道覆蓋實測之完整演進紀錄 |
| [`research/lmpc` 分支](https://github.com/Ihave2brush/f1tenth_benchmarks/tree/research/lmpc) | 獨立保留之 Learning MPC 實驗分支 |

**分工與範圍說明。** Fork 自 [`BDEvan5/f1tenth_benchmarks`](https://github.com/BDEvan5/f1tenth_benchmarks)（Evans et al., 2024，[Apache 2.0](LICENSE.md)）。連續圈模擬、六圖 Frenet 管線、離線安全域、Hermite／B-spline 修補、三圓碰撞、Phase 1/2 超車、PR #26 10 Hz 加速與 ROS 2 部署（`weiks-solab/f1tenth` PR #1–#2）由許宸碩（`Ihave2brush`，PR #1–#3、#6–#9、#18、#26–#29）實作；V5.2 基準、稽核與 `weighted-fast` 成本選路（PR #4–#5、#10、#23–#25）由隊友 `tim8026796-coder` 貢獻。三圓驗證為沿曲線離散取樣而非連續掃掠體積證明，結合實車感知之實體賽道跑測屬下一階段工作。國立臺灣大學機械工程學系（2026 年秋季）。

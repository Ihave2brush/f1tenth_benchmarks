# 相較原版的功能差異與模組入口

原版 F1TENTH benchmark 入口見 [README.md](../../README.md) 與 [README.zh-TW.md](../../README.zh-TW.md)。本專案新增研究模組位於 `f1tenth_benchmarks/research/`，完整演進與實測數據見[修改過程與結果](CHANGELOG.md)。

| 新增功能 | 用途 | 主要入口（相對 `f1tenth_benchmarks/research/`） |
|---|---|---|
| Continuous 多圈模擬 | 一次初始化，跨圈保留物理狀態與轉向延遲 buffer | `continuous_sim.py`、`run_continuous_pp.py` |
| 閉合速度配置 | 納入末段接回首段之速度與煞車連續性約束 | `closed_velocity_profile.py` |
| 圈事件追蹤 | 區分 partial／full、起步／flying，拒絕異常弧長跳躍 | `lap_tracking.py`、`core/frenet_lap_tracking.py` |
| 紀錄與獨立重驗 | 保存 post-step 狀態、動作、時間與雜湊並支援重播核對 | `continuous_logging.py`、`overtaking/playback.py`、`overtaking/verify_session.py` |
| 六圖 Frenet 幾何建置 | 從閉合賽道、開放走廊或實測 PGM 建立參考線與精確邊界 | `core/geometry/build_map.py`、`build_open_map.py`、`build_external_map.py` |
| Frenet 雙向轉換與連續定位 | `x/y ↔ s/d`、跨接縫展開追蹤與 TF 資料適配 | `core/geometry/frenet.py`、`core/geometry/tracker.py` |
| 截面範圍與六圖檢視器 | 道路 `d` 區間查詢、拒絕原因診斷與本機 8765 檢視頁 | `core/geometry/section_ranges.py`、`core/geometry/viewer.py` |
| 1 mm / 5 mm 離線安全域 | 保守歐氏距離安全格、±2.5 cm 向內包絡與離線 `u_sites` 查表 | `overtaking/millimetre_domain.py`、`overtaking/reference_lookup.py` |
| 外側向內 Hermite＋B-spline 修正 | 直接生成 `C1–C5`（`C3` 固定純 `d=0` 中線），僅對失敗候選於共用預算內修補 | `overtaking/mm_bspline_repair.py`、`overtaking/reference_path.py`、`overtaking/session.py` |
| 三圓車體足跡與 5 mm 牆面查表 | 51×27 cm 三圓覆蓋（`r=15.95 cm`）＋ 5 mm 預建表與像素方格精確回退 | `collision/discs.py`、`overtaking/footprint_validation.py` |
| 同步雙車模擬與 Phase 2 超車 | 無 LiDAR 雙車環境、兩秒 Numba 動態推演、彎道限速、`8 m/s` 最佳化線與急彎等待區 | `collision/multi_car.py`、`overtaking/two_car_env.py`、`overtaking/two_car_decision.py`、`overtaking/fast_rollout.py`、`overtaking/raceline_cruise.py`、`run_two_car_candidates.py` |
| `weighted-fast` 成本選路（PR #23–25） | 原生選項摘要介面、快速特徵評估、加權成本排序與遲滯保護 | `overtaking/native_option_summary_v1.py`、`overtaking/fast_cost_v1.py`、`overtaking/fast_cost_selector_v1.py` |
| 啟動暖機與 Gen-2 GC 凍結（PR #26） | 執行前預編譯 Numba 核心並凍結靜態啟動物件以消除巡航途中 GC 停頓 | `overtaking/two_car_env.py`（`warmup_two_car_runtime`、`frozen_startup_gc`） |
| 雙語 GitHub Pages 互動回放 | 零相依靜態網頁，內建 5 組 `9b24294` 實測回放與 4 組聯動遙測圖 | `docs/index.html`、`docs/replay.js`、`docs/replay-data.js` |

## 狀態與邊界說明

- **雙車閉迴路控制**：`run_two_car_candidates.py --phase 2` 已完整接管自車轉向與目標速度（支援 `native` 與 `weighted-fast` 兩種選路模式），詳見[雙車決策介面](interfaces.md#雙車候選與超車決策)與[ROS 2 狀態機規格](ros2_overtaking_state_machine.md)。
- **10 Hz 即時性能**：在 PR #26（`9b24294`）與 2026-12-24 的 E1–E7 複雜基準實測中，ESP 彎道單步週期中位耗時降至 `4.87–5.45 ms`（P95 `5.24–9.57 ms`），`my_map`／`new` 窄道中位 `4.58–5.74 ms`。
- **ROS 2 實車部署**：實車部署套件與五節點架構（`overtaking_ros2` 四節點＋`car_control` 之 `pure_pursuit`）維護於獨立倉庫 [`weiks-solab/f1tenth`](https://github.com/weiks-solab/f1tenth)，已完成 480 回合離線核心 100% 數值對齊與五節點容器閉迴路測試；實體車上實地賽道感測整合為下一階段工作。
- **獨立研究分支**：`research/lmpc` 保留供 Learning Model Predictive Control 實驗使用。

# 專案文件索引

本目錄包含線上互動回放網頁（GitHub Pages）與實驗室交接技術文件。

- 線上互動回放：[GitHub Pages 雙語重播頁](https://ihave2brush.github.io/f1tenth_benchmarks/?lang=zh-TW)
- 專案主頁：[English README](../README.md) · [繁體中文 README](../README.zh-TW.md)
- 快速切入雙車超車：[ROS 2 狀態機與選路規格](project/ros2_overtaking_state_machine.md) · [現行決策介面](project/interfaces.md#雙車候選與超車決策) · [E1–E7 基準測試指令](project/usage.md#e1e7-多階段複雜基準與-weighted-fast-參數2026-12-24) · [完整修改紀錄](project/CHANGELOG.md)

## 技術與交接文件

| 文件 | 用途 |
|---|---|
| [部署與執行指南](DEPLOYMENT.md) | Docker（`Dockerfile`）、Python 3.9 環境、1,052 項回歸測試、基準 CLI 與 ROS 2 部署入口 |
| [修改過程與結果](project/CHANGELOG.md) | 唯一持續維護之演進、加速與基準實測紀錄（含 PR #18、#23–25、#26 與全彎道覆蓋測試） |
| [操作指南](project/usage.md) | Docker／Python 3.9 環境安裝、回歸測試、Frenet 建圖、離線安全域與雙車基準指令 |
| [ROS 2 狀態機與選路規格](project/ros2_overtaking_state_machine.md) | `CRUISE / FOLLOW / PASS / RETURN / STOP` 狀態圖、`weighted-fast` 參數與 topic 診斷 |
| [介面與座標規格](project/interfaces.md) | 來源姿態、Frenet 座標、候選格式與 Phase 2 驗證規則 |
| [功能與模組入口](project/features.md) | `f1tenth_benchmarks/research/` 各模組用途與入口對照 |
| [Frenet 地圖檢視器](project/viewer.md) | 本機 8765 六張正式地圖之幾何與截面查詢操作 |
| [Frenet 技術設計](project/frenet_runtime_validation_plan.md) | 精確查詢、快取與有效性設計 |
| [中線與播放設計](project/centerline_candidates_playback_plan.md) | 單車中線候選記錄／重播架構與資料格式 |

## 機器可讀基準數據與歸檔

- 最新 E1–E7 多階段基準摘要（引擎 `9b24294`）：[`project/reports/complex_benchmark_20261224.json`](project/reports/complex_benchmark_20261224.json)
- 雙車 Phase 1 原始設計文件：[`project/two_car_candidate_overtaking_plan.md`](project/two_car_candidate_overtaking_plan.md)
- 早期 2026-10-30 前之 28 份歷史工作報告與圖形歸檔：[`project/archive/experiments_through_20261030.zip`](project/archive/experiments_through_20261030.zip)（含逐檔 SHA-256 之 `MANIFEST.json`）

`project/reports/` 保存回歸測試依賴輸入與精簡機器可讀摘要；大型原始 `frames.json` 與 `domain.npz` 依 `.gitignore` 保留於本機 `Data/research/`，可依[操作指南](project/usage.md)隨時重建。

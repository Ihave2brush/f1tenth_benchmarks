# F1TENTH 即時 Frenet 雙車超車規劃

[互動展示](https://ihave2brush.github.io/f1tenth_benchmarks/?lang=zh-TW) · [ROS 2 實車倉庫](https://github.com/weiks-solab/f1tenth) · [English](README.md)

一套閉迴路 Frenet 雙車超車規劃器，能否在 **100 ms（10 Hz）單執行緒 CPU 預算**內，同步完成五候選軌跡生成、三圓車體足跡碰撞驗證，以及兩秒時空雙車推演——並安全通過高速長彎、多彎點技術 S 彎、最急髮夾彎、起終點跨圈縫線與實測窄道？

**在加速後的 `9b24294` 引擎上，單步完整週期中位耗時由 66–205 ms 降至 4.6–5.7 ms（提速 12–38 倍、降低 91%–97%），11 組複雜基準情境零碰撞／零餘量事件，並於 ROS 2 480 回合核心對齊測試中達成 100% 軌跡與選路一致。**

![ESP 高速長緩彎 4.0 vs 3.2 m/s 超車回放](media/esp-sweeping-bend.gif)

*ESP 高速長緩彎（`s = 34.5–66.3 m`、`4.0 vs 3.2 m/s`、ROS 2 `weighted-fast` 權重）。圖中呈現五條 Frenet 候選路徑 `C1–C5`（實線藍＝選定、灰＝可行、虛線紅＝拒絕）、51×27 cm 車身與三圓外包圓、前車預測推演（橘色虛線）與即時三圓車間淨空。*

<details>
<summary>更多複雜場景：最急髮夾彎等待與 8 m/s 出彎超車、起終點縫線跨圈超車、實測窄道安全跟車</summary>

#### ESP 最急髮夾彎等待區（170–202 m）→ 出彎超車 → 8.0 m/s 最佳化線
![ESP 髮夾彎等待與出彎超車](media/esp-hairpin-wait.gif)

#### ESP 起終點縫線跨圈超車（236.91 → 0 m）
![ESP 起終點縫線跨圈超車](media/esp-seam-crossing.gif)

#### 實測 LiDAR 窄道（`my_map`，1 mm 安全域）—— 拒絕危險硬超、全程安全跟車
![my_map 窄道安全跟車](media/my-map-narrow-follow.gif)

</details>

---

## 多階段複雜場景基準測試（`9b24294`）

下列結果皆於本機 Docker 單執行緒環境（`Python 3.9.25`、`NumPy 1.22.0`、`Numba 0.57.1`、`--warmup-steps 3`）在 `9b24294` 引擎上實測，車體採 51×27 cm 三圓覆蓋（半徑 `15.95 cm`、物理牆面／車間餘量 `5 cm`、推演門檻車間 `9 cm`／牆面 `7 cm`）。機器可讀完整摘要見 [`docs/project/reports/complex_benchmark_20261224.json`](docs/project/reports/complex_benchmark_20261224.json)。

### 1. 同場景加速前後對照（PR #26 前 vs. `9b24294`）

| 測試場景 | PR #26 前 p50 / P95 / max | `9b24294` p50 / P95 / max | 提速倍率（p50） | 執行結果 |
|---|---:|---:|---:|---|
| ESP 高速長緩彎（`s0=34.5 m`、`4.0 vs 3.2 m/s`、原生規則） | 185.9 / 217.0 / 307.0 ms | **5.13 / 5.31 / 6.07 ms** | **36.2×（−97.2%）** | 完成 1 次超車、0 事件 |
| ESP 急彎近距遭遇（`s0=193 m`、`3.6 vs 3.2 m/s`、原生規則） | 185.9 / 274.4 / 345.2 ms | **4.87 / 5.39 / 8.13 ms** | **38.2×（−97.4%）** | 先跟車後切出、0 事件 |
| ESP 完整 3 圈 `8.0 m/s` 最佳化線＋套圈（`2,840` 步、原生規則） | 65.9 / 98.3 / 267.3 ms | **5.38 / 7.52 / 108.4 ms*** | **12.2×（−91.8%）** | 完成 4 次超車、0 事件 |
| `new` 5 mm 實測窄道 3 圈（`738` 步、`weighted-fast`） | 59.3 / 67.7 / 121.1 ms | **4.58 / 8.41 / 18.98 ms** | **13.0×（−92.3%）** | 0 強行超車、0 事件 |

*\*在 2,840 步離線錄製回放中，純「規劃＋決策（`plan + decision`）」耗時全程維持 **p50 1.99 ms / P95 4.46 ms / max 14.74 ms**。第 2,749 步出現的單次 108.4 ms 總週期尖峰，來自模擬器錄製外殼持續在記憶體累積 2,840 筆完整 `frames` 字典而觸發 CPython Gen-2 GC，而非規劃核心（線上 ROS 2 節點不會在記憶體保留歷史回放緩衝）。*

### 2. 完整 E1–E7 複雜賽道測試矩陣（ROS 2 `weighted-fast` 權重：`0.10 / 0.05 / 0.85`、`c0 = 0.20 m`）

| 編號 | 賽道與幾何區段 | 速度（自 / 前） | 超車數 | 事件數 | 最小三圓淨空 | 週期 p50 / P95 / max | 關鍵行為觀察 |
|---|---|---|---:|---:|---:|---:|---|
| **E1** | ESP Turn 1–2 S 彎進彎（`s0=14 m`、`\|κ\|=0.72 /m`） | 3.5 / 2.3 m/s | 1 | 0 | 10.0 cm | 4.97 / 5.39 / 6.51 ms | 通過 Turn 1 彎點完成換道超車與回中線 |
| **E2a** | ESP 高速長緩彎（`s0=34.5 m`、原生規則） | 4.0 / 3.2 m/s | 1 | 0 | 28.7 cm | 5.13 / 5.31 / 6.07 ms | 淨空優先排序；於 `t = 6.0 s` 完成回正 |
| **E2b** | ESP 高速長緩彎（`s0=34.5 m`、ROS 2 權重） | 4.0 / 3.2 m/s | 1 | 0 | 14.4 cm | 5.25 / 5.64 / 6.16 ms | 進度權重 `0.85` 使超車**快 1.4 秒**完成（`4.6 s`） |
| **E3** | ESP 多彎點技術 S 彎（`s0=60 m`） | 3.2 / 2.0 m/s | 1 | 0 | 11.8 cm | 4.95 / 5.24 / 6.48 ms | 越過 `s=68 m` 彎點完成超車，續航通過 `89 / 111 m` |
| **E4a** | ESP 最急髮夾彎等待與出彎（`s0=172 m`、`\|κ\|=1.40 /m`） | 4.0–8.0 / 2.5 m/s | 1 | 0 | 13.6 cm | 5.22 / 9.57 / 16.90 ms | 於 `[170, 202] m` 跟車 11.4 s，出區 `202.6 m` 超車切入 `8.0 m/s` |
| **E5** | ESP 起終點縫線跨圈（`s0=228 → 236.9 → 0 m`） | 3.5 / 2.3 m/s | 1 | 0 | 9.0 cm | 4.92 / 5.27 / 6.45 ms | `s=236.1 m` 啟動回正、跨線後於 `5.5 m` 平順完成 |
| **E6b** | ESP 完整 3 圈 `8.0 m/s` 最佳化線＋套圈（`2,840` 步） | 4.0–8.0 / 2.5 m/s | 4 | 0 | 10.7 cm | 5.45 / 7.51 / 119.0 ms* | 284 秒完成 4 次套圈超車；1 步讓行、0 碰撞 |
| **E7a** | `my_map` 1 mm 實測 LiDAR 窄道（`11.93 m`） | 1.2 / 0.9 m/s | 0 | 0 | 46.7 cm | 5.74 / 12.63 / 13.59 ms | 側向不通過三圓檢查 → 拒絕硬超、整圈安全跟車 |
| **E7b** | `new` 5 mm 實測 LiDAR 窄道 3 圈（`738` 步） | 0.85 / 0.50 m/s | 0 | 0 | 10.8 cm | 4.58 / 8.41 / 18.98 ms | 寬段探測側道（`472` 步）、窄段退回跟車（`266` 步） |

*E2a 與 E2b 對照說明：*在完全相同的初始條件下，僅將選路策略由原生淨空優先（`E2a`）改為 ROS 2 `weighted-fast` 權重（`w = (0.10, 0.05, 0.85)`、`c0 = 0.20 m`），超車耗時由 `5.7 s`（`0.3 → 6.0 s`）縮短為 `4.3 s`（`0.3 → 4.6 s`），代價是最小三圓車間淨空由 `28.7 cm` 降為 `14.4 cm`——仍穩定高於 `9 cm` 推演門檻與 `5 cm` 物理包絡。

---

## 為何能從 185 ms 壓縮至 ~5 ms？

早期 V5.2 型流程在每個 100 ms 控制步內重複執行多初值最佳化、光柵射線查詢與逐像素三圓碰撞判定（`my_map` 中位 `588 ms`、ESP 彎道 `186–205 ms`）。在不放寬安全門檻的前提下，本專案透過五層架構最佳化達成 ~5 ms 單步耗時：

1. **離線毫米級安全域與 `u_sites` 弧長查表**（`millimetre_domain.py`、`reference_lookup.py`）：離線預先枚舉 1 mm 或 5 mm 保守歐氏距離安全格（含 ±2.5 cm 向內收斂包絡），並儲存對應的參考線參數 `u_sites`，將線上反覆數值反投影與光柵射線查詢降至 `O(1)` 查表。
2. **外側向內 Hermite 剪枝＋合作式預算 B-spline 修正**（`mm_bspline_repair.py`）：五條候選（`C1–C5`，其中 `C3` 固定為純 `d = 0` 參考中線）優先以解析三次 Hermite 直接生成，從最外側向內核對邊界並利用同族包覆省略冗餘檢查，僅對失敗候選在共用預算內啟動五次 B-spline SLSQP 修正。
3. **5 mm 三圓牆面查表＋邊界精確回退**（`footprint_validation.py`、`discs.py`）：預建 5 mm 保守牆面安全表（`r_eff = 15.95 + 5.0 cm`），於微秒級別快速過濾確定安全／確定撞牆姿態，僅在臨界帶回退至精確像素方格三圓判定——使精確檢查次數減少 **>93%**（`my_map` `153,152 → 513` 次、`new` `80,643 → 144` 次，靜態三圓關卡中位耗時由 `43.2 → 2.8 ms` 與 `21.1 → 1.45 ms`）。
4. **Numba 編譯雙車推演與動力學核心**（`fast_rollout.py`、`fast_cost_v1.py`、`multi_car.py`）：將兩秒雙車預演、Pure Pursuit 前視交點、單車動力學積分與 `weighted-fast` 特徵評估全數改寫為 `@njit` 核心，並於 ROS 2 端啟用磁碟快取預載（冷啟動編譯由 `~1.1 s` 降至 `0.03 s`）。
5. **啟動暖機＋CPython Gen-2 垃圾回收凍結**（`two_car_env.py::frozen_startup_gc`）：啟動前執行暖機步數以編譯 JIT 核心並回收約 8.3 萬個 Numba 編譯暫存物件，隨後呼叫 `gc.freeze()` 將約 21 萬個靜態啟動常駐物件移入永久代，消除巡航途中約 83 ms 的 Gen-2 GC 停頓。

**髮夾彎回正邊界（`E4` 與 `E6`）：** 在 ESP 以 `8.0 m/s` 最佳化線追近套圈時，若於最急髮夾彎區段（`s = 184–202 m`、`|κ| = 1.40 /m`）內啟動側向超車，先前曾於 `t = 171.89 s`（`s = 195.3 m`）因回線空間不足觸發 5 cm 車間餘量事件。於 `s = 170–202 m` 加入急彎等待區（區內維持中線跟車，出區 `s > 202 m` 即刻恢復側向超車）後，三圈四次套圈全程零事件（`E6a/b`）。

---

## ROS 2 Humble 實車對齊與容器實測

規劃核心（`f1tenth_overtaking_core`）與四節點 ROS 2 Humble 系統（`overtaking_ros2`）部署於實車專案倉庫 [`weiks-solab/f1tenth`](https://github.com/weiks-solab/f1tenth)（核心版本 `5a8a9f4` 對齊本倉庫 `9b24294`）。

| 驗證項目 | 測試範圍 | 實測結果 |
|---|---|---|
| 核心數值對齊（模擬器 `9b24294` vs. ROS 2 `5a8a9f4`） | 4 組場景共 480 回合（`my_map`、`new`、`esp`） | **100% 一致**（誤差容限 `1e-7 m`）；**125 / 125** 多選項成本排序全相同 |
| ROS 2 核心計算延遲 | 480 回合、單執行緒 | **p50 3.85–9.18 ms**、**P95 12.04–12.80 ms**、**0 / 480** 超過 100 ms |
| Numba 磁碟快取預載 | 容器冷啟動（38 份快取檔） | **~1.1 s → 0.03 s** |
| 五節點容器閉迴路測試（`my_map`） | Odom / 固定 0.6 m / 固定 0.45 m（各 120 步） | **118 / 120**、**117 / 120**、**119 / 120** 準時有效指令 |
| 五節點容器閉迴路測試（`new`） | 固定 0.6 m / Odom（各 120 步） | 固定 **118 / 120**；Odom **108 / 120**（其中 5 筆因 25 Hz 發布節奏造成時間差 > 30 ms 觸發保守過期保護） |

完整的 ROS 2 狀態轉換圖、啟動／回正門檻與 `STOP` 診斷欄位說明，請見 [`docs/project/ros2_overtaking_state_machine.md`](docs/project/ros2_overtaking_state_machine.md)。

---

## 快速開始

### 1. 可重現 Docker 環境（與 GitHub Actions CI 完全對齊）

```bash
git clone --recurse-submodules https://github.com/Ihave2brush/f1tenth_benchmarks.git
cd f1tenth_benchmarks
docker build -t f1tenth-research:py39 .

# 執行完整 1,052 項回歸測試
docker run --rm --user "$(id -u):$(id -g)" \
  -e NUMBA_CACHE_DIR=/tmp/numba -e MPLCONFIGDIR=/tmp/mpl \
  -v "$(pwd):/workspace:ro" -w /workspace \
  f1tenth-research:py39 pytest -p no:cacheprovider
```

### 2. 本機 Python 3.9 虛擬環境

```bash
git submodule update --init --recursive
python3.9 -m pip install -r requirements-ci.txt
python3.9 -m pip install --no-deps ./trajectory_planning_helpers
python3.9 -m pip install --no-deps -e .
python3.9 -m pip check
pytest -p no:cacheprovider
```

### 3. 執行複雜彎道超車模擬（套用 ROS 2 `weighted-fast` 權重）

```bash
python -B -m f1tenth_benchmarks.research.run_two_car_candidates \
  --phase 2 --map esp --original-esp-control --rolling-start \
  --ego-start-s 34.5 --gap 1.5 --ego-speed 4.0 --lead-speed 3.2 \
  --path-lookahead-m 4.1 --seconds 8 --warmup-steps 3 \
  --cost-selector weighted-fast \
  --cost-weight-length 0.10 --cost-weight-risk 0.05 --cost-weight-progress 0.85 \
  --cost-scale-length-m 3.0 --cost-scale-risk-m 0.20 --cost-scale-progress-m 1.0 \
  --cost-clearance-ref-m 0.20 --cost-switch-margin 0.0 \
  --output Data/research/overtaking/esp_sweeping_bend_demo
```

*說明：離線安全域（`domain.npz`）未納入 Git；省略 `--domain-dir` 時程式會於輸出目錄自動建立並驗證對應安全域（首次約需 `my_map` 10 s、`new` 1 s、5 mm `esp` 27 s），後續可透過 `--domain-dir` 直接重用。*

### 4. 開啟六張正式 Frenet 地圖檢視器

```bash
python -B -m f1tenth_benchmarks.research.core.geometry.viewer \
  --catalog maps/frenet/inspector_catalog.json --port 8765
```

---

## 專案結構與交接文件索引

| 路徑 | 用途 |
|---|---|
| [`f1tenth_benchmarks/research/core/`](f1tenth_benchmarks/research/core/) | Continuous 連續圈模擬器、閉合速度配置、六圖 Frenet 幾何（`maps/frenet/`）、連續定位追蹤與檢視器 |
| [`f1tenth_benchmarks/research/overtaking/`](f1tenth_benchmarks/research/overtaking/) | 離線安全域、Hermite＋預算式 B-spline 修正、三圓足跡驗證、Phase 2 超車狀態機、Numba 推演與 `weighted-fast` 選路 |
| [`f1tenth_benchmarks/research/collision/`](f1tenth_benchmarks/research/collision/) | 三圓車體幾何、像素方格佔用圖與同步雙車物理模擬器 |
| [`docs/project/usage.md`](docs/project/usage.md) | 測試、Frenet 建圖、離線安全域與所有雙車基準指令操作指南 |
| [`docs/project/interfaces.md`](docs/project/interfaces.md) | 座標語意、候選資料格式、驗證規則與 Phase 2 決策門檻規格 |
| [`docs/project/ros2_overtaking_state_machine.md`](docs/project/ros2_overtaking_state_machine.md) | ROS 2 超車狀態圖（`CRUISE / FOLLOW / PASS / RETURN / STOP`）、`weighted-fast` 參數與 topic 診斷指令 |
| [`docs/project/CHANGELOG.md`](docs/project/CHANGELOG.md) | 由初始連續圈整合至 PR #26 與 E1–E7 基準測試之完整演進紀錄 |
| [`docs/project/reports/complex_benchmark_20261224.json`](docs/project/reports/complex_benchmark_20261224.json) | 引擎 `9b24294` 之 E1–E7 機器可讀完整實驗數據 |
| [`docs/`](docs/) | 透過 GitHub Pages 發布之雙語靜態互動回放網頁 |

---

## 分工歸屬與已知限制

- **上游模擬器與原版基準**：Fork 自 [`BDEvan5/f1tenth_benchmarks`](https://github.com/BDEvan5/f1tenth_benchmarks)（Evans et al., 2024，Apache 2.0）；原版 Classical、Mapless、DRL 與 Local-map 腳本均保留於 `f1tenth_benchmarks/run_scripts/`。
- **個人負責項目（本倉庫與 `weiks-solab/f1tenth`）**：Continuous 連續圈模擬與閉合速度配置（PR #1–#3）；六張賽道 Frenet 幾何建置、檢視器與連續定位追蹤（PR #6）；1 mm / 5 mm 離線安全域、外側向內 Hermite＋預算式 B-spline 修正與三圓足跡關卡（PR #7–#9）；雙車 Phase 1/2 超車狀態機與 8 m/s 最佳化線套圈整合（PR #18）；10 Hz 即時加速（離線 `u_sites` 查表、5 mm 三圓牆面表、Numba 推演／動力學核心、Gen-2 GC 凍結，PR #26）；以及 ROS 2 Humble 實車部署套件與 480 回合數值對齊驗證（`weiks-solab/f1tenth` PR #1–#2）。
- **隊友貢獻（`tim8026796-coder`）**：初期 V5.2 自適應路徑基準（PR #4–#5）、中線基準稽核（PR #10），以及 `weighted-fast` 加權快速成本選路器、原生選項摘要介面與遲滯保護模組（PR #23–#25）。
- **已知限制**：三圓檢查屬於沿解析曲線之離散取樣驗證（靜態每 `1 cm`、動態推演每 `50 ms`），尚非連續掃掠體積數學證明；ESP 急彎等待區（`170–202 m`）目前為賽道指定保護規則而非通用曲率推導規則；結合實車感測／SLAM 之實體賽道閉迴路測試屬下一階段工作。
- **獨立研究分支**：[`research/lmpc`](https://github.com/Ihave2brush/f1tenth_benchmarks/tree/research/lmpc) 獨立保留供 Learning Model Predictive Control 研究使用。

國立臺灣大學機械工程學系 — 智慧車輛專題（F1TENTH），2026 年秋季。

<details>
<summary>上游引用與授權（Apache 2.0）</summary>

沿用 [Apache 2.0 授權](LICENSE.md)。引用原版 F1TENTH benchmark 框架請註明：

```bibtex
@article{evans2024unifying,
  title={Unifying F1TENTH Autonomous Racing: Survey, Methods and Benchmarks},
  author={Benjamin David Evans and Raphael Trumpp and Marco Caccamo and Felix Jahncke and Johannes Betz and Hendrik Willem Jordaan and Herman Arnold Engelbrecht},
  journal={arXiv preprint arXiv:2402.18558},
  year={2024}
}
```

</details>

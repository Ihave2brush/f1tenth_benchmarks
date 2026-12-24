# F1TENTH Real-Time Frenet Overtaking

[Interactive demo](https://ihave2brush.github.io/f1tenth_benchmarks/) · [Deployment & CLI](docs/DEPLOYMENT.md) · [ROS 2 vehicle repo](https://github.com/weiks-solab/f1tenth) · [繁體中文](README.zh-TW.md)

Can a closed-loop Frenet two-car overtaking planner run five-candidate trajectory generation, three-disc vehicle footprint checking, and two-second dynamic rollouts inside a **100 ms (10 Hz) single-threaded CPU budget** across every corner on a circuit and narrow real LiDAR tracks?

On the accelerated `9b24294` engine, **median cycle time drops from 66–205 ms to 4.6–5.7 ms (12–38× faster, −91% to −97%) with zero collisions across all 16 benchmark scenarios — covering every corner complex on ESP (all 15 turns, `|κ|` up to 1.40 /m), 3-lap `8.0 m/s` raceline lapping, and narrow real LiDAR tracks — plus 100% parity across 480 ROS 2 verification rounds.**

![ESP fast sweeping bend overtake at 4.0 vs 3.2 m/s](media/esp-sweeping-bend-en.gif)

*ESP Turn 3 sweeping bend (`4.0 vs 3.2 m/s`, ROS 2 `weighted-fast` weights). Five Frenet candidates `C1–C5` (blue = selected, gray = valid, red dashed = rejected), 51×27 cm three-disc footprints, lead prediction rollout (amber), and live clearance. Click any chart in the [interactive demo](https://ihave2brush.github.io/f1tenth_benchmarks/) to inspect every frame.*

<details>
<summary>Watch three more scenarios: sharpest hairpin hold &amp; 8 m/s exit, start/finish seam, and narrow LiDAR follow</summary>

**ESP sharpest hairpin hold (`170–202 m`) → exit pass → `8.0 m/s` raceline**

![ESP hairpin wait and exit pass](media/esp-hairpin-wait-en.gif)

**ESP start/finish seam crossing (`236.91 → 0 m`)**

![ESP start/finish seam crossing](media/esp-seam-crossing-en.gif)

**Narrow real LiDAR track (`my_map`, 1 mm) — refuses unsafe pass, holds safe follow**

![my_map narrow track safe follow](media/my-map-narrow-follow-en.gif)

</details>

## Benchmark highlights

All 16 runs were executed single-threaded in Docker (`Python 3.9.25`, `Numba 0.57.1`, `--warmup-steps 3`, 51×27 cm three-disc bodies, 5 cm physical / 9 cm rollout pair guard). Full machine-readable data: [`complex_benchmark_20261224.json`](docs/project/reports/complex_benchmark_20261224.json).

| Scenario (`9b24294`) | Outcome | Cycle p50 / P95 | vs. Pre-PR #26 |
| :--- | :--- | ---: | :--- |
| ESP all 7 corner complexes (`T1–T15`, `\|κ\| = 0.20–1.40 /m`) | **8 / 8 passes, 0 events** | **4.94–5.25 / 5.24–11.38 ms** | **36–38× faster** (`185.9 ms` on T3 / T13) |
| ESP Turn 3 sweeping bend (`4.0 vs 3.2 m/s`, native vs. ROS 2) | 1 pass, 0 events | 5.13 / 5.25 ms p50 | ROS 2 `0.85` progress weight finishes **1.4 s earlier** (`14.4` vs. `28.7 cm` clr) |
| ESP sharpest hairpin hold → `8.0 m/s` raceline (`s=170–202 m`) | 1 pass, 0 events | 5.22 / 9.57 ms | Holds `11.4 s` in hairpin, passes at `202.6 m`, `13.6 cm` min clr |
| ESP start/finish seam (`236.91 → 0 m`, `3.5 vs 2.3 m/s`) | 1 pass, 0 events | 4.92 / 5.27 ms | Continuous unwrapped Frenet return (`236.1 → 5.5 m`), `9.0 cm` min clr |
| ESP 3-lap `8.0 m/s` raceline + lapping (`2,840` steps, `284 s`) | **4 passes, 0 events** | **5.38 / 7.52 ms*** | **12.2× faster** (`65.9 / 98.3 ms`); `plan + dec` max `14.74 ms` |
| Narrow real LiDAR tracks (`my_map` 1 mm / `new` 5 mm 3-lap) | 0 forced passes, 0 events | 5.74 / 4.58 ms p50 | Safe follow (`46.7` / `10.8 cm` min clr); **13.0× faster** on `new` |

*\*In the 2,840-step offline recording run, pure `plan + decision` stayed at `1.99 / 4.46 / 14.74 ms` (p50 / P95 / max); one 108 ms total-cycle spike at step 2,749 came from CPython Gen-2 GC scanning the in-memory `frames` recording list (absent in online ROS 2).*

<details>
<summary>Full ESP all-corner coverage matrix (all 7 corner complexes / 15 turns, ROS 2 weights, 0 events)</summary>

| Complex | Turns & arc `s` | Peak `\|κ\|` | Speeds | Result & behavior | Min clr | Cycle p50 / max |
|---|---|---:|---|---|---:|---:|
| **C1** | T1–T2 (`22.1–31.0 m`) | 0.722 /m | 3.5 / 2.3 | 1 pass (`14.0 → 26.3 m`, direct) | 10.0 cm | 4.97 / 6.51 ms |
| **C2** | T3 (`35.1–47.3 m`) | 0.201 /m | 4.0 / 3.2 | 1 pass (`35.7 → 52.7 m`, direct) | 14.4 cm | 5.25 / 6.16 ms |
| **C3** | T4–T5 (`66.5–77.8 m`) | 0.605 /m | 3.2 / 2.0 | 1 pass (`60.0 → 72.9 m`, direct) | 11.8 cm | 4.95 / 6.48 ms |
| **C4** | T6 (`87.7–92.8 m`) | 0.756 /m | 3.5 / 2.3 | 1 pass (`81.0 → 105.5 m`, 0.4 s apex yield) | 8.9 cm | 4.96 / 6.46 ms |
| **C5a** | T7 (`109.8–114.0 m`) | 0.642 /m | 3.5 / 2.3 | 1 pass (`104.0 → 123.6 m`, 0.5 s apex yield) | 7.3 cm | 4.99 / 6.50 ms |
| **C5b** | T8 (`126.9–133.2 m`) | 0.281 /m | 3.8 / 2.6 | 1 pass (`121.0 → 132.3 m`, direct) | 9.6 cm | 4.94 / 8.73 ms |
| **C6** | T9–T10 (`158.0–167.6 m`) | 1.210 /m | 3.5 / 2.3 | 1 pass (`151.0 → 181.8 m`, 0.2 s apex yield) | 9.7 cm | 5.16 / 14.18 ms |
| **C7** | T11–T15 (`168.2–206.1 m`) | 1.399 /m | 3.5 / 2.3 | 1 pass (`178.0 → 192.3 m`, direct at 3.5 m/s) | 9.8 cm | 4.95 / 15.87 ms |

</details>

## What makes 10 Hz possible?

- **Offline millimetre domains & `u_sites` lookup.** Precomputes 1 mm / 5 mm conservative Frenet clearance corridors (`±2.5 cm` inward envelope) and spline parameters `u_sites`, replacing online arc inversions and raycasts with `O(1)` lookup.
- **Outside-in Hermite + budgeted B-spline repair.** Generates `C1–C5` directly (`C3` always pure `d = 0`), prunes inner boundary checks from passing extremes, and invokes cooperative-budget quintic SLSQP repair only when direct curves fail.
- **5 mm three-disc wall grid + Numba + GC freeze.** Conservative wall lookup cuts exact three-disc pixel checks by **>93%** (`43.2 → 2.8 ms` on `my_map`, `21.1 → 1.45 ms` on `new`); Numba `@njit` accelerates 2-second rollouts and bicycle dynamics, while `gc.freeze()` removes ~83 ms CPython Gen-2 pauses.
- **Hairpin safety discipline.** Moderate-speed passes (`3.5 vs 2.3 m/s`) clear all 7 ESP corner complexes directly with automatic apex `yield` gating where `|κ| ≥ 0.64 /m`; high-speed `8.0 m/s` raceline lapping enforces an explicit hold zone (`s = 170–202 m`) until corner exit.

## ROS 2 Humble vehicle parity

The planning core (`f1tenth_overtaking_core`, `5a8a9f4`) and 5-node ROS 2 Humble stack (`4` nodes in `overtaking_ros2` + modified `pure_pursuit` in `car_control`) live in [`weiks-solab/f1tenth`](https://github.com/weiks-solab/f1tenth).

| Verification | Scope | Result |
| :--- | :--- | :--- |
| Core offline parity (`9b24294` vs. `5a8a9f4`) | 480 rounds across 4 scenarios (`my_map`, `new`, `esp`) | **100% match** (`≤ 1e-7 m`), **125 / 125** multi-option cost rankings identical |
| Core offline compute & Numba cache | 480 rounds single-threaded; 38 Numba cache files | **p50 3.85–9.18 ms**, **P95 ≤ 12.80 ms**, `0 / 480 > 100 ms`; cold reload `~1.1 → 0.03 s` |
| 5-node container closed-loop | 120 ticks each (`my_map` / `new`) | `my_map` **117–119 / 120**; `new` **118 / 120** fixed, **108 / 120** Odom (5 stale > 30 ms at 25 Hz) |

## Project documentation

| Guide | Contents |
| :--- | :--- |
| [Deployment & CLI](docs/DEPLOYMENT.md) | Docker build (`Dockerfile`), Python 3.9 setup, 1,052-test regression suite, benchmark CLI, and Frenet viewer |
| [ROS 2 state machine](docs/project/ros2_overtaking_state_machine.md) | `CRUISE / FOLLOW / PASS / RETURN / STOP` diagram, `weighted-fast` parameters, and topic diagnostics |
| [Interfaces & coordinates](docs/project/interfaces.md) | Frenet conventions, candidate schemas, and Phase 2 decision thresholds |
| [Modules & features](docs/project/features.md) | Module index under `f1tenth_benchmarks/research/` |
| [Changelog & results](docs/project/CHANGELOG.md) | Full chronological log from continuous-lap integration through PR #26 and all-corner benchmarks |
| [`research/lmpc` branch](https://github.com/Ihave2brush/f1tenth_benchmarks/tree/research/lmpc) | Independent Learning MPC experiments |

**Contributions & scope.** Forked from [`BDEvan5/f1tenth_benchmarks`](https://github.com/BDEvan5/f1tenth_benchmarks) (Evans et al., 2024, [Apache 2.0](LICENSE.md)). Continuous simulation, 6-track Frenet pipeline, offline domains, Hermite/B-spline repair, 3-disc collision, Phase 1/2 overtaking, PR #26 10 Hz acceleration, and ROS 2 deployment (`weiks-solab/f1tenth` PR #1–#2) by Chen-Shuo Hsu (`Ihave2brush`, PR #1–#3, #6–#9, #18, #26–#29); V5.2 baseline, audit, and `weighted-fast` cost selector (PR #4–#5, #10, #23–#25) by teammate `tim8026796-coder`. Three-disc validation uses discrete curve sampling rather than continuous swept-volume proofs; full physical track runs with live perception remain next-stage work. Department of Mechanical Engineering, National Taiwan University (Fall 2026).

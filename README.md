# F1TENTH Real-Time Frenet Overtaking

[Interactive demo](https://ihave2brush.github.io/f1tenth_benchmarks/) · [ROS 2 vehicle repo](https://github.com/weiks-solab/f1tenth) · [繁體中文](README.zh-TW.md)

Can a closed-loop Frenet two-car overtaking planner run five-candidate trajectory generation, three-disc vehicle footprint checking, and two-second dynamic multi-car rollouts inside a **100 ms (10 Hz) single-threaded CPU budget** — across fast bends, multi-apex chicanes, hairpins, start/finish seams, and narrow real LiDAR tracks?

**On the accelerated `9b24294` engine, yes: median full-cycle latency drops from 66–205 ms to 4.6–5.7 ms (12–38× faster, −91% to −97%) with zero collisions across all 11 complex benchmark scenarios and 100% trajectory/decision parity across 480 ROS 2 verification rounds.**

![ESP fast sweeping bend overtake at 4.0 vs 3.2 m/s](media/esp-sweeping-bend-en.gif)

*ESP fast sweeping bend (`s = 34.5–66.3 m`, `4.0 vs 3.2 m/s`, ROS 2 `weighted-fast` weights). Five Frenet candidates `C1–C5` (solid blue = selected, gray = valid, dashed red = rejected), 51×27 cm bodies with three-disc envelopes, lead prediction rollout (amber dashed), and live 3-disc clearance.*

<details>
<summary>More scenarios: sharpest hairpin wait &amp; exit to 8 m/s raceline, start/finish seam crossing, and narrow real LiDAR safe follow</summary>

#### ESP sharpest hairpin wait zone (170–202 m) → exit pass → 8.0 m/s raceline
![ESP hairpin wait and exit pass](media/esp-hairpin-wait-en.gif)

#### ESP start/finish seam crossing overtake (236.91 → 0 m)
![ESP start/finish seam crossing](media/esp-seam-crossing-en.gif)

#### Narrow real LiDAR track (`my_map`, 1 mm domain) — refuses unsafe pass, holds safe follow
![my_map narrow track safe follow](media/my-map-narrow-follow-en.gif)

</details>

---

## Multi-stage benchmark results (`9b24294`)

All runs below were executed single-threaded in Docker (`Python 3.9.25`, `NumPy 1.22.0`, `Numba 0.57.1`, `--warmup-steps 3`) on the latest `9b24294` engine with 51×27 cm three-disc footprints (`r = 15.95 cm`, 5 cm physical wall/pair envelope, 9 cm rollout pair guard, 7 cm rollout wall guard). Machine-readable summary: [`docs/project/reports/complex_benchmark_20261224.json`](docs/project/reports/complex_benchmark_20261224.json).

### 1. Same-scenario acceleration (before vs. after PR #26)

| Scenario | Pre-PR #26 p50 / P95 / max | `9b24294` p50 / P95 / max | Speedup (p50) | Outcome |
|---|---:|---:|---:|---|
| ESP sweeping bend (`s0=34.5 m`, `4.0 vs 3.2 m/s`, native) | 185.9 / 217.0 / 307.0 ms | **5.13 / 5.31 / 6.07 ms** | **36.2× (−97.2%)** | 1 pass, 0 events |
| ESP hairpin encounter (`s0=193 m`, `3.6 vs 3.2 m/s`, native) | 185.9 / 274.4 / 345.2 ms | **4.87 / 5.39 / 8.13 ms** | **38.2× (−97.4%)** | safe hold → pass, 0 events |
| ESP 3-lap `8.0 m/s` raceline + lapping (`2,840` steps, native) | 65.9 / 98.3 / 267.3 ms | **5.38 / 7.52 / 108.4 ms*** | **12.2× (−91.8%)** | 4 passes, 0 events |
| `new` 5 mm narrow track 3-lap (`738` steps, `weighted-fast`) | 59.3 / 67.7 / 121.1 ms | **4.58 / 8.41 / 18.98 ms** | **13.0× (−92.3%)** | 0 forced passes, 0 events |

*\*In the 2,840-step offline recording run, pure `plan + decision` latency stayed at **p50 1.99 ms / P95 4.46 ms / max 14.74 ms** across all 2,840 steps. The single 108.4 ms total-cycle outlier at step 2,749 came from CPython Gen-2 GC scanning the growing in-memory `frames` recording list in the simulation harness, not the planner itself (which does not retain historical frame dicts in ROS 2).*

### 2. Full E1–E7 complex track suite (ROS 2 `weighted-fast` weights: `0.10 / 0.05 / 0.85`, `c0 = 0.20 m`)

| ID | Track & geometric regime | Speeds (Ego / Lead) | Passes | Events | Min 3-disc clr | Cycle p50 / P95 / max | Notes |
|---|---|---|---:|---:|---:|---:|---|
| **E1** | ESP Turn 1–2 S-entry (`s0=14 m`, `\|κ\|=0.72 /m`) | 3.5 / 2.3 m/s | 1 | 0 | 10.0 cm | 4.97 / 5.39 / 6.51 ms | Completes pass + return through Turn 1 apex |
| **E2a** | ESP sweeping bend (`s0=34.5 m`, native rule) | 4.0 / 3.2 m/s | 1 | 0 | 28.7 cm | 5.13 / 5.31 / 6.07 ms | Clearance-first tie-break; finishes at `t = 6.0 s` |
| **E2b** | ESP sweeping bend (`s0=34.5 m`, ROS 2 weights) | 4.0 / 3.2 m/s | 1 | 0 | 14.4 cm | 5.25 / 5.64 / 6.16 ms | Progress weight `0.85` finishes **1.4 s earlier** (`4.6 s`) |
| **E3** | ESP multi-apex technical S-bend (`s0=60 m`) | 3.2 / 2.0 m/s | 1 | 0 | 11.8 cm | 4.95 / 5.24 / 6.48 ms | Passes across `s=68 m` apex, cruises through `89 / 111 m` |
| **E4a** | ESP sharpest hairpin wait & exit (`s0=172 m`, `\|κ\|=1.40 /m`) | 4.0–8.0 / 2.5 m/s | 1 | 0 | 13.6 cm | 5.22 / 9.57 / 16.90 ms | Holds 11.4 s in `[170, 202] m`, passes at `202.6 m`, `8.0 m/s` raceline |
| **E5** | ESP start/finish seam (`s0=228 → 236.9 → 0 m`) | 3.5 / 2.3 m/s | 1 | 0 | 9.0 cm | 4.92 / 5.27 / 6.45 ms | Starts return at `236.1 m`, finishes cleanly at `5.5 m` |
| **E6b** | ESP 3-lap `8.0 m/s` raceline + lapping (`2,840` steps) | 4.0–8.0 / 2.5 m/s | 4 | 0 | 10.7 cm | 5.45 / 7.51 / 119.0 ms* | 4 full passes across 284 s; 1 yield step, 0 collisions |
| **E7a** | `my_map` 1 mm real LiDAR narrow track (`11.93 m`) | 1.2 / 0.9 m/s | 0 | 0 | 46.7 cm | 5.74 / 12.63 / 13.59 ms | Side lanes fail 3-disc gate → safe follow full lap |
| **E7b** | `new` 5 mm real LiDAR narrow track (3 laps, `738` steps) | 0.85 / 0.50 m/s | 0 | 0 | 10.8 cm | 4.58 / 8.41 / 18.98 ms | Probes wider segments (`472 pass`), retreats cleanly (`266 follow`) |

*Comparison note on E2a vs. E2b:* keeping every parameter identical and switching only the selector from native clearance-first (`E2a`) to ROS 2 `weighted-fast` (`w = (0.10, 0.05, 0.85)`, `c0 = 0.20 m`) cuts maneuver duration from `5.7 s` (`t = 0.3 → 6.0 s`) to `4.3 s` (`t = 0.3 → 4.6 s`) while reducing minimum 3-disc clearance from `28.7 cm` to `14.4 cm` — still safely above the `9 cm` rollout guard and `5 cm` physical envelope.

---

## Why does it run in ~5 ms instead of 185 ms?

The original V5.2-style pipeline solved multi-start spline optimizations and ran exact map-raster raycasts and three-disc pixel checks on every candidate every 100 ms (`588 ms` median on `my_map`, `186–205 ms` on ESP bends). Reaching ~5 ms without relaxing safety gates required five stacked changes:

1. **Offline millimetre clearance domains & `u_sites` arc-length table** (`millimetre_domain.py`, `reference_lookup.py`): Precomputes conservative Euclidean clearance rectangles with a ±2.5 cm inward envelope and stores spline parameters `u_sites` at 1 mm or 5 mm spacing, replacing repeated online arc-length inversions and per-pose raster raycasts with `O(1)` table lookups.
2. **Outside-in Hermite pruning + budgeted B-spline repair** (`mm_bspline_repair.py`): Generates five candidates (`C1–C5`, with `C3` always the pure `d = 0` reference centerline) directly via closed-form cubic Hermites, checks extreme lateral bounds from outside in to skip redundant inner boundary checks, and invokes a cooperative-budget quintic B-spline SLSQP repair only when a direct curve fails.
3. **5 mm three-disc wall lookup with exact raster fallback** (`footprint_validation.py`, `discs.py`): Precomputes a 5 mm conservative wall-clearance grid (`r_eff = 15.95 + 5.0 cm`) that rejects or clears poses in microseconds and falls back to exact pixel-square three-disc checking only near the boundary — cutting exact checks by **>93%** (`153,152 → 513` on `my_map`, `80,643 → 144` on `new`, reducing static 3-disc gate median time from `43.2 → 2.8 ms` and `21.1 → 1.45 ms`).
4. **Numba-compiled rollouts & dynamics** (`fast_rollout.py`, `fast_cost_v1.py`, `multi_car.py`): Moves the 2-second candidate rollout, Pure Pursuit lookahead intersection, bicycle dynamics integration, and `weighted-fast` feature evaluation into `@njit` kernels, plus disk-cached compilation (`~1.1 s → 0.03 s` cold reload in ROS 2).
5. **Startup warmup + CPython Gen-2 GC freeze** (`two_car_env.py::frozen_startup_gc`): Runs throwaway warmup steps to compile JIT kernels, collects ~83k Numba compiler cycles upfront, and calls `gc.freeze()` so CPython Gen-2 GC stops spending ~83 ms re-scanning ~210k static startup objects mid-lap.

**Hairpin return boundary (`E4` & `E6`):** At `8.0 m/s` raceline cruising on ESP, initiating a late overtaking maneuver inside the sharpest hairpin complex (`s = 184–202 m`, `|κ| = 1.40 /m`) previously left insufficient room for a smooth centerline return (`t = 171.89 s`, `s = 195.3 m`). Enforcing an explicit wait zone (`s = 170–202 m`) where new side passes hold in `follow` until `s > 202 m` eliminates the hazard while preserving 4 clean passes over 3 laps (`E6a/b`).

---

## ROS 2 Humble parity & runtime verification

The planning core (`f1tenth_overtaking_core`) and four-node ROS 2 Humble stack (`overtaking_ros2`) live in the companion vehicle repository [`weiks-solab/f1tenth`](https://github.com/weiks-solab/f1tenth) (synced to simulator commit `9b24294`, ROS 2 core `5a8a9f4`).

| Verification layer | Scope | Result |
|---|---|---|
| Core bit-level parity (simulator `9b24294` vs. ROS 2 `5a8a9f4`) | 480 rounds across 4 scenarios (`my_map`, `new`, `esp`) | **100% match** (`1e-7 m` tolerance); **125 / 125** multi-option cost rankings identical |
| ROS 2 core compute latency | 480 rounds, single-threaded | **p50 3.85–9.18 ms**, **P95 12.04–12.80 ms**, **0 / 480** > 100 ms |
| Numba disk cache preload | Container cold start (38 cache files) | **~1.1 s → 0.03 s** |
| 5-node container closed-loop tests (`my_map`) | Odom / fixed 0.6 m / fixed 0.45 m (120 ticks each) | **118 / 120**, **117 / 120**, **119 / 120** timely valid commands |
| 5-node container closed-loop tests (`new`) | Fixed 0.6 m / Odom (120 ticks each) | **118 / 120** fixed; **108 / 120** Odom (5 stale > 30 ms from 25 Hz publisher skew) |

Details of the ROS 2 state machine, transition guards, and `STOP` diagnostics are documented in [`docs/project/ros2_overtaking_state_machine.md`](docs/project/ros2_overtaking_state_machine.md).

---

## Quick start

### 1. Reproducible Docker environment (matches CI)

```bash
git clone --recurse-submodules https://github.com/Ihave2brush/f1tenth_benchmarks.git
cd f1tenth_benchmarks
docker build -t f1tenth-research:py39 .

# Run the full 1,052-test regression suite
docker run --rm --user "$(id -u):$(id -g)" \
  -e NUMBA_CACHE_DIR=/tmp/numba -e MPLCONFIGDIR=/tmp/mpl \
  -v "$(pwd):/workspace:ro" -w /workspace \
  f1tenth-research:py39 pytest -p no:cacheprovider
```

### 2. Local Python 3.9 virtualenv

```bash
git submodule update --init --recursive
python3.9 -m pip install -r requirements-ci.txt
python3.9 -m pip install --no-deps ./trajectory_planning_helpers
python3.9 -m pip install --no-deps -e .
python3.9 -m pip check
pytest -p no:cacheprovider
```

### 3. Run a complex overtaking scenario (`weighted-fast` with ROS 2 weights)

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

*Note: Offline domains (`domain.npz`) are gitignored; omitting `--domain-dir` builds a verified domain automatically into the output directory (one-time ~10 s on `my_map`, ~1 s on `new`, ~27 s on 5 mm `esp`) which can then be reused via `--domain-dir`.*

### 4. Inspect all six published Frenet maps locally

```bash
python -B -m f1tenth_benchmarks.research.core.geometry.viewer \
  --catalog maps/frenet/inspector_catalog.json --port 8765
```

---

## Repository structure & handoff guide

| Path | Purpose |
|---|---|
| [`f1tenth_benchmarks/research/core/`](f1tenth_benchmarks/research/core/) | Continuous multi-lap simulator, closed velocity profiles, 6-track Frenet geometry (`maps/frenet/`), tracker, and viewer |
| [`f1tenth_benchmarks/research/overtaking/`](f1tenth_benchmarks/research/overtaking/) | Offline clearance domains, Hermite + budgeted B-spline repair, 3-disc footprint gate, Phase 2 overtaking state machine, Numba rollout, and `weighted-fast` selector |
| [`f1tenth_benchmarks/research/collision/`](f1tenth_benchmarks/research/collision/) | Three-disc vehicle body geometry, pixel-square occupancy map, and synchronous multi-car simulator |
| [`docs/project/usage.md`](docs/project/usage.md) | Complete CLI commands for testing, Frenet generation, domains, and all two-car benchmarks |
| [`docs/project/interfaces.md`](docs/project/interfaces.md) | Coordinate conventions, candidate schemas, validation rules, and Phase 2 decision thresholds |
| [`docs/project/ros2_overtaking_state_machine.md`](docs/project/ros2_overtaking_state_machine.md) | ROS 2 state diagram (`CRUISE / FOLLOW / PASS / RETURN / STOP`), `weighted-fast` parameters, and topic diagnostics |
| [`docs/project/CHANGELOG.md`](docs/project/CHANGELOG.md) | Full chronological engineering log from initial continuous-lap setup through PR #26 and the E1–E7 benchmark suite |
| [`docs/project/reports/complex_benchmark_20261224.json`](docs/project/reports/complex_benchmark_20261224.json) | Machine-auditable E1–E7 benchmark metrics from engine `9b24294` |
| [`docs/`](docs/) | Static bilingual interactive replay served via GitHub Pages |

---

## Attribution & scope boundaries

- **Upstream simulator & baseline benchmarks:** Forked from [`BDEvan5/f1tenth_benchmarks`](https://github.com/BDEvan5/f1tenth_benchmarks) (Evans et al., 2024, Apache 2.0). Original classical, mapless, DRL, and local-map scripts remain intact under `f1tenth_benchmarks/run_scripts/`.
- **My contributions (this repo & `weiks-solab/f1tenth`):** Continuous multi-lap simulation and closed velocity profiles (PR #1–#3); 6-track Frenet geometry pipeline, inspector, and continuous localization (PR #6); 1 mm / 5 mm offline clearance domains, outside-in Hermite + budgeted B-spline repair, and 3-disc footprint gate (PR #7–#9); two-car Phase 1/2 overtaking state machine and 8 m/s raceline lapping (PR #18); real-time 10 Hz acceleration (`u_sites` offline lookup, 5 mm 3-disc grid, Numba rollout/dynamics, Gen-2 GC freeze, PR #26); and ROS 2 Humble deployment package + 480-round parity verification (`weiks-solab/f1tenth` PR #1–#2).
- **Teammate contributions (`tim8026796-coder`):** Initial V5.2 adaptive path baseline (PR #4–#5), centerline baseline audit (PR #10), and the `weighted-fast` cost selector, native option summary, and hysteresis interface (PR #23–#25).
- **Known limitations:** Three-disc validation checks discrete samples along analytic curves (`1 cm` static step, `50 ms` rollout step) rather than a continuous swept-volume proof; ESP's hairpin wait zone (`170–202 m`) is a map-specific safeguard rather than a curvature-derived general rule; physical track testing with live perception/SLAM on the F1TENTH car remains next-stage work.
- **Separate research branch:** [`research/lmpc`](https://github.com/Ihave2brush/f1tenth_benchmarks/tree/research/lmpc) is kept independently for Learning Model Predictive Control experiments.

National Taiwan University, Department of Mechanical Engineering — Intelligent Vehicles (F1TENTH), Fall 2026.

<details>
<summary>Upstream citation &amp; license (Apache 2.0)</summary>

Licensed under [Apache 2.0](LICENSE.md). When referencing the upstream F1TENTH benchmark framework, please cite:

```bibtex
@article{evans2024unifying,
  title={Unifying F1TENTH Autonomous Racing: Survey, Methods and Benchmarks},
  author={Benjamin David Evans and Raphael Trumpp and Marco Caccamo and Felix Jahncke and Johannes Betz and Hendrik Willem Jordaan and Herman Arnold Engelbrecht},
  journal={arXiv preprint arXiv:2402.18558},
  year={2024}
}
```

</details>

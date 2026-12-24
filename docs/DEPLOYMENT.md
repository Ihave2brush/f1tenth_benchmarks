# Deployment, Reproduction & Testing Guide / 部署與執行指南

[English README](../README.md) · [繁體中文 README](../README.zh-TW.md) · [Interactive demo](https://ihave2brush.github.io/f1tenth_benchmarks/) · [Detailed CLI usage](project/usage.md)

This guide covers everything needed to build the reproducible Docker environment, run the full 1,052-test regression suite, reproduce any two-car overtaking benchmark, inspect the six published Frenet tracks, and hand off to the ROS 2 Humble vehicle repository ([`weiks-solab/f1tenth`](https://github.com/weiks-solab/f1tenth)).

---

## 1. Reproducible Docker Environment (Matches CI)

The root [`Dockerfile`](../Dockerfile) matches `.github/workflows/ci.yml` (`Python 3.9-slim-bookworm`, `requirements-ci.txt`, non-editable `trajectory_planning_helpers`, editable `f1tenth_benchmarks`).

```bash
git clone --recurse-submodules https://github.com/Ihave2brush/f1tenth_benchmarks.git
cd f1tenth_benchmarks

# Build the CI-matched research image
docker build -t f1tenth-research:py39 .

# Run the full 1,052-test regression suite (read-only mount, current user UID/GID)
bash tests/run_research_tests.sh
```

Or invoke `pytest` directly inside the container:

```bash
docker run --rm --user "$(id -u):$(id -g)" \
  -e NUMBA_CACHE_DIR=/tmp/numba -e MPLCONFIGDIR=/tmp/mpl \
  -v "$(pwd):/workspace:ro" -w /workspace \
  f1tenth-research:py39 pytest -p no:cacheprovider
```

---

## 2. Local Python 3.9 Virtualenv (Optional)

```bash
git submodule update --init --recursive
python3.9 -m pip install -r requirements-ci.txt
python3.9 -m pip install --no-deps ./trajectory_planning_helpers
python3.9 -m pip install --no-deps -e .
python3.9 -m pip check
pytest -p no:cacheprovider
```

*Install `trajectory_planning_helpers` non-editably (`--no-deps ./trajectory_planning_helpers`) to avoid namespace conflicts with modern pip/setuptools.*

---

## 3. Reproducing Overtaking Benchmarks

Offline clearance domains (`domain.npz`) are excluded from Git because of size. Omitting `--domain-dir` builds and validates the required domain automatically into the new output directory (one-time ~1 s on `new`, ~10 s on `my_map`, ~27 s on 5 mm `esp`), which can then be reused on subsequent runs via `--domain-dir <output>/domain`.

### ESP Fast Sweeping Bend (`E2b`, ROS 2 `weighted-fast` weights)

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

### ESP Sharpest Hairpin Hold & 8.0 m/s Raceline Exit (`E4a`)

```bash
python -B -m f1tenth_benchmarks.research.run_two_car_candidates \
  --phase 2 --map esp --original-esp-control --rolling-start \
  --curve-speed-control --measured-bend-caps \
  --ego-start-s 172.0 --gap 1.8 --ego-speed 4.0 --lead-speed 2.5 \
  --path-lookahead-m 4.1 --seconds 22 --warmup-steps 3 \
  --raceline-path Data/racelines/mu60_closed/esp_raceline.csv --raceline-speed 8.0 \
  --cost-selector weighted-fast \
  --cost-weight-length 0.10 --cost-weight-risk 0.05 --cost-weight-progress 0.85 \
  --cost-scale-length-m 3.0 --cost-scale-risk-m 0.20 --cost-scale-progress-m 1.0 \
  --cost-clearance-ref-m 0.20 --cost-switch-margin 0.0 \
  --output Data/research/overtaking/esp_hairpin_exit_demo
```

### ESP 3-Lap 8.0 m/s Raceline + Lapping (`E6a` / `E6b`)

```bash
python -B -m f1tenth_benchmarks.research.run_two_car_candidates \
  --phase 2 --map esp --original-esp-control --curve-speed-control --measured-bend-caps \
  --laps 3 --seconds 320 --ego-start-s 0 --gap 1.5 \
  --ego-speed 4.0 --lead-speed 2.5 --path-lookahead-m 4.1 --warmup-steps 3 \
  --raceline-path Data/racelines/mu60_closed/esp_raceline.csv --raceline-speed 8.0 \
  --output Data/research/overtaking/esp_3lap_demo
```

### Narrow Real LiDAR Tracks (`my_map` 1 mm / `new` 5 mm)

```bash
python -B -m f1tenth_benchmarks.research.run_two_car_candidates \
  --phase 2 --map my_map --laps 1 --seconds 20 \
  --ego-speed 1.2 --lead-speed 0.9 --gap 2.0 --warmup-steps 3 \
  --output Data/research/overtaking/my_map_follow_demo
```

Full parameter reference for all 16 benchmark scenarios is recorded in [`docs/project/reports/complex_benchmark_20261224.json`](project/reports/complex_benchmark_20261224.json) and [`docs/project/usage.md`](project/usage.md).

---

## 4. Local Six-Track Frenet Map Inspector

```bash
python -B -m f1tenth_benchmarks.research.core.geometry.viewer \
  --catalog maps/frenet/inspector_catalog.json --port 8765
```

Open `http://127.0.0.1:8765` locally to query Cartesian ↔ Frenet coordinates, section ranges, and candidate projections across `esp`, `aut`, `gbr`, `mco`, `CornerHall`, and `my_map`.

---

## 5. ROS 2 Humble Vehicle Deployment

The 5-node ROS 2 Humble deployment stack (4 nodes in `overtaking_ros2` + modified `pure_pursuit` in `car_control`, backed by `f1tenth_overtaking_core`) is maintained in [`weiks-solab/f1tenth`](https://github.com/weiks-solab/f1tenth) (core `5a8a9f4`, synced to simulator `9b24294`).

- State machine transitions, `weighted-fast` defaults, and `STOP` diagnostics: [`docs/project/ros2_overtaking_state_machine.md`](project/ros2_overtaking_state_machine.md)
- Live topic checks on the vehicle or container:

```bash
ros2 topic echo /overtaking/target_path --field reason
ros2 topic echo /overtaking/drive --field drive.speed
```

---

## 6. Upstream Benchmarks & License

Original classical, mapless, DRL, and local-map benchmark scripts from [`BDEvan5/f1tenth_benchmarks`](https://github.com/BDEvan5/f1tenth_benchmarks) remain under `f1tenth_benchmarks/run_scripts/` (full dependencies in `requirements.txt`, Apache 2.0 [LICENSE.md](../LICENSE.md)).

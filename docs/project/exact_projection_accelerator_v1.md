# Exact Frenet Projection Accelerator V1

Read-only optional geometry view for the existing exact Tracker and Runtime
Cost Core. This is the original research backend, not Geometry Preparation V2.

## API

```python
from f1tenth_benchmarks.research.overtaking.exact_projection_accelerator_v1 import (
    ExactGeometryView, prepare_exact_projection)
view = ExactGeometryView(geometry, revision=verified_revision, capacity=2048)
projection = prepare_exact_projection(record, context, view=view,
                                      geometry_revision=verified_revision)
result = evaluate_runtime_cost_core(record, context, length_cache=lengths,
                                    projection_bundle=projection)
```

The caller owns a verified, immutable geometry and explicit revision. Replace the
view whenever that revision changes. Replacement geometry/curve/raster and wrong
revision are rejected; this is not a hash audit of arbitrary in-place mutations.
Private array copies are read-only. Each cache is bounded; use `cache_stats()`
for hit/miss/eviction/entries and `clear()` for query-cache cold replay.

Projection definitions are unchanged: full native candidate competition,
polynomial roots, exact curve/quadrature, source anchors, native Tracker,
heading/motion/boundary gates, ambiguity, lap seam, short reverse. Acceleration
uses exact-key geometry memoization and a Numba grid-ray traversal with the same
cell order, corner tolerance and status rules. No approximate LUT/inverse.
Ego trackers remain private; lead sharing follows the existing source/group
bundle contract. Tracker state/progress is never cached across options.

## Dependencies and scope

Stacks on Runtime #17, transitively Offline Frenet #16, Cost #11 and Diagnostics
#12, plus existing native Geometry and requirements-ci.txt. Tests use the shipped
runtime_cost_test_support_v1, not unpublished Producer/Model experiment tools.
No Geometry V2, Shadow Worker, ROS, weights, ranking, Selector or safety changes.
`inspection_only=true`, `planning_allowed=false`, `formal_comparison_qualified=false`.
A valid projection or matching value cache is not producer authentication or
permission to drive. Geometry length remains precomputed/reference-aware.

## Python 3.9 portable validation

From a checkout with requirements-ci.txt installed:

```bash
python -m pytest tests/research/test_exact_projection_accelerator_v1.py tests/research/test_realtime_cost_core_v1.py tests/research/test_realtime_cost_inputs_v1.py tests/research/test_offline_rollout_frenet_v1.py -q
python tools/benchmark_exact_projection_v1.py --output NEW_synthetic_benchmark --options 5 --groups 2 --samples 11 --repeats 10 --warmup 1
```

The four-file pytest command above covers 144 tests (37 accelerator-specific);
the full nine-file integration run covered 375.
Tests/benchmark need the tests checkout and pytest; no .git, saved artifacts,
network requests or fixed machine paths. The default benchmark is synthetic
straight-road pose/clearance math, not a generated five-candidate simulation.
C3 remains reference-only. Synthetic native flags/clearances are explicit input
labels and do not claim a real safety gate was executed.

Optional saved ESP replay (archives not bundled):

```bash
python tools/benchmark_exact_projection_v1.py --output NEW_ESP_benchmark --archive-root PATH_TO_esp_cases_001 --geometry-dir maps/frenet/esp/geometry --map-yaml maps/esp.yaml --repeats 10 --warmup 1
```

Requires Smoke/Follow/Slow/Close diagnostics, frames, group_audit, summary and
saved frenet_projection JSON. Reads original geometry/length/policy data, checks
source joins and parity, hashes inputs outside measured loops, never generates
candidates or re-executes native rollout. Outputs use exclusive creation.

## Timing interpretation

Report source/geometry setup, view construction and first ray including JIT or
compiled-cache loading separately. Query-cold clears memo tables, not JIT/OS
cache. Warm identical input is a cache upper bound. Sequential replay clears at
case boundaries and preserves adjacent source reuse; it replays a small saved
set repeatedly, not independently generated new trajectories.

Measurements separate native projection, accelerated projection, cold/warm and
projection + adapter + all three costs. Precomputed length, generation, native
rollout, IO and ROS are excluded from those measured functions. Allocation pass
is separate. Report options/groups/samples, horizons, repeat counts and quantiles.
No fixed millisecond assertion in CI; desktop/VM timings are not Jetson, WCET or
complete 10 Hz proof. Full fresh ESP cost previously exceeded 100 ms.

## Current integration base (2026-11-30)

The prerequisite Diagnostics #12 now includes master 5c8c249 and its ESP/my_map/new
CLI compatibility repair. Offline Frenet #16 and Runtime #17 were synchronized
using normal merges; this branch starts from updated #17 (0b783fad).
The accelerator increment contains only this documentation, the accelerator,
portable tests and benchmark. No native control/CLI files are changed relative
to #17. Dependencies remain unmerged, so review this as a stacked Draft.

Portable regression and explicit saved ESP replay must pass on this updated base.
Results and reproducibility instructions are recorded in the PR description.

Updated-base validation (Python 3.9.25, Linux x86_64 VM): 361 targeted tests
passed; the four-file test command also passed 144 tests in a source tree with
no .git. Explicit saved ESP replay verified 7 records / 40 options against the
original Offline Frenet and Runtime costs at 1e-9 tolerance. No source files
changed. Timing is exploratory, not a CI threshold or a control-cycle guarantee.

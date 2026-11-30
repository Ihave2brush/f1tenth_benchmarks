# Geometry Preparation V2 — archive core (contract revision 1)

This opt-in, inspection-only fixed-map archive reuses the research V2
serializer. It retains native `ReferenceCurve`, `TrackGeometry`, raster rays,
FrenetTracker and exact query methods. It does not ship the research compiled
arc integral, prepared candidate-search adapter, Geometry worker, or a new cost
formula. No control code consumes its results.

## Scope and dependencies

Python 3.9; NumPy, SciPy, PyYAML, Pillow; pytest for tests. The repository
requirements also provide the dependencies of inherited native simulation and
benchmark tools. Initialize repository submodules for native simulation:

```bash
python3.9 -m venv .venv
source .venv/bin/activate
git submodule update --init --recursive
python -m pip install -r requirements-ci.txt
python -m pip install --no-deps ./trajectory_planning_helpers
python -m pip install --no-deps -e .
python -m pip check
python -m pytest -q tests/research/test_prepared_geometry_v2.py
```

Core imports only existing native geometry and `TrackData`. There is no runtime
Cost, Diagnostics, Model or Producer Evidence dependency. This PR is Git-stacked
on #21, transitively #20/#19/#17/#16/#11/#12. Benchmark-only native A/B mode uses
those inherited tools. Review the five-file increment separately from the
inherited PR diff. No existing PR branch or native control module is changed.

## API and archive contract

- `prepare_geometry(source_directory, map_yaml, output,
  expected_source_manifest_sha256=...) -> (receipt, audited_track)`
- `load_prepared_geometry(directory, expected_archive_pin=...,
  expected_geometry_id=..., expected_source_pin=..., expected_map_id=...,
  expected_code_pin=..., source_directory=..., map_yaml=...) -> (geometry, info)`
- `save_synthetic_geometry(...)` is explicitly test-only; loading it requires
  `allow_synthetic=True`. Never use its classification as real-track evidence.

All output creation is exclusive. `manifest.json` pins an `arrays.npz` written
without pickled objects. Schema is `prepared_geometry_v2`, version 2, contract
revision 1, backend `native_reference_curve_gauss16_brentq`. Earlier research
archives without this contract must be rebuilt into a new directory.

Manifest contains map/frame/geometry identity, source manifest and artifact/map
hashes, all native geometry-package Python files plus `track_data.py` and this
core file as the explicit code/helper scope, NumPy/SciPy versions, numeric array
shape/dtype specifications, spline/arc metadata, flags, and NPZ SHA256.
These finite code/source content pins do **not** authenticate history, establish
model behavior equivalence, or qualify a candidate for formal cost comparison.

The caller must supply separately reviewed expected pins, including the archive
manifest pin. Reading pins from an untrusted archive and accepting them does not
establish trust. Keep the build receipt/configuration under review. Never change
an expected pin merely to suppress a validation error.

Native source artifacts and the matching map YAML/image are required at load.
Their bytes are rechecked; the archive is not an autonomous map replacement.
A changed map, geometry manifest/revision, helper file, or NumPy/SciPy version
invalidates the archive. Missing/corrupt/stale/cross-map archives raise errors;
there is no silent fallback. No long-lived dynamic-result cache is introduced.

Loader checks fields, finite values, independent dtype/shape/domain constraints,
spline versus the source JSON, and native-recomputed arc/span/corridor values.
It reconstructs native objects and retains validated immutable array backing.
Native reconstruction is deliberately retained at startup. The optimization is
avoiding the full repeated CSV and boundary sample audit, not eliminating every
startup computation. Native loader queries remain unchanged; do not expect the
original research compiled adapter's query speedup from this core alone.

## Build and load

Run from the repository root. Choose a **new** output directory. Replace the
receipt values below with those returned by the reviewed build.

```bash
python -c "import hashlib;print(hashlib.sha256(open('maps/frenet/new/geometry/manifest.json','rb').read()).hexdigest())"
python tools/prepare_geometry_v2.py build \
  --geometry-dir maps/frenet/new/geometry --map-yaml maps/new.yaml \
  --archive /tmp/new-geometry-archive-001 --source-pin SOURCE_MANIFEST_SHA256
python tools/prepare_geometry_v2.py load \
  --geometry-dir maps/frenet/new/geometry --map-yaml maps/new.yaml \
  --archive /tmp/new-geometry-archive-001 --source-pin SOURCE_MANIFEST_SHA256 \
  --archive-pin ARCHIVE_MANIFEST_SHA256 --geometry-id GEOMETRY_ID \
  --map-id new --code-pin CODE_PIN
```

For ESP substitute `esp` consistently. Do not reuse an ESP archive for `new`
or `my_map`. No commands require a fixed workspace path or Git runtime access.

## Portable benchmark and optional native simulation

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python tools/benchmark_prepared_geometry_v2.py \
  --output /tmp/geometry-benchmark-001 --maps new --repeats 3
# Explicitly opt in to short fresh native simulation plus same-Plan A/B:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python tools/benchmark_prepared_geometry_v2.py \
  --output /tmp/geometry-native-001 --maps new --repeats 3 --steps 4
```

For ESP add `--maps esp new`. Optional `--esp-domain PATH` must identify the
matching existing native 1 mm, 0.185 m road-margin domain; absent that argument,
the native domain builder is used (potentially slow). This road margin does not
replace a measured signed pair clearance. `--saved-esp-root PATH` optionally
reads the explicitly provided smoke/follow/slow/close source archive; no archive
is bundled, inferred, downloaded or fabricated.

The native experiment uses an experimental **child-local startup factory** to
load the archive into the unchanged #21 workers. It overrides no native Planner,
Selector, PP, Dynamics or Collision behavior. This is a private-API validation
probe, not a new public Pipeline loader API. The Planner continues to load its
normal audited `TrackData`; cost-only geometry must not replace its controller
track data. A future opt-in Pipeline API should be reviewed separately.

Outputs include exclusive archive/receipt, summary, individual frames, reports,
sidecars, physical states, worker events, cost rows and validation reports.
Fresh native generation is followed by identical-Plan disabled/native/prepared
runs. The tool rejects changed control/physics/sidecars and validates emitted
costs against the unchanged core within 1e-9. Different arrival/drop timing is
expected; missing rows are not filled with zeros or treated as matches.

Startup/query measurements report N, median/P95/P99/max and separately observed
Python allocation. Native/Prepared pipeline summaries report worker initialization,
plan length preparation, projection, per-stream compute, queue delay, source age,
latest eligible online rate, drain, stale, overrun, queue replacement and RSS.
Full-event compute is **not** end-to-end full-cost latency; use consumer/source
age. Only latest-eligible results received during the control loop count toward
online rates; historical enrichments/drain do not. Per-component rates cannot
be summed. Small N, VM contention and JIT ordering limit performance conclusions.

## Three lifetimes

| Lifetime | Prepared once / cache key | Must update / reject |
|---|---|---|
| Fixed map | Curve, arc nodes, spans/extrema, corridor/raster; archive + source + map + code/library pins | Any pin/revision mismatch requires rebuild/revalidation |
| New Plan | Candidate spline and exact lengths; full source-bound Plan identity | New Plan cannot inherit previous lengths; unavailable stays null |
| New rollout | Ego/lead poses, anchors, groups/grids, signed clearance | Reproject new poses; integrate actual samples; partial/unknown unchanged |

The archive stores no tracker, source anchor, candidate spline, length cache,
rollout, risk, progress or vehicle state. Group lead sharing still requires the
existing exact group/grid/source identity checks. Different options keep private
trackers. C3 reference geometry remains separate from modeled ego rollout.

This is not a 10 Hz guarantee, ROS 2 node, Jetson benchmark, control integration,
production supervisor, ranking policy, or cost selector. All flags remain
`inspection_only=true`, `planning_allowed=false`,
`formal_comparison_qualified=false`.

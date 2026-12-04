# Lightweight Native Fast Cost V1

PR B depends on Native Option Summary V1 (PR #23) and its master base
`5c8c2495c4fb45d9e24500029236d0c4b51f88f3`. It has no dependency on #16–#22,
exact projection, Geometry Archive, Simulator instances, ROS 2 or Workers.

## Three separate features

- Fast Length [m]: reuse the source-local native PP scalar `sum(sqrt(l2s))`;
  the pure data API also accepts existing PP l2s or candidate XY. With no PP,
  retain the original coarse curvature-grid trapezoid proxy. No XY regeneration,
  PP creation, Gauss quadrature or exact inverse is performed.
- Fast Risk [m]: `max(0, clearance_ref_m - native_min_signed_clearance_m)`.
  Examples use the explicit research reference 0.20 m; it is not a configured
  pair safety threshold and not exposure integral [m^2 s].
- Fast Progress [m]: `-native_relative_s_progress_m`, the native endpoint proxy,
  not exact Frenet progress or its time integral [m s].

There are no weights, total score, sorting, best candidate or control output.
Every output keeps inspection_only=true, planning_allowed=false,
formal_comparison_qualified=false, total_cost=null. Raw diagnostic components
may be present for unsafe/partial/reference options without being comparable.
A zero component is never a safety approval, including wall-risk exclusions.

## Guarded Summary integration

Initialize track and matching native MillimetreDomain once; reuse it. Missing
matching data may be built/saved once by master's existing API as documented in
Native Option Summary. Fast does not build a domain or a second archive.

```python
from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import NativeOptionSummaryV1
from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv
from f1tenth_benchmarks.research.overtaking.fast_cost_v1 import FastDomainContext
from f1tenth_benchmarks.research.overtaking.fast_cost_summary_adapter_v1 import evaluate_native_summary_fast_costs

observer = NativeOptionSummaryV1('unique-run-id')
env = TwoCarOvertakingEnv(track, domain, phase=2, option_summary=observer)
frame = env.reset()
ctx = FastDomainContext.from_domain(
    domain, geometry_id=track.geometry.geometry_id,
    geometry_revision=track.provenance['manifest_sha256'])
ego = frame['ego_state']
expected = dict(
    run_id=observer.run_id, map_id=track.manifest['map_id'],
    geometry_id=track.geometry.geometry_id,
    geometry_revision=track.provenance['manifest_sha256'],
    frame_id=track.manifest['frame_id'], source_control_step=ego['control_step'],
    source_sim_time_s=ego['sim_time_s'], source_pose=list(ego['pose']))
transition, frame = env.step()  # native control, unchanged
snapshot = env.option_summary.snapshot()  # guarded, not recorder.snapshot()
result = evaluate_native_summary_fast_costs(
    snapshot, transition['plan'], transition['costs']['options'],
    expected_source=expected, domain=ctx, clearance_ref_m=0.20)
```

Capture expected source from the actual pre-step frame and track, not from the
summary being checked. Reuse ctx while geometry/domain revision is unchanged;
replace it when revision changes. Context arrays are read-only. Loading domain
files and verifying their geometry/margin/source fingerprint is startup work;
FastDomainContext alone is not an independent artifact-authentication system.

Adapter checks Guard availability/validity, independent source fields,
candidate-speed and native status/value pairing, actual group/grid namespace,
Plan-at-evaluation, checked coverage and PP source-local identity. Failed or
malformed whole summaries yield errors with no batches/results/comparison sets.
An old raw recorder snapshot lacking guard delivery fields is rejected; there
is no silent legacy promotion. A nonzero lifetime observer failure counter does
not invalidate a healthy recovered source.

Root identity is request-local metadata, not a signature or content/historical
binding. A copied/forged dictionary cannot be authenticated by these checks.
The model/safety producer remains responsible for native gate results.

Each candidate-speed evaluation remains distinct. Global native option_index is
preserved even after group batching. PP length is cached per candidate per batch;
different speeds keep independent risk/progress. Equal T from separate actual
prediction calls does not imply a common group. Different sources/grids/horizons
are not pooled. Comparison sets preserve native order; they are not rankings.

C3 stays reference-only; its length describes reference geometry, not modeled
vehicle driving distance. Raceline before Plan keeps candidate_id=null and
Plan=null. Without a native candidate path contract its Fast Length can remain
unavailable even when the raw Summary has a reference PP scalar. No Plan or
candidate evidence is invented to fill that gap.

Full research comparison requires native safe, non-reference, complete and
compatible time coverage, valid source/group data and all three features.
Length is still a geometry descriptor: common Cartesian task endpoints are not
proven. Unknown, rejected, unsafe or partial results are not eligible. Missing
values remain null, not zero; first_rejection_s never substitutes for checked end.

## Pure data API and extension metadata

`evaluate_fast_cost_features(batch, clearance_ref_m=..., domain=ctx)` is the
lower-level pure Python/NumPy data API. Batch has source/native_source/plan/options
and optional tracking_geometry by candidate ID. This API can be used for legacy
numerical replay, but does not prove Guard capture or historical qualification;
use the guarded adapter for native comparison sets.

Core imports NumPy and SciPy only. Domain preparation accepts a data protocol
(metadata/length/arrays), not a Simulator object. The production modules do not
import native Env, Selector, PP, Diagnostics, ROS or a Worker. Future ROS adapters
can supply equivalent typed data without rewriting the formulas; no ROS node or
vehicle interface is implemented here. Freshness/TF validation must be explicit
in that future adapter. Omitted freshness policy is not verified real-time age.

`feature_schema_version=1`, `available_features`, `feature_method` and empty
`optional_features` are retained. Current names are fast_length, fast_risk and
fast_progress; existing scalar output keys and units remain unchanged. Missing
features are removed from available_features. Centerline return, smoothness and
hysteresis are not computed or filled with zeros. Future additions require their
own versioned method/units, not a framework or hidden weights.

## Portable tests

From this A+B checkout with Python 3.9:

```bash
python3.9 -m venv .venv
source .venv/bin/activate
python -m pip install numpy==1.22.0 scipy==1.11.1 pytest==8.3.5
python -m pytest -q tests/research/test_fast_cost_v1.py tests/research/test_fast_cost_summary_adapter_v1.py
```

Expected: 100 passed (Core 40, Adapter 60). Include A's test file for 140 total.
No domain, .git or Simulator runtime is required for these synthetic tests. A
fresh subprocess explicitly blocks native/Simulator imports of the Core/Adapter.
Optional native tests are not collected unless enabled below; not reported as
executed or skipped in the portable count.

## Optional native Summary + Fast acceptance

Reuses A's native acceptance fixture, not a private research harness:

```bash
git submodule update --init --recursive
python -m pip install -r requirements-ci.txt
python -m pip install --no-deps ./trajectory_planning_helpers
export NATIVE_SUMMARY_DOMAIN_ESP="$PWD/domains/esp"
export NATIVE_SUMMARY_DOMAIN_NEW="$PWD/domains/new"
export FAST_COST_REPORT_DIR="$PWD/fast_cost_acceptance_001"
export NATIVE_SUMMARY_STEPS=6
FAST_COST_RUN_NATIVE=1 NATIVE_SUMMARY_RUN_NATIVE=1 python -m pytest -q -s tests/research/test_fast_cost_summary_adapter_v1.py -k fast_native
```

Expected: 2 passed, 60 deselected. Use a new result directory. Existing matching
ESP 1 mm/new 5 mm domains are required; missing data fails, never silently rebuilds.
The A documentation gives the official one-time domain build/save command.

A test-only native Env subclass evaluates pure data after the original step.
A's fixed-Plan assertions still verify native selection/actions/physics across
baseline, Summary+Fast and observer-fault modes. Two additional fresh Plan + cost
steps per map are paired with a disabled replay using those exact Plans. No shipped Env or Selector is
modified by B. This is synchronous inspection in tests, not a production shadow
worker or control feature. No extra native rollout is executed for a cost.

Output: per-map fast_native.json plus summary_proof/*.json, actual components,
source/evaluation/group identity, eligibility, startup and runtime measurements.
Files are written only after measured calls, outside the control/cost path.
Timers for adapter/core/formulas are nested and overlap; do not add them. Risk
validation calls are separated from per-option calls. Length timings include
explicit method/rejection labels. Memory high-water includes simulator and test
collection. VM timing is not a 10 Hz guarantee or ROS 2/Jetson validation.

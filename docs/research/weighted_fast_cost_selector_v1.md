# Weighted Fast Cost Selector V1 (simulation only)

This opt-in experimental selector ranks **one current, completed native side pool**.
It changes simulated candidate preference; it is not authorized for a real vehicle.
Default `native` selection and all native hard safety gates remain in force.
It depends on Native Option Summary / Fast Cost (#23/#24), not the old exact-cost chain.

## Setup and tests

Use Python 3.9. From the repository root:

```bash
python3.9 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-ci.txt
# Follow the repository's pinned trajectory_planning_helpers installation.
git submodule update --init --recursive
python -m pip install ./trajectory_planning_helpers
python -m pytest -q tests/research/test_native_option_summary_v1.py tests/research/test_fast_cost_v1.py tests/research/test_fast_cost_summary_adapter_v1.py tests/research/test_fast_cost_selector_v1.py tests/research/test_weighted_cost_runner_v1.py
```

The submodule location and revision are pinned by this repository. Optional
native acceptance needs matching, previously built MillimetreDomain archives;
normal portable unit tests require no private archive or Git history.

With matching archives, explicitly opt into real native fixed-source tests:

```bash
WEIGHTED_RUN_NATIVE=1 WEIGHTED_DOMAIN_ESP="$ESP_DOMAIN" WEIGHTED_DOMAIN_NEW="$NEW_DOMAIN" \
  python -m pytest -q tests/research/test_weighted_cost_runner_v1.py -k actual_native
```

This adds two native tests; it does not silently skip missing archives. The pinned
trajectory_planning_helpers revision is `3d0cd945e4a61477289fa6d251a3ce736b03ea97`.

## Python API

```python
from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import WeightedFastCostPolicyV1
policy = WeightedFastCostPolicyV1((.10, .75, .15), (3.0, .20, 1.0), .20)
# Existing track and matching domain; construction validates geometry/margins.
env = TwoCarOvertakingEnv(track, domain, phase=2, cost_policy=policy)
frame = env.reset()
transition, frame = env.step()
selection = env.last_cost_selection
```

`select_weighted_fast_cost_v1(pool, feature_rows, policy, native_pool_choice,
source=..., pool_id=...)` is the pure data API. Native integration uses
`evaluate_completed_pool_v1` and the existing #24 Fast Adapter, with no extra PP,
rollout, collision evaluation, candidate generation or geometry construction.

`J = wL * L/Lscale + wR * R/Rscale + wP * P/Pscale`.
The unchanged Fast proxies L, R, P each have units m; the normalized total is
dimensionless. P may be negative. R is minimum-clearance shortfall, **not** a
risk time integral. Weights must be finite nonnegative real numbers in [0,1]
summing to one (absolute tolerance 1e-9); scales must be positive finite real
numbers. Booleans are rejected. All settings are explicit, experimental, and
not optimized weights. No batch min/max normalization is used.

## Native CLI

```bash
python -m f1tenth_benchmarks.research.run_two_car_candidates \
  --output results/weighted-new-001 --map new --domain-dir "$NEW_DOMAIN" \
  --phase 2 --seconds 6 --rolling-start --ego-speed 1.2 --lead-speed .75 --gap 1.2 \
  --cost-selector weighted-fast \
  --cost-weight-length .10 --cost-weight-risk .75 --cost-weight-progress .15 \
  --cost-scale-length-m 3 --cost-scale-risk-m .20 --cost-scale-progress-m 1 \
  --cost-clearance-ref-m .20
```

Use a **new** output directory. For ESP use `--map esp`, the matching ESP domain,
and `--original-esp-control`. The native runner can build a missing domain once
and save it; prebuild/load one for repeatable performance comparisons. `new`
requires its native 5 mm domain; ESP uses its 1 mm domain. Do not mix maps or
geometry revisions. Without `--cost-selector weighted-fast`, omit all cost
settings to use original native selection. Weighted Phase 1 is rejected.
A progress experiment may explicitly use weights `.10 .05 .85`; this is an
experimental hypothesis, not a recommendation for deployment.

## Source, pool and fallback contract

The Guard issues immutable, issuer-owned evaluation tokens at native option
completion. `begin_pool/end_pool` delimit actual `best_side()` calls independently
of prediction group. `completed_pool_view(tokens, expected_source)` rejects old,
foreign/copied/duplicate tokens, omitted finished pool tokens, reset/source/pool mismatch and unfinished options.
Pool completion does **not** mean the entire source is complete. Global native
option indices include any earlier raceline evaluation. The whole-source Adapter
still validates the current guarded view; ranking uses only current pool IDs.

Native static/footprint, lane room, pair/wall, coverage, confirm-pass, speed and
state-machine requirements remain unchanged. The weighted choice uses all native
safe options in this pool, **without** first limiting them to the 15 mm native
clearance preference band. Unknown, partial, reference-only or inconsistent safe
rows invalidate the comparison and fall back to the current native pool choice.
Unsafe rows never receive a ranking. No safe options returns to native follow /
yield logic. Failures in observer, Adapter or scoring are isolated to native
fallback; native simulation errors are not swallowed.

Ties within policy tolerance prefer the native choice if it belongs to the minimum
set, otherwise original evaluation order. No random tie-breaking. The original
pending-side, follow, return, pace, yield and raceline state machine remains in
control of the final simulated command. A pool recommendation can be overridden.

## Outputs and timing

Native `frames.json`, `report.json` control fields retain their meanings. Weighted
runs add `cost_selection.json`, `cost_selection.csv` and `cost_timing.json` **after
the loop**. CSV missing values are blank; JSON missing values are null, never zero.
Each ranked row records raw, normalized, weighted components, policy and pool rank.
Each source records native pool choice, weighted recommendation, pool return,
executed candidate/speed/mode, outer override, invoked/fallback and reasons.
No side pool is explicitly recorded as not invoked, not a successful cost choice.
The native pool choice is a local counterfactual, not another closed-loop run.

Timing spans overlap: do not add Selector, rollout and cost totals. N / P50 / P95 /
P99 / max are included; uninvoked spans are unavailable, not invented zero timings.
Post-loop serialization and file writes are reported separately. Geometry/domain
initialization and native generator wall-clock budget can dominate end-to-end time.

#24 feature rows keep `inspection_only=true`, `planning_allowed=false`,
`formal_comparison_qualified=false` and no total score. New weighted result schemas
explicitly allow **experimental simulated side-pool selection** and keep
`real_vehicle_authorized=false`. There is no production/ROS 2/Jetson/real-car or
10 Hz validation, no additional Hysteresis cost and no change to cost formulas.


## Same-side hysteresis (local review fix)

`WeightedFastCostPolicyV1.switch_margin` defaults to `0.0` and is a finite,
nonnegative dimensionless normalized-score margin (bool is invalid), independent
of `tie_tolerance`. Runner: `--cost-switch-margin 0.02`; native mode rejects cost
settings. The default adds no positive switching budget, but exact ties retain
the incumbent: a switch requires the strict inequality
`J_new < J_previous_current_step - switch_margin`. Raw epsilon-argmin ranking
and the three original Fast Cost formulas are unchanged.

Only a successful physical Env step can arm history via
`record_cost_execution`. A recommendation or pending-side result cannot do so.
The next call consumes that history; it must be in pass mode, have a consecutive
source step and increasing simulation time in the same run/map/geometry/frame.
Reset, leaving pass, fallback, source conflicts, missing/unsafe/incomplete
incumbents and control fallback prevent retention. The current same-side pool
still passes native checks, Guard tokens, whole-source Adapter geometry/PP
checks, group/grid/coverage checks and fresh scoring before hysteresis.

IDs C1/C2 and C4/C5 name regenerated side/slot semantics, not immutable curves.
Only that slot preference crosses steps; no old Plan, PP, geometry, group,
speed or score is reused. The actual current Plan and current speed evaluation
are used. Different speeds can yield different current costs. Standalone Selector
callers must explicitly acknowledge a completed execution; merely calling the
Selector does not create execution history. No extra PP, rollout or collision
check is added.

JSON distinguishes `raw_cost_winner`, `final_cost_recommendation`,
`pool_returned_option`, and `executed_candidate_id`. `hysteresis_held` describes
a pool recommendation; only `hysteresis_executed` confirms that it survived the
outer state machine. CSV includes the same fields (identity objects flattened
to candidate IDs), current incumbent/challenger costs, improvement, margin and
reason; absent values remain null/blank. Whole-source `total_cost` remains null.

Candidate and successful raceline steps share final timing: seconds from Env
step entry to selection-ready before source finalization/physics, and to
post-physics observation (`full_step_s`). These are not cost-only measurements.
No per-step serialization or IO is introduced.

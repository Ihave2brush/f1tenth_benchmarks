# Live Cost Shadow V1 — team testing (Python 3.9, Linux)

Research-only integration of **fresh native two-car Plans and rollouts** with an
independent, bounded cost worker. No cost is read by the native Selector and
no steering/speed command is produced by the worker. Cost output always has
`inspection_only=true`, `planning_allowed=false`,
`formal_comparison_qualified=false`; `total_cost` is null. No weights/ranking.

## Dependencies and scope

Stacked on Exact #19, Runtime #17, Offline Frenet #16, Cost #11 and Diagnostics
#12. Uses native master ESP/new geometry and 1 mm/5 mm domain APIs. Group Audit
#13, Model #14, Producer #15 and unpublished research harnesses are not runtime
requirements. Only this guide, the Live module, portable tests and two tools
are the Live increment. No Geometry V2, staged Pipeline V2, ROS node or native
Selector/PP/Dynamics/Collision/safety-gate changes.

## Install from the fork

```bash
git clone --recurse-submodules https://github.com/tim8026796-coder/f1tenth_benchmarks.git
cd f1tenth_benchmarks
git switch integration/live-cost-shadow-v1
git submodule update --init --recursive
python3.9 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-ci.txt
python -m pip install --no-deps ./trajectory_planning_helpers
python -m pip install --no-deps -e .
python -m pip check
```

Linux `multiprocessing` spawn/shared memory and `resource` are required. Spawn
entry points must use a `__main__` guard. This is not a Windows/ROS2/Jetson
validation. Numerical dependency versions are pinned in requirements-ci.txt.

## Portable unit/synthetic tests

```bash
python -m pytest -q tests/research/test_live_cost_shadow_v1.py
python -m pytest -q tests/research/test_exact_projection_accelerator_v1.py tests/research/test_realtime_cost_core_v1.py tests/research/test_realtime_cost_inputs_v1.py tests/research/test_offline_rollout_frenet_v1.py tests/research/test_rollout_diagnostics_v1.py
```

Tests cover owned bytes, latest-only replacement, busy/capacity drops, opt-in
faults, source/geometry selection, null/signed CSV, immutable inputs, lifecycle,
real spawned invalid-input/crash isolation and the unchanged soft-budget policy.
No test infers a failure from ordinary compute taking more/less than a fixed
millisecond threshold. Liveness timeouts only prevent indefinite hangs.

## Fresh native new-track simulation

From the repository root, choose a NEW output directory:

```bash
OPENBLAS_NUM_THREADS=1 python -m tools.run_live_cost_shadow_v1 \
  --maps new --steps 3 --output output/live-new-001
```

The tool builds the **native new-track 5 mm domain** with margin 0.185 m before
simulation and saves it under the new output. This is the native domain
prefilter setting, not a measured pair clearance or a new collision threshold.
Geometry/domain preparation is separate from planner timing.

## ESP domain — reproducible native build or verified reuse

No old research archive or secret download is required. With no `--esp-domain`,
the same tool builds the domain using native
`MillimetreDomain.build(track.geometry, step=.001, margin=.185)` and saves
`domain.npz` plus `metadata.json` in `output/live-esp-001/esp/domain`:

```bash
OPENBLAS_NUM_THREADS=1 python -m tools.run_live_cost_shadow_v1 \
  --maps esp --steps 3 --output output/live-esp-001
```

Building ESP at 1 mm can take substantial startup CPU/memory; it is not control
loop work. Reuse an explicitly provided domain only after native load verifies
source fingerprint, geometry, policy, margin, artifact SHA256 and the 1 mm step:

```bash
python -m tools.run_live_cost_shadow_v1 --maps esp new --steps 3 \
  --esp-domain output/live-esp-001/esp/domain --output output/live-both-001
```

A missing/wrong-map/wrong-policy/wrong-margin/checksum or 5 mm ESP domain is
rejected; no fallback to a different domain. Do not use ESP caches on new track.
All output directories must be new; existing results are never overwritten.

## What the native tool actually verifies

For each map it runs:

1. `native_fresh_disabled`: genuine newly generated native Plans, shadow off.
2. `native_live_worker`: genuine newly generated native Plans/rollouts, shadow on.
3. `paired_disabled`: native control with the Plans freshly produced in run 2.
4. `paired_capture`: the same Plans with capture but no cost worker.
5. `paired_shadow`: the same Plans with the independent worker.
6. `paired_worker_crash`: the same Plans, explicitly terminating the worker
   outside the measured callback, then continuing native steps.

It asserts paired selected candidates, native safe/reason/options, actions,
frames, physical states, steering buffers and physics ticks are identical.
Diagnostics in capture/worker runs must also match. Independently generated
runs 1 and 2 can differ due to wall-clock generator budgets; they are NOT
claimed to be deterministic parity evidence. Worker death must yield
`worker_unavailable` receipts while native same-Plan control remains identical.
No worker-specific Selector/PP/Dynamics/Collision rollout is executed.

For each received usable result, cost values/status/identity/partial/null fields
are compared to the original Runtime path with native exact Frenet projection
at tolerance 1e-9. This offline validation occurs after native loops and is
excluded from callback/worker compute timing. C3 geometry stays reference-only;
its modeled rollout is separately identified. Missing length remains null.
Unsafe/unknown/partial results are observations, never safety approval or rank.

## Deterministic fault replay

Use a **specific source step** from your own generated map-matched JSONL:

```bash
python -m tools.check_live_shadow_faults_v1 \
  --record output/live-new-001/new/native_live_worker/rollout_diagnostics.jsonl \
  --source-step 0 --map new --output output/fault-new-001
```

ESP can use `--map esp` and the corresponding ESP JSONL. Missing/duplicate source
steps, malformed records and map/frame mismatches fail explicitly. The CLI
hashes and preserves the original source file. Fault replay is not new ESP
simulation evidence.

The CLI exercises pending replacement/busy/oversize, worker unready/crash,
malformed pickle, stale input/consumer result, revision mismatch and missing
length. Soft-overrun uses an explicitly opted-in delay longer than its budget;
stale input deliberately sleeps beyond its source-age limit. Pure policy tests
use explicit elapsed/age values. Those injected durations are NOT performance
thresholds or modifications to the native safety gate. Fault fields are rejected
unless `allow_fault_injection` is explicitly true; normal simulation does not
set it. Synthetic protocol values are labeled separately from recorded data.

## Output and timing interpretation

- `MAP/RUN/{frames,report,physics,worker_events}.json` and Diagnostics JSONL.
- `MAP/manifest.json`: geometry/model source hashes and observable Git identity;
  source archives without Git retain null identity, not fabricated provenance.
- `summary.json`: per-map n/median/P95/P99/max timings (ms), generation, disabled/
  capture/worker planner, capture/finalization, snapshot/enqueue, first Plan
  length, exact projection, adapter/core, worker CPU, queue/age, loop update rate,
  drain count, replacements, rejections, stale/overrun and Linux RSS high-water.
- `cost_options.json` and `cost_options.csv`: map/run/source/evaluation/group/
  candidate/speed, original status, raw costs and nulls (CSV blank = null).
- `validation_report.json`, `environment.json`; fault CLI has its own summary.

Native control dt is read from the simulator report, never inferred from a
mean wall time. Callback serialization/capture/finalization is synchronous and
measured separately. The worker uses an owned bounded pickle snapshot in trusted
local processes, depth-one input/output shared slots and non-waiting locks.
Busy slots drop explicitly; pending work is replaced. In-flight compute is not
cancelled when newer data arrive. Consumer results retain their original source
identity/age; stale/out-of-order costs are discarded. Startup/wait_ready/close
are lifecycle operations outside planner callbacks.

`online_update_hz` counts usable batch receipts during the measured native loop
only; post-loop drain is separate. A batch can contain several options. Do not
sum component rates or relabel drain/warm identical replay as new-source updates.
CPU measurements are CPU seconds (summary timing stats in ms), RSS is Linux
KiB high-water, not instantaneous RSS or peak Python allocation. Small samples,
JIT/cold start, OS/CPU scheduling and optional concurrent processes affect tails.
No CI millisecond deadline is asserted.

## Limits and next stage

No production supervisor, heartbeat or automatic restart. Soft timeout discards
results after computation; it is not hard preemption. A blocked initializer is
bounded by startup timeout; a running worker failure cannot command the vehicle.
No strict 10 Hz, ROS2, Jetson, WCET or real-car validation is claimed. Producer
binding is audit-time snapshot matching, not historical authentication. Full
features do not grant formal comparison qualification.

V1 still combines new Plan length preparation with exact projection/Risk/
Progress in one worker. Pipeline V2 (separate Length worker, early Risk/Progress,
component readiness, full enrichment and source caches) is a separate future PR.
ROS2/Jetson needs an agreed timestamped bounded snapshot interface, target
hardware tail-latency/fault tests and CPU/memory/QoS budgets. Costs remain
inspection-only throughout this stage.

# Staged Cost Pipeline V2 — isolated inspection research

This is an eight-file staged increment on published Live #20. No existing PR
branch, native safety gate or original cost formula is changed.

## API / trust boundary

`prepare_plan_lengths_v2(plan, geometry, revision=...)` calls the original Path
Length V1 with one .05 m XY diagnostic density. Both 16/32 Gauss integrals, spline
and reference-knot/seam splits, finite/chart, source pose/yaw, origin, native
validity and Plan Binding V2 checks remain unchanged. The .02/.01 m XY density
convergence reports remain available through full V1; they never defined the
Frenet-integral length cost. The background function does not approximate that
cost or change canonical/digest domains.

`PlanLengthCacheV2` is bounded (four entries by default). Its key includes geometry
revision/ID and the entire original Plan value tree: source, frame, time, pose,
knots/coefficients/origins, candidate order, native states and all parameters.
Same Plan at multiple speeds shares preparation. Updated source/time/Plan is a
new key even if the curve happens to look identical. JSON round-tripped prepared
records are verified against V2 binding and value/result consistency before use.
This is consistency of trusted local prepared output, NOT independent historical
producer authentication or proof of a safe/feasible trajectory.

`component_readiness_v2(result)` preserves original Core fields and adds
length_status, risk_status, progress_status and three_components_ready_for_inspection.
Unavailable remains null; partial remains partial. Raw diagnostics may exist for
unsafe/reference-only options but native safe/reason/status remain unchanged.
Reference geometry length is never labeled modeled ego travel. Total cost stays
null; formal_comparison_qualified/planning_allowed are false.

## Scheduling

`StagedCostProcessV2(config)` spawns independent Length and Rollout workers. Seven
fixed 4 MiB SharedSlots provide depth-one plan input, length output/update, rollout
input, and separate risk/progress/full output streams. Locks never wait. Snapshots
are trusted local pickle; no JSON/hash/IO is added to Planner capture callbacks.
Existing #12 Diagnostics finalization still does its existing synchronous work.

Planner integration is confined to the experiment: begin_frame source clock;
original `_make_plan` → submit owned Plan before Selector; original Rollout/control
→ submit completed Diagnostics record. Worker costs never enter control.

Length worker prepares once per exact Plan key, caches four Plans and forwards
prepared results directly to Rollout worker. It cannot fill a length queue without
bound. A newer pending Plan replaces an old pending Plan, not active work.

Rollout worker first publishes Risk with original Core, then uses original Exact
projection and Core to publish Risk+Progress, with length unavailable if needed.
The tiny Risk formula may execute again in the original combined Core; no new
integrator or extra physical rollout is introduced. It retains eight private
source/projection bundles. Matching length readiness can enrich the exact retained
source without another projection. Enrichment never changes source identity.
Independent output streams prevent an older full result overwriting newer Risk.
Each stream rejects stale/out-of-order results; cross-stream latest eligibility
is explicitly labeled below. No old Plan length is substituted.

## Lifecycle / limitations

start/wait_ready/close run outside Planner callbacks. Only a ready, alive worker
accepts jobs; length-worker failure does not disable Risk/Progress submission.
Queue full/busy/oversize, age, soft compute overrun and source mismatch are explicit.
Soft overrun rejection occurs after computation, not hard preemption. No production
supervisor/heartbeat is implemented. Repeated identical Plan submission is only
queue deduplication; it does NOT assert preparation has completed.

The experiment uses an explicit 2 s compute / 3 s length / 5 s age research policy,
not a real-time guarantee. Source age includes native planning and queueing.
Risk/Progress/full availability is inspection data readiness, NOT a safety pass.
Full assembly after cached projection may take only milliseconds, but full source
latency still includes earlier projection and length preparation.

## Install and reproduce (Python 3.9, Linux)

```bash
git clone --recurse-submodules https://github.com/tim8026796-coder/f1tenth_benchmarks.git
cd f1tenth_benchmarks
git switch integration/staged-cost-pipeline-v2
git submodule update --init --recursive
python3.9 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-ci.txt
python -m pip install --no-deps ./trajectory_planning_helpers
python -m pip install --no-deps -e .
python -m pip check

OPENBLAS_NUM_THREADS=1 python -m pytest -q \
 tests/research/test_staged_cost_inputs_v2.py \
 tests/research/test_staged_cost_process_v2.py \
 tests/research/test_live_cost_shadow_v1.py \
 tests/research/test_exact_projection_accelerator_v1.py \
 tests/research/test_realtime_cost_core_v1.py \
 tests/research/test_realtime_cost_inputs_v1.py \
 tests/research/test_offline_rollout_frenet_v1.py
```

No saved archive, `.git` or original research machine path is required for these
unit tests. Linux spawn/shared-memory support and the test checkout are required.
Run lifecycle entry points under a `__main__` guard. CI never asserts a fixed
millisecond speed. The known upstream linked-worktree source_version fallback
failure must be reported if encountered; no skip/xfail/runner change is provided.

### Native new-track smoke and ESP comparison

```bash
OPENBLAS_NUM_THREADS=1 python -m tools.run_staged_cost_pipeline_v2 \
 --maps new --steps 3 --output output/staged-new-001

OPENBLAS_NUM_THREADS=1 python -m tools.run_staged_cost_pipeline_v2 \
 --maps esp new --steps 6 --output output/staged-both-001
```

The second command builds native ESP 1 mm and new-track 5 mm domains at margin
0.185 m **before the control loop**. This is the original centre-path prefilter
margin, not measured pair clearance or a new safety threshold. ESP construction
may be expensive. No secret download or old artifacts are required. To reuse a
previous verified ESP domain, add
`--esp-domain output/staged-both-001/esp/domain` and choose a NEW output directory.
Native load checks source fingerprint, policy, margin, NPZ hash and 1 mm step;
wrong geometry/revision/map is rejected. A supplied external ESP domain is read
only, not copied into the experiment output.

The tool uses fresh native generation in `fresh_disabled`, `fresh_v1`, `fresh_v2`.
Then the **same freshly produced V2 Plans** are used in `paired_disabled`,
`paired_v1`, `paired_v2`. Only those same-Plan runs assert selected candidate,
native safe/reason/options/actions/frames and physical state/buffer/tick parity.
Diagnostics must be identical between V2/V1 same-Plan runs. Independent fresh
runs can differ because the generator has a wall-clock budget; they are not
asserted to be deterministic. Native controller/safety code is not changed.

V1 full costs and V2 staged costs are checked against the original Runtime Core
and original exact Frenet projection outside the measured loop at 1e-9 tolerance.
The verifier separately uses full Path Length V1 diagnostic sampling to check
that V2's one-density preparation retains the same integral. Unsafe, partial,
unknown and reference-only meanings are preserved; raw components are not ranks.

### Explicit-source fault and crash replay

```bash
python -m tools.check_staged_cost_faults_v2 \
 --record output/staged-new-001/new/fresh_v2/rollout_diagnostics.jsonl \
 --map new --source-step 0 \
 --native-frames output/staged-new-001/new/fresh_v2/frames.json \
 --native-domain output/staged-new-001/new/domain \
 --output output/staged-fault-new-001
```

For ESP select its actual JSONL, `--map esp`, source step and matching native
domain. Native crash replay is optional; supplying frames requires a matching
domain. The selected source must uniquely exist and contain a Plan for the
length-enrichment scenario. No automatic first-line/new-map assumption.

Fault replay verifies Risk/Progress with no length, exact-source enrichment,
same-Plan cache, independent Length-worker crash, malformed payloads,
geometry/revision mismatch, stale input, rollout crash and soft overrun. Queue
capacity/busy/latest-only replacement use controlled protocol inputs, not
CPU-speed-dependent flood assertions. Overrun/stale deliberately inject delay
relative to the tested budget; pure policy tests use explicit elapsed/age.
All injection is opt-in and disabled for the normal native experiment. Relaxed
fault-suite liveness policies are not a real-time budget. Fault/repeat inputs
remain unchanged and are never presented as fresh simulation evidence.

### Optional saved-data length profile

```bash
python -m tools.profile_plan_length_stages_v2 \
 --source output/staged-both-001 --run-label fresh_v2 --source-step 0 \
 --output output/staged-profile-001 --repeats 3
```

Use `--maps new` for a new-only source. Old Live archives can explicitly use
`--run-label native_live_worker`. Source state/time/pose and geometry must match.
This read-only profile is separate from online performance; its nested timers
can overlap. No native generation/rollout is executed by profiling.

## Outputs, units and measurement boundaries

- Per-map `RUN/{frames,report,physics,worker_events}.json` and Diagnostics JSONL.
- Per-map `manifest.json`: actual observable Git commit/dirty state, source code
  hashes and geometry manifest pin. No Git means null identity, not invented
  producer provenance; preparation/binding is audit-time content consistency.
- `summary.json`: V1/V2 fresh and same-Plan planner n/median/P95/P99/max (ms),
  stream rates/ages, snapshots, queues, preparation, exact projection, worker CPU
  samples and Linux RSS high-water. Initialization is separately recorded.
- Per-map validation and `cost_options.json`; top-level `component_results.json`
  and CSV retain map/run/stage/source/evaluation/group/candidate/speed, native
  status and independent readiness. CSV blank is null, never zero.
- `environment.json`, exclusive new output directories; no source files changed.

Length (m) is geometry length, not a common-goal efficiency comparison. Risk
(m² s) uses original signed three-disc clearance/time integration; configured
margin is not a measured clearance. Progress (m s) uses original modeled ego/
lead exact Frenet relative-displacement integration, not instantaneous native
relative_s_progress_m. C3 length remains reference geometry while its modeled
rollout progress is separately scoped. Full component readiness is not safety,
formal comparability or a weighted total. Total stays null.

`compute_s` is per-output worker prefix elapsed time: Progress includes earlier
Risk, while full enrichment measures only assembly after length arrival. The
separate `progress_stage_s` includes exact projection and progress assembly;
`projection_s` isolates exact projection. Length preparation includes validation
and cache installation. Output pickle/consumer polling is not all captured in
compute_s; **consumer_age_s** includes earlier native work/queueing and is the
end-to-end freshness measure. Do not confuse tiny enrichment with full latency.
CPU numbers are observed event CPU seconds (timing quantiles in ms), not total
process utilization; overwritten IPC reports may be unobserved. RSS is Linux
high-water KiB, not Python allocation or instantaneous RSS. Worker startup and
cold JIT are outside callbacks but fresh native first-step cold time is retained.

Dedicated Risk/Progress/full stream rates are separate and must not be summed.
`online_hz` excludes post-loop drain and historical-only packets.
`deduplicated_online_sources` also counts component availability across all
streams without counting the same source repeatedly. Small-N VM percentiles
are observations, not WCET, Jetson or ROS2 tests. `new` currently lacks enough
non-reference native-safe lateral options to validate every overtaking case.

## Cross-stream freshness contract

Each output has run/sequence, source time/step and candidate/group/speed identity.
Transport sequences are monotonic for one process lifetime; create a new process
for an independently reset replay. Per-stream age/out-of-order checks reject
expired results. `latest_observed_sequence` spans delivered cost streams.
A late old full packet remains inspectable in its own historical stream but has
`latest_view_eligible=false` if a newer cost source was already observed. It must
not replace newer Risk/Progress in a latest-value UI. `latest_submitted_sequence`
explicitly identifies pending-newer work; even a latest available result need
not equal the Planner's current source. Always display source/age and atomically
join components by full source/Plan identity; never splice different sources.

Plan caches use full Plan values, geometry revision/ID and source/frame/time/pose;
no old source's length is substituted when a new Plan is pending. Cache size and
retained private projections are bounded. Geometry changes require a new worker
configuration/cache. Hash/key equality is not historical authentication.

## Dependency and deployment limits

This eight-file increment stacks on Live #20, Exact #19, Runtime #17, Frenet #16,
Cost #11 and Diagnostics #12. It does not depend on Group Audit/Model/Producer
harnesses. Original control and cost formulas are unchanged. No Geometry V2,
ROS2 node, production supervisor/heartbeat, weights/ranking or Cost Selector.
Soft timeout discards after compute; it is not hard preemption. A worker failure
must not block native control. Complete fresh three-component updates have not
been established at 10 Hz. ROS2/Jetson interfaces, CPU/memory/QoS budgets,
hardware-tail-latency and broader native safety scenarios remain future work.

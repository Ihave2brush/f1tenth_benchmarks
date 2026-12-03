# Native Option Summary V1

An opt-in, inspection-only native observation interface based on upstream master
`5c8c2495c4fb45d9e24500029236d0c4b51f88f3`. No Fast Cost, old exact-cost chain,
ROS, Worker, control selection or safety threshold changes are included.

## API and failure policy

```python
from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import NativeOptionSummaryV1
from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv

observer = NativeOptionSummaryV1('unique-caller-run-id')
env = TwoCarOvertakingEnv(track, matching_domain, phase=2, option_summary=observer)
frame = env.reset()
transition, frame = env.step()
owned = env.option_summary.snapshot()  # authoritative guarded delivery
```

Default `option_summary=None` installs no step wrapper. Phase 1 rejects opt-in.
Use one recorder per Env. Direct recorder.snapshot() bypasses guarded delivery;
it is not the supported consumer interface after a callback fault.

Only observer calls are guarded with `except Exception`. A callback failure
invalidates the entire current source, immediately discards all options/groups/
paths and PP references, and suppresses later callbacks for that source. The
owned delivery has `summary_valid=false`, `observer_status=unavailable`, the
current attempted source header, empty result lists, explicit reason, lifetime
failure total and bounded per-callback counters. No evaluation ID is invented.
The next source retries; initialization failure remains disabled until a new
recorder/Env is created. Old summary data is never reused as current output.

An opt-in try/finally step finalizer releases temporary storage on native abort.
Native Planner/PP/Dynamics/Collision exceptions propagate: they are not counted
or swallowed as observer faults. There is no broad native try/except fallback.
The finalizer marks native_step_aborted and exposes no successful summary.

This is exception containment, not a sandbox or hard-timeout mechanism. Supported
observers obey the read-only NativeOptionSummaryV1 interface. A callback that
mutates native input, hangs, terminates the process, raises BaseException, or
exhausts process resources is not claimed recoverable. A synthetic MemoryError
is tested, but real OOM recovery is not guaranteed. No callback IO is performed.

## Data semantics

- Run/source: caller run ID, local source epoch, step/time/ego+lead pose,
  map/frame/geometry revision from existing TrackData.
- Group/grid: allocated at each actual `_predict_lead` call. Equal horizon or
  identical grid values from different calls do not establish the same group.
- Option: actual candidate-speed/evaluation and Plan ID at evaluation, native
  safe/reason/min signed clearance/relative progress/first rejection.
- Checked start/end/count: only actually visited native pair-grid samples.
  first_rejection_s is never used as checked end. Contact can be unsafe and
  complete; static rejection is not-run with null checked values.
- PP length: reuse existing l2s once per source-local PP/candidate; raceline
  reuses existing path_s total. No second PP, rollout or geometry sampling.
- Raceline may precede Plan; its Plan ID remains null after later attach_plan.
- C3 remains reference-only. Reference geometry length is not modeled driving
  distance. Native short-circuit wall checks are unchanged; complete covers the
  native pair grid, not independently rechecked wall samples.

IDs are request-local association, not authenticated content binding, historical
certification or model equivalence. All flags remain inspection_only=true,
planning_allowed=false, formal_comparison_qualified=false, total_cost=null.

## Portable unit tests (no domain or .git)

From the checkout root with Python 3.9:

```bash
python3.9 -m venv .venv
source .venv/bin/activate
python -m pip install numpy==1.22.0 pytest==8.3.5
python -m pytest -q tests/research/test_native_option_summary_v1.py
```

Expected: 40 synthetic tests. The optional two native tests are not collected
unless explicitly enabled below; they are not silently reported as passed or
skipped. No historical git object, private archive or Fast Cost is needed.

## Optional native ESP/new fixed-Plan acceptance

Install native requirements and pinned submodule, then provide existing native
domains built for the checkout's geometry with road margin
`simulator_params.vehicle_width / 2 + 0.05` (currently 0.185 m):

```bash
git submodule update --init --recursive
python -m pip install -r requirements-ci.txt
python -m pip install --no-deps ./trajectory_planning_helpers
export NATIVE_SUMMARY_DOMAIN_ESP="$PWD/domains/esp"
export NATIVE_SUMMARY_DOMAIN_NEW="$PWD/domains/new"
export NATIVE_SUMMARY_REPORT_DIR="$PWD/native_summary_acceptance_001"
export NATIVE_SUMMARY_STEPS=6
NATIVE_SUMMARY_RUN_NATIVE=1 python -m pytest -q -s tests/research/test_native_option_summary_v1.py -k native_fixed_plan
```

Choose a new report directory (JSON files use exclusive creation). Expected:
2 native tests passed, 40 unit tests deselected. Native tests use two short cases
per map with 1..10 configurable steps, generate genuinely new Plans once, then
rotate baseline/Summary/fault runs using fixed Plans. They compare native
selected candidates, safe/reason, actions, physical states, steering buffers,
physics ticks, source/group/check coverage and clean-up. Fault callbacks vary
between begin_group, finish_option and snapshot. Baseline means this checkout's
native disabled path; it does not fetch an old Selector fixture or git history.

Files `esp_native_acceptance.json` and `new_native_acceptance.json` contain raw
native transitions, summaries, timings and parity results. They contain no cost
calculation. Full-step fixed-Plan timing excludes generation. Fresh-generation
timing is separate; callback/dispatch subtotals include snapshot dispatch and
exclude per-grid scalar bookkeeping, so they must not be added to extraction.
CPU timing is per step; process RSS is a high-water mark where resource exists.
This is a Linux/VM simulation acceptance, not real-car or Jetson validation.

Missing/wrong domains fail explicitly. Tests never build or repair a grid.
If needed, build and save once using master's existing API (may be expensive):

```bash
python - new domains/new <<'PY'
import sys
from pathlib import Path
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain
from f1tenth_benchmarks.utils.BasePlanner import load_parameter_file
name, destination = sys.argv[1:]
if name not in ('esp', 'my_map', 'new'):
    raise ValueError('unsupported map')
target = Path(destination)
if target.exists():
    raise FileExistsError('reuse an existing matching domain or choose a new path')
track = TrackData(f'maps/frenet/{name}/geometry', f'maps/{name}.yaml')
margin = load_parameter_file('simulator_params').vehicle_width / 2 + 0.05
domain = MillimetreDomain.build(track.geometry, step=0.005 if name == 'new' else 0.001, margin=margin)
domain.save(target)
PY
```

Repeat with `esp domains/esp` only if that domain is unavailable. The large NPZ
is ignored by Git; share/build it separately. This is the official existing
MillimetreDomain, not an additional grid/archive implementation. Build/load time
is startup/offline work and not per-option cost.

## Limitations

No Fast Cost or CLI Summary switch is added. Model/hash authentication, cost
eligibility, weights, ranking, ROS 2 messages, Jetson timing and production
supervisor are outside this PR. Complete timing below 100 ms is not guaranteed.
The opt-in observer increases some CPU/allocation; performance must be measured
with native workloads and tail variability, not inferred from callback medians.


## Reset lifecycle

`TwoCarOvertakingEnv.reset()` invalidates the guarded delivery before any native
reset operation, including operations that may raise. Until a new successful
source is recorded, `snapshot()` is unavailable with source=null and empty
options/groups/paths. PP references, the active option and recorder data are
released without calling observer callbacks. Repeated resets keep lifetime fault
counters and initialization-fault state. Source epochs and ID namespaces are not
rewound, so the next step at control_step=0 does not reuse earlier evaluation IDs.
The opt-in ESP/new test also checks repeated resets and the next fixed-Plan step
against disabled native control/physics. The portable suite has 46 tests; native
opt-in remains 2 tests (46 deselected when selecting only native acceptance).

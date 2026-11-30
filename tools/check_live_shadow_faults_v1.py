"""Explicit source-selected IPC fault replay, never a new simulation claim.

A fault is induced rather than inferred from how fast a CPU completes geometry.
Input is a specified source step from a map-matched Diagnostics JSONL.
"""
import argparse
import copy
import hashlib
import json
import multiprocessing as mp
from pathlib import Path
import pickle
import sys
import time
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.run_live_cost_shadow_v1 import config_for, write, FLAGS
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_benchmarks.research.overtaking.rollout_diagnostics_v1 import validate_record
from f1tenth_benchmarks.research.overtaking.live_cost_shadow_v1 import (
    LiveShadowCostProcess, SharedSlot, completion_status)


def select_record(path, source_step, geometry_id, frame_id):
    records = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    matches = [r for r in records if r.get('source', {}).get('source_control_step') == source_step]
    if len(matches) != 1:
        raise ValueError('missing_or_ambiguous_source_step')
    record = matches[0]
    validate_record(record)
    if (record['metadata']['geometry_id'], record['metadata']['frame_id']) != (geometry_id, frame_id):
        raise ValueError('source_geometry_frame_mismatch')
    return record


def receive(worker, timeout):
    end = time.monotonic() + timeout
    events = []
    while time.monotonic() < end:
        event = worker.poll()
        if event:
            events.append(event)
            if event.get('kind') == 'diagnostic':
                return event, events
        if not worker.process.is_alive():
            raise RuntimeError('worker_died_before_diagnostic')
        time.sleep(.005)
    raise TimeoutError('worker_liveness_timeout')


def protocol_checks():
    """Synthetic protocol/policy values only; no fabricated simulation evidence."""
    cfg = dict(processing_budget_s=2., max_age_s=5.)
    assert completion_status(2., 5., cfg) == 'diagnostic_only'
    assert completion_status(3., 1., cfg) == 'overrun_discarded'
    assert completion_status(1., 6., cfg) == 'stale_result_discarded'
    slot = SharedSlot.create(mp.get_context('spawn'), 1024)
    try:
        assert slot.put(b'old', 1)['accepted']
        assert slot.put(b'new', 2)['replaced_sequence'] == 1
        assert slot.take()[0] == b'new'
        assert slot.put(b'x'*1025, 3)['reason'] == 'oversize'
        slot.spec.lock.acquire()
        try:
            assert slot.put(b'busy', 4)['reason'] == 'slot_busy_drop_new'
        finally:
            slot.spec.lock.release()
    finally:
        slot.close(True)
    return ['soft_budget_policy', 'pending_replacement', 'capacity', 'busy_queue']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--record', type=Path, required=True, help='Explicit Diagnostics JSONL')
    parser.add_argument('--source-step', type=int, required=True)
    parser.add_argument('--map', required=True, choices=['esp', 'new'])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--liveness-timeout-s', type=float, default=120.)
    args = parser.parse_args()
    if not 0 < args.liveness_timeout_s < 600:
        raise ValueError('invalid_liveness_timeout')
    args.output.mkdir(parents=True, exist_ok=False)
    source_hash = hashlib.sha256(args.record.read_bytes()).hexdigest()
    track = TrackData(ROOT/f'maps/frenet/{args.map}/geometry', ROOT/f'maps/{args.map}.yaml')
    record = select_record(args.record, args.source_step, track.geometry.geometry_id, track.manifest['frame_id'])
    before = copy.deepcopy(record)
    cfg = config_for(track, args.map, args.liveness_timeout_s, args.liveness_timeout_s)
    cfg['allow_fault_injection'] = True
    findings = [dict(test=k, passed=True, data_classification='synthetic_protocol_only') for k in protocol_checks()]
    # Relaxed liveness bounds are not performance acceptance. The overrun case
    # deliberately sleeps longer than its budget; stale sleeps past source age.
    for name, override, extra, expected in [
        ('soft_overrun', dict(processing_budget_s=.02), dict(fault='overrun'), 'overrun_discarded'),
        ('stale_input', dict(max_age_s=.05), dict(fault='stale'), 'stale_before_start'),
        ('missing_length', {}, dict(skip_length_preparation=True), 'diagnostic_only')]:
        worker = LiveShadowCostProcess(dict(cfg, **override))
        try:
            worker.start(); worker.wait_ready(args.liveness_timeout_s)
            receipt = worker.submit(record, lengths=None, sequence=0, run_id=name,
                                    source_steady_ns=time.monotonic_ns(), **extra)
            assert receipt['accepted'], receipt
            event, events = receive(worker, args.liveness_timeout_s)
            assert event['status'] == expected, (name, event)
            if name == 'missing_length':
                assert all(row['length_m'] is None for row in event['result']['options'])
            else:
                assert event['result'] is None
            write(args.output/(name+'.json'), events)
            findings.append(dict(test=name, status=event['status'], passed=True))
        finally:
            worker.close()
    worker = LiveShadowCostProcess(cfg)
    try:
        assert worker.submit(record, lengths=None, sequence=0, run_id='unready', source_steady_ns=time.monotonic_ns())['reason'] == 'worker_unavailable'
        worker.start(); worker.wait_ready(args.liveness_timeout_s)
        assert worker.input.put(b'not-a-pickle', 0)['accepted']
        event, events = receive(worker, args.liveness_timeout_s)
        assert event['status'] == 'invalid_input' and worker.process.is_alive()
        write(args.output/'malformed_payload.json', events)
        # Consumer-stale fault is synthetic output injection, not a measured cost.
        worker.output.put(pickle.dumps(dict(kind='diagnostic', status='diagnostic_only', sequence=1,
                               source_steady_ns=1, result={'options': []})), 1)
        event = worker.poll()
        assert event['status'] == 'stale_at_consumer' and event['result'] is None
        worker.submit(record, lengths=None, sequence=1, run_id='crash', source_steady_ns=time.monotonic_ns(), fault='crash')
        deadline = time.monotonic()+args.liveness_timeout_s
        while worker.process.is_alive() and time.monotonic() < deadline:
            time.sleep(.005)
        assert not worker.process.is_alive()
        assert worker.submit(record, lengths=None, sequence=2, run_id='after-crash', source_steady_ns=time.monotonic_ns())['reason'] == 'worker_unavailable'
        findings += [dict(test=k, passed=True) for k in ('unready', 'malformed_payload', 'stale_result', 'crash_isolation')]
    finally:
        worker.close()
    worker = LiveShadowCostProcess(dict(cfg, revision='explicit-wrong-revision'))
    try:
        worker.start()
        try:
            worker.wait_ready(args.liveness_timeout_s)
        except RuntimeError as exc:
            assert 'geometry_revision_mismatch' in str(exc)
        else:
            raise AssertionError('wrong revision accepted')
        findings.append(dict(test='geometry_revision_mismatch', passed=True))
    finally:
        worker.close()
    assert record == before
    assert hashlib.sha256(args.record.read_bytes()).hexdigest() == source_hash
    write(args.output/'summary.json', dict(tests=findings, source_unchanged=True,
          source_path=str(args.record), source_sha256=source_hash, source_step=args.source_step,
          map=args.map, data_classification='explicit_fault_replay_not_fresh_simulation', **FLAGS))
    print(json.dumps(findings))

if __name__ == '__main__':
    main()

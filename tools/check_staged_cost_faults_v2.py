"""Explicit saved-record fault/repetition tests, never primary live evidence."""
import argparse,copy,json,time,hashlib,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.check_live_shadow_faults_v1 import select_record,protocol_checks
from tools.run_live_cost_shadow_v1 import ROOT,config_for,write,FLAGS,make_env,clean,strip,physics
from f1tenth_benchmarks.research.overtaking.live_cost_shadow_v1 import LiveCostObserver
from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_benchmarks.research.overtaking.staged_cost_process_v2 import StagedCostProcessV2

def take(w,predicate,timeout=120.):
 end=time.monotonic()+timeout;events=[]
 while time.monotonic()<end:
  e=w.poll()
  if e:
   events.append(e)
   if predicate(e):return e,events
  time.sleep(.003)
 raise TimeoutError('missing_expected_diagnostic:'+str([(e.get('stream'),e.get('status'))for e in events]))

def main():
 p=argparse.ArgumentParser();p.add_argument('--record',required=True,type=Path);p.add_argument('--map',required=True,choices=['esp','new']);p.add_argument('--source-step',required=True,type=int);p.add_argument('--output',required=True,type=Path);p.add_argument('--native-frames',type=Path);p.add_argument('--native-domain',type=Path);a=p.parse_args();a.output.mkdir(exist_ok=False)
 track=TrackData(ROOT/f'maps/frenet/{a.map}/geometry',ROOT/f'maps/{a.map}.yaml');record=select_record(a.record,a.source_step,track.geometry.geometry_id,track.manifest['frame_id']);before=copy.deepcopy(record);pin=hashlib.sha256(a.record.read_bytes()).hexdigest();plan=record['plan_snapshot']
 if plan is None:raise ValueError('selected_source_has_no_plan_for_length_enrichment_test')
 cfg=config_for(track,a.map,120.,120.);cfg.update(allow_fault_injection=True,length_budget_s=120.);checks=protocol_checks()

 w=StagedCostProcessV2(cfg)
 try:
  assert w.submit(record,sequence=0,run_id='fault',source_steady_ns=time.monotonic_ns())['reason']=='worker_unavailable'
  w.start();w.wait_ready(120.)
  stamp=time.monotonic_ns();assert w.submit(record,sequence=0,run_id='fault',source_steady_ns=stamp)['accepted']
  e,events=take(w,lambda e:e.get('stream')=='progress'and e.get('result'))
  assert all(o['length_m']is None for o in e['result']['options'])
  assert any(o['progress_status']=='available'for o in e['result']['options']);write(a.output/'no_length.json',events);checks.append('risk_progress_available_before_length')
  assert w.submit_plan(plan,sequence=0,run_id='fault',source_steady_ns=stamp)['accepted']
  e,events=take(w,lambda e:e.get('stream')=='full'and e.get('result'))
  assert any(o['three_components_ready_for_inspection']for o in e['result']['options']);write(a.output/'enriched.json',events);checks.append('same_source_length_enrichment')
  assert w.submit_plan(plan,sequence=1,run_id='fault',source_steady_ns=time.monotonic_ns())['deduplicated']
  assert w.submit(record,sequence=1,run_id='fault',source_steady_ns=time.monotonic_ns())['accepted']
  e,events=take(w,lambda e:e.get('stream')=='full'and e.get('sequence')==1 and e.get('result'))
  assert any(o['length_m']is not None for o in e['result']['options']);checks.append('same_plan_repeated_rollout_cache_hit')
  # Deliberately crash only the owned length process; risk/progress must survive.
  w.processes['length'].terminate();w.processes['length'].join(2.)
  assert w.submit_plan(plan,sequence=2,run_id='fault',source_steady_ns=time.monotonic_ns())['reason']=='worker_unavailable'
  assert w.submit(record,sequence=2,run_id='fault',source_steady_ns=time.monotonic_ns())['accepted']
  e,_=take(w,lambda e:e.get('stream')=='progress'and e.get('sequence')==2 and e.get('result'));assert e['result']['total_cost']is None;checks.append('length_crash_does_not_block_risk_progress')
  corrupt=copy.deepcopy(record);corrupt['metadata']['geometry_id']='synthetic_fault_wrong_geometry'
  w.submit(corrupt,sequence=3,run_id='fault',source_steady_ns=time.monotonic_ns())
  e,_=take(w,lambda e:e.get('status')=='invalid_input');assert e['result']is None;checks.append('geometry_mismatch_rejected')
  # Latest-only replacement/capacity/busy cases use the exact shared-slot
  # protocol with controlled inputs, not a timing-dependent flood assertion.
  assert w.submit(record,sequence=24,run_id='stale',source_steady_ns=1)['reason']=='stale_source';checks.append('stale_submission_rejected')
  w.processes['rollout'].terminate();w.processes['rollout'].join(2.)
  assert w.submit(record,sequence=25,run_id='dead',source_steady_ns=time.monotonic_ns())['reason']=='worker_unavailable';checks.append('rollout_crash_nonwaiting_submission')
 finally:w.close()
 for name,overrides,extra,expected in [('overrun',dict(processing_budget_s=.02),dict(fault='overrun'),'overrun_discarded'),('stale_in_worker',dict(max_age_s=.05),dict(fault='stale'),'stale_before_start')]:
  w=StagedCostProcessV2(dict(cfg,**overrides))
  try:
   w.start();w.wait_ready(120.);w.submit(record,sequence=0,run_id=name,source_steady_ns=time.monotonic_ns(),**extra)
   e,events=take(w,lambda e:e.get('status')==expected)
   assert e['result']is None;write(a.output/(name+'.json'),events);checks.append(name)
  finally:w.close()
 if a.native_frames:
  if a.native_domain is None:raise ValueError('native_domain_required')
  plans=[f['plan']for f in json.loads(a.native_frames.read_text())[:-1]][:3];domain=MillimetreDomain.load(a.native_domain,track.geometry,expected_margin=.185);runs=[]
  for enabled in (False,True):
   env=make_env(track,domain,a.map);worker=StagedCostProcessV2(cfg)if enabled else None;trace=None;receipts=[];frames=[clean(env.reset())];states=[]
   try:
    if worker:
     worker.start();worker.wait_ready(120.);trace=LiveCostObserver(worker,run_id='native_crash_fixed_plan');env.rollout_diagnostics=trace;env.selector.diagnostics=trace
    for index,plan in enumerate(plans):
     if worker and index==1:
      for process in worker.processes.values():process.terminate();process.join(2.)
     def produce(*args,p=plan,**kw):
      if p['source_pose']!=env.frame['ego_state']['pose']:raise ValueError('native_plan_source_pose_mismatch')
      if worker:receipts.append(worker.submit_plan(p,sequence=env.control_step,run_id=trace.run_id,source_steady_ns=trace.source_steady_ns))
      return copy.deepcopy(p)
     env._make_plan=produce;tr,fr=env.step();frames[-1].update(clean(tr));frames.append(clean(fr));states.append(physics(env))
    if worker:
     assert all(x['submit']['reason']=='worker_unavailable'for x in trace.timings[1:]);assert all(x['reason']=='worker_unavailable'for x in receipts[1:])
    runs.append(dict(frames=strip(frames),states=states))
   finally:
    if worker:worker.close()
  assert runs[0]==runs[1];write(a.output/'native_crash_isolation.json',dict(steps=len(plans),controls_and_physics_equal=True,source='fixed_plans_from_current_native_experiment',**FLAGS));checks.append('native_control_survives_both_workers_crash')
 w=StagedCostProcessV2(cfg)
 try:
  w.start();w.wait_ready(120.)
  assert w.slots['rollouts'].put(b'not-a-pickle',0)['accepted']
  e,_=take(w,lambda e:e.get('status')=='invalid_input');assert e['result']is None;checks.append('malformed_payload_rejected')
  assert w.slots['plans'].put(b'not-a-pickle',0)['accepted']
  e,_=take(w,lambda e:e.get('stream')=='length'and e.get('status')=='invalid_input');assert e['result']is None;checks.append('malformed_plan_payload_rejected')
 finally:w.close()
 w=StagedCostProcessV2(dict(cfg,revision='explicit-wrong-revision'))
 try:
  w.start()
  try:w.wait_ready(120.)
  except RuntimeError as exc:assert 'geometry_revision_mismatch'in str(exc)
  else:raise AssertionError('wrong revision accepted')
  checks.append('geometry_revision_mismatch_rejected')
 finally:w.close()

 assert record==before and hashlib.sha256(a.record.read_bytes()).hexdigest()==pin
 write(a.output/'summary.json',dict(passed_scenarios=checks,source_sha256_unchanged=True,source_path=str(a.record),source_step=a.source_step,map=a.map,source_classification='explicit_fault_and_repeat_replay_not_new_native_simulation',**FLAGS));print(checks,flush=True)
if __name__=='__main__':main()

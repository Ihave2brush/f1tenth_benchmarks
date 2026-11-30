"""Portable bounded IPC lifecycle. Native data experiments use explicit CLI."""
import copy,pickle,time
from pathlib import Path
import pytest
from test_path_length_feature_v1 import case
from runtime_cost_test_support_v1 import case as runtime_case
from f1tenth_benchmarks.research.overtaking.staged_cost_process_v2 import StagedCostProcessV2
from f1tenth_benchmarks.research.overtaking.staged_cost_inputs_v2 import FLAGS

def config():return dict(max_age_s=5.,processing_budget_s=2.,revision='r1')
class Alive:
 def is_alive(self):return True


def test_unready_submissions_do_not_wait_or_mutate():
 p,_=case();r,_=runtime_case();before=copy.deepcopy((p,r));w=StagedCostProcessV2(config())
 try:
  assert w.submit_plan(p,sequence=0,run_id='x',source_steady_ns=time.monotonic_ns())['reason']=='worker_unavailable'
  assert w.submit(r,sequence=0,run_id='x',source_steady_ns=time.monotonic_ns())['reason']=='worker_unavailable'
  assert (p,r)==before
  with pytest.raises(RuntimeError,match='not_started'):w.wait_ready(.01)
 finally:w.close()

@pytest.mark.parametrize('field,value',[('max_age_s',0),('processing_budget_s',-1),('length_budget_s',float('nan')),('retained_rollouts',0),('length_cache_capacity',0)])
def test_bounds_mandatory(field,value):
 with pytest.raises(ValueError):StagedCostProcessV2(dict(config(),**{field:value}))


def test_inputs_are_depth_one_and_each_stream_is_independent():
 w=StagedCostProcessV2(config());w.processes={'length':Alive(),'rollout':Alive()};w.ready={'length':True,'rollout':True}
 p,_=case();r,_=runtime_case()
 try:
  a=w.submit_plan(p,sequence=0,run_id='x',source_steady_ns=time.monotonic_ns());assert a['accepted']
  p['source_sim_time_s']+=.1;b=w.submit_plan(p,sequence=1,run_id='x',source_steady_ns=time.monotonic_ns());assert b['replaced_sequence']==0
  w.submit(r,sequence=0,run_id='x',source_steady_ns=time.monotonic_ns());r['source']['source_control_step']=1
  assert w.submit(r,sequence=1,run_id='x',source_steady_ns=time.monotonic_ns())['replaced_sequence']==0
  assert w.stats()['plans']['replacements']==1 and w.stats()['rollouts']['replacements']==1
  saved=pickle.loads(w.slots['rollouts'].take()[0]);r['source']['source_control_step']=99;assert saved['record']['source']['source_control_step']==1
 finally:w.processes={};w.close()


def test_same_plan_dedup_never_claims_ready():
 w=StagedCostProcessV2(config());w.processes={'length':Alive()};w.ready['length']=True;p,_=case()
 try:
  w.submit_plan(p,sequence=0,run_id='x',source_steady_ns=time.monotonic_ns())
  answer=w.submit_plan(p,sequence=1,run_id='x',source_steady_ns=time.monotonic_ns())
  assert answer['deduplicated'] and answer['length_status']=='not_asserted_ready'
  assert w.submit_plan(p,sequence=2,run_id='x',source_steady_ns=1)['reason']=='stale_source'
  w.processes={};assert w.submit_plan(p,sequence=3,run_id='x',source_steady_ns=time.monotonic_ns())['reason']=='worker_unavailable'
 finally:w.processes={};w.close()


def test_full_old_source_cannot_overwrite_newer_progress():
 w=StagedCostProcessV2(config())
 try:
  for stream,seq in [('progress',9),('full',1)]:
   w.slots[stream].put(pickle.dumps(dict(kind='cost_diagnostic',status='diagnostic_only',sequence=seq,source_steady_ns=time.monotonic_ns(),result={'total_cost':None})),seq)
  events=[w.poll(),w.poll()]
  assert {(e['stream'],e['sequence'])for e in events}=={('progress',9),('full',1)}
  assert all(e['status']=='diagnostic_only'for e in events)
  w.slots['progress'].put(pickle.dumps(dict(kind='cost_diagnostic',status='diagnostic_only',sequence=8,source_steady_ns=time.monotonic_ns(),result={})),8)
  assert w.poll()['result']is None
 finally:w.close()


def test_stale_cost_never_delivered():
 w=StagedCostProcessV2(config())
 try:
  w.slots['risk'].put(pickle.dumps(dict(kind='cost_diagnostic',status='diagnostic_only',sequence=0,source_steady_ns=1,result={})),0)
  out=w.poll();assert out['status']=='stale_at_consumer'and out['result']is None
 finally:w.close()


def test_real_startup_revision_failure_isolated():
 from tools.run_live_cost_shadow_v1 import config_for
 from f1tenth_benchmarks.research.overtaking.track_data import TrackData
 root=Path(__file__).resolve().parents[2];track=TrackData(root/'maps/frenet/new/geometry',root/'maps/new.yaml');cfg=config_for(track,'new',5.,2.);cfg['revision']='wrong'
 w=StagedCostProcessV2(cfg)
 try:
  w.start()
  with pytest.raises(RuntimeError):w.wait_ready(40.)
 finally:w.close()


def test_no_simulator_or_selector_execution_in_worker():
 import inspect
 from f1tenth_benchmarks.research.overtaking import staged_cost_process_v2 as m
 source=inspect.getsource(m)
 for forbidden in ('OvertakingSelector(','BudgetedDomainGenerator(','sim.step(','controller.plan('):assert forbidden not in source
 assert not FLAGS['planning_allowed']and not FLAGS['formal_comparison_qualified']


def test_old_enrichment_is_labeled_historical_across_streams():
 w=StagedCostProcessV2(config())
 try:
  for stream,seq in [('progress',9),('full',1)]:
   w.slots[stream].put(pickle.dumps(dict(kind='cost_diagnostic',status='diagnostic_only',sequence=seq,
    source_steady_ns=time.monotonic_ns(),result={'total_cost':None})),seq)
  events=[w.poll(),w.poll()];by_stream={e['stream']:e for e in events}
  assert by_stream['progress']['latest_view_eligible'] is True
  assert by_stream['full']['latest_view_eligible'] is False
  assert by_stream['full']['latest_observed_sequence']==9
  assert by_stream['full']['result']=={'total_cost':None}  # retained historical observation
 finally:w.close()


def test_fault_duration_is_explicit_injection_not_cpu_speed(monkeypatch):
 from f1tenth_benchmarks.research.overtaking import staged_cost_process_v2 as module
 calls=[];monkeypatch.setattr(module,'sleep',calls.append)
 cfg=dict(config(),allow_fault_injection=True)
 module._fault({'fault':'overrun'},cfg,'processing_budget_s')
 module._fault({'fault':'stale'},cfg,'processing_budget_s')
 assert calls==[4.,10.]
 with pytest.raises(ValueError,match='fault_injection_disabled'):module._fault({'fault':'overrun'},config(),'processing_budget_s')


@pytest.mark.parametrize('elapsed,age,budget,status',[(2.,5.,'processing_budget_s','diagnostic_only'),(3.,1.,'processing_budget_s','overrun_discarded'),(.5,6.,'processing_budget_s','stale_result_discarded'),(4.,1.,'length_budget_s','overrun_discarded')])
def test_same_soft_budget_contract_without_wallclock_guesses(elapsed,age,budget,status):
 from f1tenth_benchmarks.research.overtaking.staged_cost_process_v2 import _status
 assert _status(elapsed,age,dict(config(),length_budget_s=3.),budget)==status


def test_repeated_plan_cannot_bypass_fault_opt_in():
 w=StagedCostProcessV2(config());w.processes={'length':Alive()};w.ready['length']=True;p,_=case()
 try:
  assert w.submit_plan(p,sequence=0,run_id='x',source_steady_ns=time.monotonic_ns())['accepted']
  answer=w.submit_plan(p,sequence=1,run_id='x',source_steady_ns=time.monotonic_ns(),fault='overrun')
  assert not answer['accepted']and answer['reason']=='fault_injection_disabled'
 finally:w.processes={};w.close()

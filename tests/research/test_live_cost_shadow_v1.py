"""Portable IPC and input checks; native generated integration via explicit CLI."""
import copy,multiprocessing as mp,pickle,time
from pathlib import Path
import pytest
from runtime_cost_test_support_v1 import case,POLICY,PROJECTION
from f1tenth_benchmarks.research.overtaking.live_cost_shadow_v1 import LiveShadowCostProcess,SharedSlot,BoundedBytes,FLAGS
from f1tenth_benchmarks.research.overtaking.realtime_cost_inputs_v1 import _length_key,prepare_runtime_length_cache
from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import evaluate_runtime_cost_core

def config():return dict(max_age_s=2.,processing_budget_s=1.)

def test_depth_one_replaces_pending_owned_bytes():
 slot=SharedSlot.create(mp.get_context('spawn'),1024)
 try:
  source={'source':[1]};payload=pickle.dumps(source);slot.put(payload,0);source['source'][0]=99
  assert pickle.loads(slot.take()[0])=={'source':[1]}
  slot.put(b'old',1);answer=slot.put(b'new',2)
  assert answer['replaced_sequence']==1 and slot.take()[0]==b'new'
  assert slot.take() is None
 finally:slot.close(True)

def test_busy_slot_never_waits():
 slot=SharedSlot.create(mp.get_context('spawn'),1024)
 try:
  slot.spec.lock.acquire()
  assert slot.put(b'hello',0)['reason']=='slot_busy_drop_new'
  assert slot.take() is None
  slot.spec.lock.release()
 finally:slot.close(True)

def test_bounded_payload():
 stream=BoundedBytes(5)
 with pytest.raises(ValueError,match='oversize'):stream.write(b'123456')
 slot=SharedSlot.create(mp.get_context('spawn'),1024)
 try:assert slot.put(b'x'*1025,0)['reason']=='oversize'
 finally:slot.close(True)

@pytest.mark.parametrize('value',[0.,-1.,float('inf'),None])
def test_explicit_positive_age_and_budget(value):
 with pytest.raises(ValueError):LiveShadowCostProcess(dict(config(),max_age_s=value))

def test_worker_unready_does_not_block_or_mutate():
 record,_=case();before=copy.deepcopy(record);worker=LiveShadowCostProcess(config())
 try:
  result=worker.submit(record,lengths=None,sequence=0,run_id='run',source_steady_ns=time.monotonic_ns())
  assert result['reason']=='worker_unavailable' and record==before
 finally:worker.close()

class Alive:
 def is_alive(self):return True

@pytest.mark.parametrize('change,reason',[
 ({'source_steady_ns':1},'stale_source'),({'sequence':-1},'source_sequence_order'),
 ({'run_id':''},'missing_run_id'),({'fault':'crash'},'fault_injection_disabled_or_invalid')])
def test_rejected_submission(change,reason):
 record,_=case();worker=LiveShadowCostProcess(config());worker.ready=True;worker.process=Alive()
 try:
  args=dict(lengths=None,sequence=0,run_id='run',source_steady_ns=time.monotonic_ns());args.update(change)
  assert worker.submit(record,**args)['reason']==reason
 finally:worker.process=None;worker.close()

def test_no_old_plan_length_can_follow_new_source():
 record,ctx=case();old=copy.deepcopy(record['plan_snapshot']);cache=prepare_runtime_length_cache(old,ctx.geometry_id,{1:3.},method='cached_frenet_integral')
 record['plan_snapshot']['source_sim_time_s']+=.1
 assert cache.key!=_length_key(record['plan_snapshot'],ctx.geometry_id)
 output=evaluate_runtime_cost_core(record,ctx,length_cache=cache)
 assert output['options'][0]['length_m'] is None
 assert output['total_cost'] is None

def test_all_flags_observational():
 assert FLAGS==dict(inspection_only=True,planning_allowed=False,formal_comparison_qualified=False)

def test_module_has_no_controller_or_generator_execution():
 import inspect
 from f1tenth_benchmarks.research.overtaking import live_cost_shadow_v1 as module
 text=inspect.getsource(module)
 for forbidden in ('OvertakingSelector(','BudgetedDomainGenerator(','sim.step(','controller.plan('):assert forbidden not in text
 assert 'prepared_geometry_v2' not in text and 'prepared_projection_v2' not in text

def test_real_spawn_invalid_input_and_crash_isolation():
 from tools.run_live_cost_shadow_v1 import config_for
 from f1tenth_benchmarks.research.overtaking.track_data import TrackData
 root=Path(__file__).resolve().parents[2]
 track=TrackData(root/'maps/frenet/new/geometry',root/'maps/new.yaml')
 cfg=config_for(track,'new',5.,1.);cfg['allow_fault_injection']=True
 worker=LiveShadowCostProcess(cfg)
 try:
  worker.start();worker.wait_ready(40.)
  malformed={'source':{'source_control_step':0}}
  worker.submit(malformed,lengths=None,sequence=0,run_id='fault',source_steady_ns=time.monotonic_ns())
  deadline=time.monotonic()+3;event=None
  while time.monotonic()<deadline:
   event=worker.poll()
   if event:break
   time.sleep(.005)
  assert event['status']=='invalid_input' and worker.process.is_alive()
  worker.submit(malformed,lengths=None,sequence=1,run_id='fault',source_steady_ns=time.monotonic_ns(),fault='crash')
  deadline=time.monotonic()+3
  while worker.process.is_alive() and time.monotonic()<deadline:time.sleep(.005)
  assert not worker.process.is_alive()
  assert worker.submit(malformed,lengths=None,sequence=2,run_id='fault',source_steady_ns=time.monotonic_ns())['reason']=='worker_unavailable'
 finally:worker.close()

def test_stale_at_consumer_never_exposes_cost():
 worker=LiveShadowCostProcess(config())
 try:
  worker.output.put(pickle.dumps(dict(kind='diagnostic',status='diagnostic_only',sequence=1,source_steady_ns=1,result={'options':[]})),1)
  result=worker.poll()
  assert result['status']=='stale_at_consumer' and result['result'] is None
 finally:worker.close()

def test_wrong_geometry_revision_refuses_initialization():
 from tools.run_live_cost_shadow_v1 import config_for
 from f1tenth_benchmarks.research.overtaking.track_data import TrackData
 root=Path(__file__).resolve().parents[2];track=TrackData(root/'maps/frenet/new/geometry',root/'maps/new.yaml')
 cfg=config_for(track,'new',5.,1.);cfg['revision']='wrong'
 worker=LiveShadowCostProcess(cfg)
 try:
  worker.start()
  with pytest.raises(RuntimeError,match='geometry_revision_mismatch'):worker.wait_ready(30.)
 finally:worker.close()

def test_worker_submit_failure_is_observational(monkeypatch):
 from f1tenth_benchmarks.research.overtaking.live_cost_shadow_v1 import LiveCostObserver,RolloutDiagnostics
 record={'source':{'source_control_step':0}}
 monkeypatch.setattr(RolloutDiagnostics,'finish_frame',lambda self,*args:record)
 class Broken:
  def submit(self,*args,**kw):raise OSError('worker lost')
 observer=LiveCostObserver(Broken());observer.source_steady_ns=time.monotonic_ns();observer.begin_capture_s=0.
 assert observer.finish_frame()==record
 assert observer.timings[-1]['submit']['reason']=='worker_submit_failed:OSError'


@pytest.mark.parametrize('elapsed,age,status', [
 (2.,5.,'diagnostic_only'),(2.01,1.,'overrun_discarded'),
 (1.,5.01,'stale_result_discarded'),(3.,6.,'overrun_discarded')])
def test_soft_budget_policy_is_cpu_independent(elapsed,age,status):
 from f1tenth_benchmarks.research.overtaking.live_cost_shadow_v1 import completion_status
 assert completion_status(elapsed,age,dict(processing_budget_s=2.,max_age_s=5.))==status


def test_consumer_stale_discards_all_cost_payloads():
 worker=LiveShadowCostProcess(config())
 try:
  worker.output.put(pickle.dumps(dict(kind='diagnostic',status='diagnostic_only',sequence=1,
   source_steady_ns=1,result={'options':[]},length_results={'paths':[]})),1)
  result=worker.poll()
  assert result['result'] is None and result['length_results'] is None
 finally:worker.close()


@pytest.mark.parametrize('fault',['overrun','stale'])
def test_new_faults_require_explicit_opt_in(fault):
 record,_=case();worker=LiveShadowCostProcess(config());worker.ready=True;worker.process=Alive()
 try:
  assert worker.submit(record,lengths=None,sequence=0,run_id='run',source_steady_ns=time.monotonic_ns(),fault=fault)['reason']=='fault_injection_disabled_or_invalid'
 finally:worker.process=None;worker.close()


def test_fault_record_selection_uses_source_and_map(tmp_path):
 import json
 from tools.check_live_shadow_faults_v1 import select_record
 from test_rollout_diagnostics_v1 import rollout
 record,_,_=rollout();geometry_id=record['metadata']['geometry_id'];frame_id=record['metadata']['frame_id']
 later=copy.deepcopy(record);later['source']['source_control_step']+=1
 path=tmp_path/'records.jsonl';path.write_text(json.dumps(later)+'\n'+json.dumps(record)+'\n')
 result=select_record(path,record['source']['source_control_step'],geometry_id,frame_id)
 assert result==record
 with pytest.raises(ValueError,match='geometry_frame'):select_record(path,record['source']['source_control_step'],'another-map',frame_id)
 with pytest.raises(ValueError,match='missing_or_ambiguous'):select_record(path,-999,geometry_id,frame_id)
 path.write_text(json.dumps(record)+'\n'+json.dumps(record)+'\n')
 with pytest.raises(ValueError,match='missing_or_ambiguous'):select_record(path,record['source']['source_control_step'],geometry_id,frame_id)


@pytest.mark.parametrize('map_name,step',[('esp',.001),('new',.005)])
def test_native_domain_builder_is_portable(map_name,step,tmp_path,monkeypatch):
 from types import SimpleNamespace as NS
 from tools import run_live_cost_shadow_v1 as tool
 calls={}
 class Domain:
  def save(self,path):calls['save']=path
 def build(geometry,**kwargs):calls.update(kwargs);return Domain()
 monkeypatch.setattr(tool.MillimetreDomain,'build',build)
 domain,source=tool.load_or_build_domain(NS(geometry=object()),map_name,tmp_path)
 assert calls==dict(step=step,margin=.185,save=tmp_path/'domain')
 assert source=='built_with_native_MillimetreDomain'


def test_esp_external_domain_does_not_silently_accept_5mm(tmp_path,monkeypatch):
 from types import SimpleNamespace as NS
 from tools import run_live_cost_shadow_v1 as tool
 monkeypatch.setattr(tool.MillimetreDomain,'load',lambda *a,**k:NS(step=.005))
 with pytest.raises(ValueError,match='1 mm'):tool.load_or_build_domain(NS(geometry=object()),'esp',tmp_path,tmp_path/'existing')


def test_source_archive_keeps_unknown_git_identity(monkeypatch):
 from tools import run_live_cost_shadow_v1 as tool
 def absent(*a,**k):raise FileNotFoundError('source archive')
 monkeypatch.setattr(tool.subprocess,'check_output',absent)
 assert tool.source_git()['producer_commit'] is None and tool.source_git()['dirty_worktree'] is None


def test_csv_keeps_option_identity_null_and_signed_progress(tmp_path):
 import csv
 from tools.run_live_cost_shadow_v1 import write_cost_csv
 rows=[dict(map='synthetic',run_label='test',source_control_step=1,evaluation_id='a',prediction_group_id='g',candidate_id=1,target_speed_mps=1.,length_m=None,risk_m2_s=0.,progress_m_s=-.5)]
 before=copy.deepcopy(rows);path=tmp_path/'out.csv';write_cost_csv(path,rows)
 values=list(csv.DictReader(path.open()))
 assert values[0]['length_m']=='' and values[0]['risk_m2_s']=='0.0' and values[0]['progress_m_s']=='-0.5'
 assert values[0]['evaluation_id']=='a' and rows==before
 with pytest.raises(FileExistsError):write_cost_csv(path,rows)


def test_fault_protocol_checks_are_portable():
 from tools.check_live_shadow_faults_v1 import protocol_checks
 assert len(protocol_checks())==4

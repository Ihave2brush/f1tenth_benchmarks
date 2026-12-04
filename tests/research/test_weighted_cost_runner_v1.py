"""Portable CLI/output tests; all fake data below is explicitly synthetic."""
from copy import deepcopy
from dataclasses import dataclass
from types import SimpleNamespace as NS
import csv
import json
import sys

import pytest
from f1tenth_benchmarks.research import run_two_car_candidates as runner
from test_fast_cost_selector_v1 import data,policy,native_fixture
from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import (
    select_weighted_fast_cost_v1,finalize_selection_v1)


def weighted_settings():
    return dict(cost_selector='weighted-fast',phase=2,cost_weight_length=.1,cost_weight_risk=.05,
        cost_weight_progress=.85,cost_scale_length_m=3.,cost_scale_risk_m=.2,
        cost_scale_progress_m=1.,cost_clearance_ref_m=.2)


@pytest.mark.parametrize('kind',['missing','phase','weights','scales','reference','unused'])
def test_invalid_api_settings_fail_before_loading_track(kind,monkeypatch,tmp_path):
    def forbidden(*a,**k):raise AssertionError('track was loaded before config validation')
    monkeypatch.setattr(runner,'TrackData',forbidden)
    settings=weighted_settings()
    if kind=='missing':settings['cost_weight_risk']=None
    elif kind=='phase':settings['phase']=1
    elif kind=='weights':settings['cost_weight_risk']=-1.
    elif kind=='scales':settings['cost_scale_length_m']=0.
    elif kind=='reference':settings['cost_clearance_ref_m']=float('nan')
    else:settings['cost_selector']='native'
    with pytest.raises((ValueError,TypeError)):runner.run(tmp_path/'output',**settings)
    assert not(tmp_path/'output').exists()


def test_cli_defaults_native_and_preserves_three_maps(monkeypatch,capsys):
    captured={}
    monkeypatch.setattr(runner,'run',lambda **kwargs:captured.update(kwargs)or{})
    for name in ('esp','my_map','new'):
        monkeypatch.setattr(sys,'argv',['runner','--output','unused','--map',name])
        runner.main();assert captured['cost_selector']=='native'and captured['map_name']==name
    capsys.readouterr()


@pytest.mark.parametrize('args',[
    ['--cost-selector','weighted-fast'],
    ['--cost-selector','weighted-fast','--phase','1'],
    ['--cost-weight-risk','-1'],
])
def test_cli_rejects_invalid_before_running(args,monkeypatch,tmp_path):
    def forbidden(*a,**k):raise AssertionError('run called for invalid CLI')
    monkeypatch.setattr(runner,'run',forbidden)
    monkeypatch.setattr(sys,'argv',['runner','--output',str(tmp_path/'bad')]+args)
    with pytest.raises(SystemExit)as error:runner.main()
    assert error.value.code==2


def test_cli_explicit_weights_are_passed(monkeypatch,capsys):
    captured={};monkeypatch.setattr(runner,'run',lambda **kw:captured.update(kw)or{})
    args=['runner','--output','unused','--phase','2','--cost-selector','weighted-fast']
    for name,value in [('weight-length','.1'),('weight-risk','.05'),('weight-progress','.85'),
                       ('scale-length-m','3'),('scale-risk-m','.2'),('scale-progress-m','1'),('clearance-ref-m','.2')]:
        args+=['--cost-'+name,value]
    monkeypatch.setattr(sys,'argv',args);runner.main();capsys.readouterr()
    assert captured['cost_weight_progress']==.85


def fake_runner(monkeypatch):
    @dataclass
    class Config:
        control_dt_s:float=.1
    class FakeEnv:
        last=None
        def __init__(self,*a,cost_policy=None,**kw):
            FakeEnv.last=self;self.policy=cost_policy;self.steps=0;self.config=Config();self.last_cost_selection=None
            self.sim=NS(params=NS(timestep=.01),cars=[NS(integration_substeps=1)])
            self.selector=NS(completed_passes=0);self.generator=NS(lateral_inset_m=.12);self.raceline=None
        def frame(self):
            return dict(time_s=self.steps*.1,terminal_reason=None,events=[],
                ego_state=dict(frenet={'s_unwrapped':self.steps*.1}),
                lead_state=dict(frenet={'s_unwrapped':self.steps*.1+1.2}))
        def reset(self):return self.frame()
        def step(self):
            pool,features,source=data();source.update(source_control_step=self.steps,source_sim_time_s=self.steps*.1)
            choice=5
            if self.policy:
                result=select_weighted_fast_cost_v1(pool,features,self.policy,pool[1],source=source,pool_id='synthetic:'+str(self.steps))
                result.update(native_options=pool,feature_rows=features,timing=dict(guard_view_s=.0001,
                    fast_features_s=.0002,ranking_s=.0001,cost_total_s=.0004))
                choice=result['pool_returned_option']['candidate_id']
                self.last_cost_selection=finalize_selection_v1([result],source,self.policy,choice,1.2,'pass',result_ready_s=.01,native_rollout_s=.005)
            self.steps+=1
            return dict(plan=dict(plan_id=self.steps-1,wall_time_s=.001,sampled_valid_count=2),
                selected_candidate_id=choice,selection_reason='pass',cycle_wall_time_s=.01,
                ego_control=dict(fallback_used=False),decision=dict(mode='pass',wall_time_s=.007,completed_passes=0)),self.frame()
    monkeypatch.setattr(runner,'TrackData',lambda *a:object())
    monkeypatch.setattr(runner,'load_parameter_file',lambda *a:NS(vehicle_width=.3))
    monkeypatch.setattr(runner,'_load_domain',lambda *a:(NS(metadata={'source_fingerprint':'synthetic'}),a[3]/'existing'))
    monkeypatch.setattr(runner,'TwoCarOvertakingEnv',FakeEnv)
    monkeypatch.setattr(runner,'_preview',lambda *a:None)
    original=runner._json_safe
    def after_loop(value):
        assert FakeEnv.last.steps==2,'JSON serialization occurred in simulation loop'
        return original(value)
    monkeypatch.setattr(runner,'_json_safe',after_loop)
    return FakeEnv


def test_weighted_runner_outputs_and_post_loop_serialization(monkeypatch,tmp_path):
    fake=fake_runner(monkeypatch);out=tmp_path/'new-run'
    report=runner.run(out,map_name='new',seconds=.2,**weighted_settings())
    assert report['steps']==2 and report['weighted_cost']['source_count']==2
    raw=json.loads((out/'frames.json').read_text());assert all('cost_selection'not in frame for frame in raw)
    payload=json.loads((out/'cost_selection.json').read_text());assert len(payload['sources'])==2
    assert payload['sources'][0]['cost_pool_recommendation']['candidate_id']==1
    with (out/'cost_selection.csv').open()as stream:rows=list(csv.DictReader(stream))
    assert len(rows)==4 and all(row['executed_candidate_id']=='1'for row in rows)
    assert any(float(row['normalized_progress'])<0 for row in rows)
    timing=json.loads((out/'cost_timing.json').read_text());assert timing['stages']['full_cycle_s']['n']==2
    with pytest.raises(FileExistsError):runner.run(out,map_name='new',seconds=.2,**weighted_settings())


def test_native_runner_does_not_construct_cost_or_write_cost_files(monkeypatch,tmp_path):
    fake_runner(monkeypatch);out=tmp_path/'native'
    result=runner.run(out,map_name='esp',phase=2,seconds=.2)
    assert 'weighted_cost'not in result
    assert not(out/'cost_selection.json').exists()
    assert not(out/'cost_selection.csv').exists()


def test_csv_keeps_null_cost_for_unsafe_and_for_source_without_pool():
    pool,features,source=data();pool[0]['safe']=False;features[0]['native_safe']=False
    trace=select_weighted_fast_cost_v1(pool,features,policy(),pool[1],source=source,pool_id='p')
    trace.update(native_options=pool,feature_rows=features)
    result=finalize_selection_v1([trace],source,policy(),5,1.2,'pass')
    rows=list(csv.DictReader(__import__('io').StringIO(runner._weighted_csv([result]))))
    unsafe=next(row for row in rows if row['candidate_id']=='1')
    assert unsafe['total_cost']==''and unsafe['rank']==''and unsafe['native_safe']=='False'
    empty=finalize_selection_v1([],source,policy(),3,1.2,'cruise')
    row=list(csv.DictReader(__import__('io').StringIO(runner._weighted_csv([empty]))))[0]
    assert row['row_kind']=='source_without_side_pool'and row['total_cost']==''and row['candidate_id']==''


def test_enabled_native_pool_does_no_json_hash_git_or_file_io(monkeypatch):
    import builtins,hashlib
    from pathlib import Path
    selector,plan,ego,lead,_=native_fixture('progress')
    def forbidden(*a,**k):raise AssertionError('forbidden cost hot-path operation')
    monkeypatch.setattr(builtins,'open',forbidden);monkeypatch.setattr(Path,'open',forbidden)
    monkeypatch.setattr(json,'dumps',forbidden);monkeypatch.setattr(hashlib,'sha256',forbidden)
    monkeypatch.setattr(__import__('subprocess'),'check_output',forbidden)
    assert selector(plan,ego,lead)['selected_candidate_id']==1

# Opt-in real native test: matching domains must be explicitly supplied. Not a CI
# dependency, no silent skip, no generation/physics replacement.
import os as _os
if _os.environ.get('WEIGHTED_RUN_NATIVE')=='1':
    @pytest.mark.parametrize('map_name',['esp','new'])
    def test_actual_native_fixed_source_three_policies(map_name):
        from f1tenth_benchmarks.research.overtaking.track_data import TrackData
        from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain
        from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv
        from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import WeightedFastCostPolicyV1
        key='WEIGHTED_DOMAIN_'+map_name.upper()
        if not _os.environ.get(key):pytest.fail('supply matching existing domain: '+key)
        track=TrackData('maps/frenet/'+map_name+'/geometry','maps/'+map_name+'.yaml')
        domain=MillimetreDomain.load(_os.environ[key],track.geometry,
            expected_margin=runner.load_parameter_file('simulator_params').vehicle_width/2+.05)
        kwargs=dict(ego_speed=1.2,lead_speed=.75,gap=1.2,phase=2,
                    original_esp_control=map_name=='esp',rolling_start=True)
        producer=TwoCarOvertakingEnv(track,domain,**kwargs);producer.reset()
        transition,_=producer.step();plan=deepcopy(transition['plan']);before=deepcopy(plan)
        pools=[]
        for weights in (None,(.1,.75,.15),(.1,.05,.85)):
            p=WeightedFastCostPolicyV1(weights,(3.,.2,1.),.2)if weights else None
            env=TwoCarOvertakingEnv(track,domain,**kwargs,cost_policy=p)
            env.reset();env._make_plan=lambda *args:deepcopy(plan)
            t,frame=env.step();assert t['plan']==plan
            options=t['costs']['options'];pools.append(options)
            if p:
                s=env.last_cost_selection;assert not s['cost_fallback']
                assert s['executed_candidate_id']==t['selected_candidate_id']
                for pool in s['pools']:
                    for ranked in pool['ranking']:
                        assert ranked['native_safe']is True and ranked['evaluation_complete']is True
                        expected=sum(ranked['raw_features'][k]/scale*w for k,scale,w in zip(
                            ('fast_length_m','fast_min_clearance_shortfall_m','fast_native_progress_cost_m'),p.scales_m,p.weights))
                        assert ranked['total_cost']==pytest.approx(expected,rel=1e-12,abs=1e-12)
            else:assert env.last_cost_selection is None
        assert pools[0]==pools[1]==pools[2]  # same native rollout options/order, no new evaluations
        assert plan==before

@pytest.mark.parametrize('enabled',[False,True])
def test_successful_raceline_has_common_step_timing_and_unchanged_action(enabled,monkeypatch):
    import numpy as np
    from f1tenth_benchmarks.research.overtaking import two_car_env as module
    clock=[10.];monkeypatch.setattr(module,'perf_counter',lambda:clock[0])
    env=object.__new__(module.TwoCarOvertakingEnv)
    ego=dict(control_step=0,sim_time_s=0.,pose=[0.,0.,0.]);lead=dict(delta_s_local_m=5.)
    env.frame=dict(terminal_reason=None,ego_state=ego,lead_state=lead)
    env.option_summary=None;env.cost_policy=policy()if enabled else None;env.control_step=0
    env.raceline=NS(encounter_m=2.);env.encounter_active=False;env.raceline_candidates=False
    executed=[];pp=NS(path=np.array([[0.,0.],[1.,0.]]))
    def race(*args):clock[0]+=.2;return pp,1.,[],dict(mode='raceline')
    env.selector=NS(try_raceline=race,cost_source_context={},record_cost_execution=executed.append)
    def physics(*args):clock[0]+=.3;return {},[[0.,1.]],{},[]
    env._step_with_steering_updates=physics;env._observe=lambda obs:{'done':True}
    transition,frame=env.step()
    assert transition['actions']==[[0.,1.]]and frame=={'done':True}
    if enabled:
        timing=env.last_cost_selection['timing']
        assert timing['source_to_selection_ready_s']==pytest.approx(.2)
        assert timing['full_step_s']==pytest.approx(.5)
        assert timing['full_step_s']>=timing['source_to_selection_ready_s']>=0.
        assert len(executed)==1
    else:assert env.last_cost_selection is None and not executed


def test_switch_margin_cli_and_csv(monkeypatch,capsys):
    captured={};monkeypatch.setattr(runner,'run',lambda **kw:captured.update(kw)or{})
    args=['runner','--output','unused','--phase','2','--cost-selector','weighted-fast']
    for name,value in [('weight-length','.1'),('weight-risk','.05'),('weight-progress','.85'),
                       ('scale-length-m','3'),('scale-risk-m','.2'),('scale-progress-m','1'),
                       ('clearance-ref-m','.2'),('switch-margin','.0625')]:args+=['--cost-'+name,value]
    monkeypatch.setattr(sys,'argv',args);runner.main();capsys.readouterr()
    assert captured['cost_switch_margin']==.0625
    with pytest.raises(ValueError):runner._weighted_policy('native',2,(None,)*3,(None,)*3,None,.1)
    pool,rows,source=data();p=policy(switch_margin=.0625)
    result=select_weighted_fast_cost_v1(pool,rows,p,pool[1],source=source,pool_id='p')
    result.update(native_options=pool,feature_rows=rows)
    finalized=finalize_selection_v1([result],source,p,5,1.2,'pass')
    json.dumps(finalized,allow_nan=False)
    output=list(csv.DictReader(runner._weighted_csv([finalized]).splitlines()))
    assert all(float(row['switch_margin'])==.0625 for row in output)
    assert all('hysteresis_reason'in row and'raw_cost_winner'in row for row in output)


def test_controller_fallback_does_not_arm_execution_history():
    from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv
    called=[];env=object.__new__(TwoCarOvertakingEnv)
    env.selector=NS(record_cost_execution=called.append)
    selection={'timing':{}}
    from time import perf_counter
    env._finalize_cost_step(selection,perf_counter(),0.,control_valid=False)
    assert called==[None]


def test_reset_abort_also_clears_executed_history(monkeypatch):
    from f1tenth_benchmarks.research.overtaking import two_car_env as module
    from test_fast_cost_selector_v1 import consecutive_fixture
    selector,plan,progress,call,counts,ids=consecutive_fixture();call(0)
    assert selector._cost_previous_execution is not None
    def fail(*a,**k):raise RuntimeError('synthetic reset abort')
    monkeypatch.setattr(module,'CoreLapTracker',fail)
    env=NS(cost_policy=selector.cost_policy,selector=selector,option_summary=None,
        vehicle=NS(max_speed=1.2),start_s=[0.,1.],geometry=None,track=NS(control_path=None))
    with pytest.raises(RuntimeError,match='synthetic reset abort'):module.TwoCarOvertakingEnv.reset(env)
    assert selector._cost_previous_execution is None

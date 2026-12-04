"""Synthetic summary joins and strict same-condition feature sets."""
from copy import deepcopy
import json
import numpy as np
import pytest
from test_fast_cost_v1 import batch,context
from test_native_option_summary_v1 import setup,PP,states
from f1tenth_benchmarks.research.overtaking.fast_cost_summary_adapter_v1 import evaluate_native_summary_fast_costs


def fixture():
    selector,recorder=setup();s=selector.option_summary;b=batch()
    s.bind_context(map_id='synthetic',geometry_id='g',geometry_revision='r',frame_id='map')
    s.begin_source(*states());s.attach_plan(b['plan']);times=np.array([0.,.05,.1]);poses=np.tile([5.,0.,0.],(3,1));g=s.begin_group('candidates',times,poses,.7)
    native=[]
    for cid in (1,5):
        s.begin_option(g,cid,1.,path_type='state_matched_trajectory')
        result=selector._rollout(PP(),1.,[selector.body.centres(p)for p in poses],.7,times)
        s.finish_option(result);native.append(dict(candidate_id=cid,target_speed_mps=1.,**result))
    s.finish_source();summary=s.snapshot();return summary,b['plan'],native,{k:summary['source'][k]for k in ('run_id','map_id','geometry_id','geometry_revision','frame_id','source_control_step','source_sim_time_s','source_pose')}


def evaluate(args):return evaluate_native_summary_fast_costs(*args[:3],expected_source=args[3],domain=context(),clearance_ref_m=.2)


def test_two_candidates_one_real_prediction_call_and_owned_inputs():
    args=fixture();before=deepcopy(args);r=evaluate(args)
    assert not r['adapter']['errors']and len(r['comparison_sets'])==1
    assert len(r['comparison_sets'][0]['evaluation_ids'])==2
    assert all(o['fast_length_m']==3. and o['length_method']=='native_pp_polyline_m'for o in r['results'][0]['options'])
    assert args==before;json.dumps(r,allow_nan=False)
    assert r['total_cost']is None and not r['planning_allowed']and not r['formal_comparison_qualified']


@pytest.mark.parametrize('kind',['source','time','geometry','frame','run','group','grid','complete','partial','unsafe','unknown','duplicate','native_order','plan_semantics','plan_id','pp_identity'])
def test_inconsistent_or_ineligible_not_a_comparison_set(kind):
    args=list(fixture());s,p,n,e=args
    if kind in ('source','time','geometry','frame','run'):
        key={'source':'source_control_step','time':'source_sim_time_s','geometry':'geometry_id','frame':'frame_id','run':'run_id'}[kind];e[key]='wrong'
    elif kind=='group':s['groups']=[]
    elif kind=='grid':s['groups'][0]['requested_sample_times_s']=[0.,.1,.05]
    elif kind=='complete':s['options'][0]['checked_end_s']=.05
    elif kind=='partial':s['options'][0].update(evaluation_complete=False,checked_end_s=.05,partial=True)
    elif kind=='unsafe':s['options'][0].update(native_safe=False,native_reason='pair');n[0].update(safe=False,reason='pair')
    elif kind=='unknown':s['options'][0]['native_safe']=None;n[0]['safe']=None
    elif kind=='duplicate':s['options'][1]['evaluation_id']=s['options'][0]['evaluation_id']
    elif kind=='native_order':n.reverse()
    elif kind=='plan_semantics':p['paths'][0]['path_type']='reference_centerline'
    elif kind=='plan_id':p['plan_id']=99
    else:s['paths'][0]['candidate_id']=2
    r=evaluate(args);assert not r['comparison_sets']


def test_missing_pp_length_uses_existing_grid_proxy():
    args=list(fixture());args[0]['paths']=[];r=evaluate(args)
    assert len(r['comparison_sets'])==1
    assert all(o['length_method']=='offline_curvature_trapezoid_proxy_m'for o in r['results'][0]['options'])


def test_reference_only_not_upgraded():
    args=list(fixture());s,p,n,e=args
    s['options'][0].update(candidate_id=3,path_type='reference_centerline',reference_only=True)
    s['paths'][0].update(candidate_id=3,reference_only=True);n[0]['candidate_id']=3
    r=evaluate(args);assert not r['comparison_sets']and r['results'][0]['options'][0]['reference_only']


def test_equal_T_different_actual_groups_remain_separate():
    args=list(fixture());s,p,n,e=args;g=deepcopy(s['groups'][0]);g['prediction_group_id']+=':other';g['requested_time_grid_id']=g['prediction_group_id']+':grid';s['groups'].append(g)
    s['options'][1].update(prediction_group_id=g['prediction_group_id'],requested_time_grid_id=g['requested_time_grid_id'])
    r=evaluate(args);assert len(r['results'])==2 and not r['comparison_sets']


def test_different_horizons_never_combined():
    args=list(fixture());s,p,n,e=args;g=deepcopy(s['groups'][0]);g.update(prediction_group_id=g['prediction_group_id']+':long',requested_time_grid_id=g['prediction_group_id']+':long:grid',requested_sample_times_s=[0.,.05,.1,.15],requested_horizon_s=.15,lead_prediction_count=4);s['groups'].append(g)
    s['options'][1].update(prediction_group_id=g['prediction_group_id'],requested_time_grid_id=g['requested_time_grid_id'],checked_sample_count=4,checked_end_s=.15)
    r=evaluate(args);assert len(r['results'])==2 and not r['comparison_sets']


def test_missing_time_grid_is_unknown_not_crash():
    args=list(fixture());args[0]['groups'][0]['requested_sample_times_s']=[]
    assert not evaluate(args)['comparison_sets']


def test_conflicting_same_candidate_pp_identity_not_shared_across_speeds():
    args=list(fixture());s,p,n,e=args
    s['options'][1]['candidate_id']=1;n[1]['candidate_id']=1
    s['options'][1]['target_speed_mps']=.8;n[1]['target_speed_mps']=.8
    s['paths'][1]['candidate_id']=1;s['paths'][1]['polyline_length_m']=4.
    r=evaluate(args);assert not r['comparison_sets']
    assert all(o['comparison_status']=='not_comparable'for o in r['results'][0]['options'])



@pytest.mark.parametrize('kind',['invalid','unknown_validity','raw_recorder','unavailable','failure_reason','source_none',
    'malformed_groups','malformed_options','duplicate_group','missing_path_id','unsafe_flags','source_epoch',
    'bad_grid_type','group_plan','group_kind'])
def test_guarded_api_contract_failures_do_not_produce_comparison(kind,monkeypatch):
    args=list(fixture());s=args[0]
    if kind=='invalid':s['summary_valid']=False
    elif kind=='unknown_validity':s['summary_valid']=None
    elif kind=='raw_recorder':s.pop('summary_valid');s.pop('observer_status')
    elif kind=='unavailable':s['observer_status']='unavailable'
    elif kind=='failure_reason':s['observer_failure_reason']='snapshot:RuntimeError'
    elif kind=='source_none':s['source']=None
    elif kind=='malformed_groups':s['groups']=None
    elif kind=='malformed_options':s['options']=[None]
    elif kind=='duplicate_group':s['groups'].append(deepcopy(s['groups'][0]))
    elif kind=='missing_path_id':s['paths'][0].pop('path_id')
    elif kind=='unsafe_flags':s['planning_allowed']=True
    elif kind=='source_epoch':s['source']['source_epoch']=None
    elif kind=='bad_grid_type':s['groups'][0]['requested_sample_times_s']=.1
    elif kind=='group_plan':s['groups'][0]['source_plan_id']='other'
    elif kind=='group_kind':s['groups'][0]['kind']='raceline'
    before=deepcopy(args);out=evaluate(args)
    assert not out['comparison_sets']and out['total_cost']is None
    assert args==before
    if kind in ('invalid','unknown_validity','raw_recorder','unavailable','failure_reason','source_none'):
        assert not out['results']and out['adapter']['errors']


@pytest.mark.parametrize('callback',['begin_source','begin_group','begin_option','complete_rollout','finish_option','finish_source','snapshot'])
def test_real_guard_fault_delivery_is_not_accepted(callback):
    from test_native_option_summary_v1 import guarded_cycle,failing_observer
    g,unavailable=guarded_cycle(failing_observer(callback))
    args=list(fixture());args[0]=unavailable
    out=evaluate(args)
    assert out['adapter']['errors']==['guarded_summary_invalid_or_unavailable']
    assert out['results']==[]and out['comparison_sets']==[]
    assert out['formal_comparison_qualified']is False


def test_lifetime_observer_failure_counter_does_not_reject_a_recovered_source():
    args=list(fixture());args[0]['observer_failures_total']=7
    args[0]['observer_failures_by_callback']={'begin_option':7}
    assert len(evaluate(args)['comparison_sets'])==1


def test_option_index_remains_native_global_index_across_groups():
    args=list(fixture());s,p,n,e=args
    second=deepcopy(s['groups'][0]);second['prediction_group_id']+=':other';second['requested_time_grid_id']=second['prediction_group_id']+':grid';s['groups'].append(second)
    s['options'][1].update(prediction_group_id=second['prediction_group_id'],requested_time_grid_id=second['requested_time_grid_id'])
    out=evaluate(args);rows=[o for b in out['results']for o in b['options']]
    assert [r['option_index']for r in rows]==[0,1]
    assert [r['evaluation_id']for r in rows]==[r['evaluation_id']for r in s['options']]
    assert len(out['results'])==2 and not out['comparison_sets']


def test_same_pp_different_speed_retains_independent_risk_progress_and_reuses_length():
    args=list(fixture());s,p,n,e=args
    s['options'][1].update(candidate_id=1,path_id=s['options'][0]['path_id'],target_speed_mps=.8,
        min_pair_clearance_m=.4,relative_s_progress_m=-.2)
    n[1].update(candidate_id=1,target_speed_mps=.8,min_pair_clearance_m=.4,relative_s_progress_m=-.2)
    # Explicit synthetic diagnostic values to exercise two distinct shortfalls.
    s['options'][0]['min_pair_clearance_m']=.15;n[0]['min_pair_clearance_m']=.15
    out=evaluate(args);b=out['results'][0];a,c=b['options']
    assert b['length_evaluations']==1 and a['fast_length_m']==c['fast_length_m']
    assert a['fast_min_clearance_shortfall_m']!=c['fast_min_clearance_shortfall_m']
    assert c['fast_native_progress_cost_m']==.2
    assert len(out['comparison_sets'])==1


def test_partial_and_static_keep_raw_native_status_without_upgrading():
    args=list(fixture());s,p,n,e=args
    s['options'][0].update(evaluation_complete=False,partial=True,checked_end_s=.05,checked_sample_count=2,termination_reason='lookahead_unavailable')
    n[0].update(safe=False,reason='lookahead_unavailable');s['options'][0].update(native_safe=False,native_reason='lookahead_unavailable')
    s['options'][1].update(rollout_attempted=False,evaluation_complete=False,checked_start_s=None,checked_end_s=None,checked_sample_count=0,termination_reason='not_run:static_rejection',native_safe=False,native_reason='static_rejection',min_pair_clearance_m=None,relative_s_progress_m=None,path_id=None)
    n[1].update(safe=False,reason='static_rejection',min_pair_clearance_m=None,relative_s_progress_m=None)
    out=evaluate(args);rows=out['results'][0]['options']
    assert [r['native_reason']for r in rows]==['lookahead_unavailable','static_rejection']
    assert not out['comparison_sets']and all(r['comparison_status']=='not_comparable'for r in rows)
    assert rows[1]['fast_min_clearance_shortfall_m']is None and rows[1]['fast_native_progress_cost_m']is None


def test_raceline_before_plan_does_not_manufacture_a_candidate_or_plan():
    from test_native_option_summary_v1 import setup,states,PP
    selector,r=setup();g=selector.option_summary
    g.bind_context(map_id='synthetic',geometry_id='g',geometry_revision='r',frame_id='map');ego,lead=states();g.begin_source(ego,lead)
    from types import SimpleNamespace
    _,_,options,_=selector.try_raceline(SimpleNamespace(local_plan=lambda *a:(PP(),1.2)),ego,lead)
    g.finish_source();s=g.snapshot();e={k:s['source'][k]for k in ('run_id','map_id','geometry_id','geometry_revision','frame_id','source_control_step','source_sim_time_s','source_pose')}
    assert s['options']and all('candidate_id'in o and o['candidate_id']is None for o in s['options'])
    out=evaluate_native_summary_fast_costs(s,None,options,expected_source=e,domain=context(),clearance_ref_m=.2)
    assert not out['adapter']['errors']and not out['comparison_sets']
    assert all(r['candidate_id']is None and r['reference_only']for b in out['results']for r in b['options'])
    assert all(b['source']['plan_id']is None for b in out['adapter']['batches'])



@pytest.mark.parametrize('field',['prediction_group_id','path_id','source_plan_id','option_index','candidate_id'])
def test_malformed_identity_is_rejected_without_throwing(field):
    args=list(fixture());args[0]['options'][0][field]=[]
    r=evaluate(args)
    assert r['adapter']['errors']and not r['results']and not r['comparison_sets']


def test_invalid_expected_pose_does_not_trigger_numpy_ambiguous_comparison():
    args=list(fixture());args[3]['source_pose']=np.array([0.,0.,0.])
    r=evaluate(args);assert r['adapter']['errors']and not r['comparison_sets']


# Reuse PR A's public native acceptance fixture; no copied research harness.
import os as _os
if _os.environ.get('FAST_COST_RUN_NATIVE') == '1':
    @pytest.mark.parametrize('map_name',['esp','new'])
    def test_fast_native_guarded_summary_parity(map_name,monkeypatch,tmp_path):
        if _os.environ.get('NATIVE_SUMMARY_RUN_NATIVE')!='1':
            pytest.fail('enable NATIVE_SUMMARY_RUN_NATIVE=1 as well as FAST_COST_RUN_NATIVE=1')
        from pathlib import Path
        import time,json,tracemalloc
        try:
            import resource
        except ImportError:
            resource=None
        from test_native_option_summary_v1 import test_native_fixed_plan_acceptance as run_summary_acceptance
        from f1tenth_benchmarks.research.overtaking import two_car_env as env_module
        from f1tenth_benchmarks.research.overtaking import millimetre_domain as domain_module
        from f1tenth_benchmarks.research.overtaking import fast_cost_v1 as core
        from f1tenth_benchmarks.research.overtaking import fast_cost_summary_adapter_v1 as adapter
        from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import NativeOptionSummaryV1
        OriginalEnv=env_module.TwoCarOvertakingEnv
        output=Path(_os.environ.get('FAST_COST_REPORT_DIR',str(tmp_path))).expanduser().resolve()
        output.mkdir(parents=True,exist_ok=True)
        monkeypatch.setenv('NATIVE_SUMMARY_REPORT_DIR',str(output/'summary_proof'))
        active=[None];risk_first=[False];startup=[];contexts={};records=[];native_resources=[]
        original_load=domain_module.MillimetreDomain.load
        def load(*args,**kwargs):
            start=time.perf_counter();value=original_load(*args,**kwargs)
            startup.append(dict(component='domain_load',seconds=time.perf_counter()-start))
            return value
        monkeypatch.setattr(domain_module.MillimetreDomain,'load',load)
        def measure(module,name,label):
            fn=getattr(module,name)
            def wrapped(*args,**kwargs):
                start=time.perf_counter()
                if label=='core_batch':risk_first[0]=True
                value=None
                try:
                    value=fn(*args,**kwargs)
                    return value
                finally:
                    if active[0]is not None:
                        kind=label
                        if label=='risk'and risk_first[0]:kind='risk_validation';risk_first[0]=False
                        elapsed=time.perf_counter()-start
                        active[0].setdefault(kind,[]).append(elapsed)
                        if label=='length'and isinstance(value,tuple):
                            active[0].setdefault('length_method:'+value[1],[]).append(elapsed)
            monkeypatch.setattr(module,name,wrapped)
        measure(adapter,'adapt_native_option_summary','adapter')
        measure(adapter,'evaluate_fast_cost_features','core_batch')
        measure(core,'fast_path_length','length')
        measure(core,'fast_risk','risk')
        measure(core,'fast_progress','progress')
        class CostEnv(OriginalEnv):
            def __init__(self,track,domain,*args,**kwargs):
                super().__init__(track,domain,*args,**kwargs)
                if not native_resources:native_resources.append((track,domain))
                self._fast_context=None
                if self.option_summary is not None:
                    key=(track.geometry.geometry_id,track.provenance['manifest_sha256'],id(domain))
                    if key not in contexts:
                        start=time.perf_counter()
                        contexts[key]=core.FastDomainContext.from_domain(domain,geometry_id=track.geometry.geometry_id,
                            geometry_revision=track.provenance['manifest_sha256'])
                        startup.append(dict(component='fast_context',seconds=time.perf_counter()-start,
                            array_bytes=contexts[key].sites.nbytes+contexts[key].curvature.nbytes))
                    self._fast_context=contexts[key]
            def step(self):
                begin=time.perf_counter();cpu=time.process_time();capture_start=time.perf_counter()
                expected=None;mode='baseline' if '_make_plan' in self.__dict__ else 'fresh'
                if self.option_summary is not None:
                    source=self.frame['ego_state'];run=self.option_summary.observer.run_id
                    mode=run.rsplit(':',1)[-1]
                    expected=dict(run_id=run,map_id=self.track.manifest['map_id'],
                        geometry_id=self.geometry.geometry_id,geometry_revision=self.track.provenance['manifest_sha256'],
                        frame_id=self.track.manifest['frame_id'],source_control_step=source['control_step'],
                        source_sim_time_s=source['sim_time_s'],source_pose=list(source['pose']))
                capture_s=time.perf_counter()-capture_start
                start=time.perf_counter();transition,frame=super().step();native_s=time.perf_counter()-start
                snap=None;out=None;extract_s=None;batch_s=None;cost_s=None;components={}
                if self.option_summary is not None:
                    cost_start=time.perf_counter();start=time.perf_counter()
                    snap=self.option_summary.snapshot();extract_s=time.perf_counter()-start
                    active[0]=components
                    try:
                        start=time.perf_counter()
                        out=adapter.evaluate_native_summary_fast_costs(snap,transition['plan'],transition['costs']['options'],
                            expected_source=expected,domain=self._fast_context,clearance_ref_m=.20)
                        batch_s=time.perf_counter()-start
                    finally:active[0]=None
                    cost_s=time.perf_counter()-cost_start
                    if mode=='fault':
                        assert out['adapter']['errors']and out['results']==out['comparison_sets']==[]
                    else:
                        assert not out['adapter']['errors']
                        native=transition['costs']['options']
                        rows=[o for b in out['results']for o in b['options']]
                        assert len(rows)==len(native)
                        for row in rows:
                            n=native[row['option_index']]
                            assert (row['candidate_id'],row['target_speed_mps'],row['native_safe'],row['native_reason'])==(n['candidate_id'],n['target_speed_mps'],n['safe'],n.get('reason'))
                            assert row['total_cost']is None and not row['formal_comparison_qualified']
                            if not row['evaluation_complete']or n['safe']is not True or row['reference_only']:
                                assert row['comparison_status']=='not_comparable'
                e2e_s=time.perf_counter()-begin;cpu_s=time.process_time()-cpu
                records.append(dict(mode=mode,source=expected,native_s=native_s,capture_s=capture_s,
                    extraction_s=extract_s,fast_batch_s=batch_s,cost_pipeline_s=cost_s,entry_to_result_s=e2e_s,
                    process_cpu_s=cpu_s,component_call_times_s=components,
                    selected_candidate_id=transition['selected_candidate_id'],native_options=transition['costs']['options'],
                    summary=snap,features=out))
                return transition,frame
        monkeypatch.setattr(env_module,'TwoCarOvertakingEnv',CostEnv)
        # A's assertions verify the original native transitions/actions/physics in
        # the presence of this synchronous, observation-only post-step cost call.
        run_summary_acceptance(map_name,monkeypatch,tmp_path/'a')
        def clean(v):
            if isinstance(v,np.ndarray):return clean(v.tolist())
            if isinstance(v,np.generic):return clean(v.item())
            if isinstance(v,dict):return {k:clean(x)for k,x in v.items()}
            if isinstance(v,(tuple,list)):return [clean(x)for x in v]
            return v
        def stats(values):
            a=np.asarray(values)*1000.
            return dict(n=len(a),median_ms=float(np.median(a)),p95_ms=float(np.percentile(a,95)),
                p99_ms=float(np.percentile(a,99)),max_ms=float(max(a)))if len(a)else None
        # Also exercise genuinely new Plan + rollout + cost in one live call.
        # Only two extra steps per map; paired control uses those exact Plans.
        track,domain=native_resources[0]
        kwargs=dict(ego_speed=1.2,lead_speed=.75,gap=1.2,ego_start_s=0.,phase=2,
                    original_esp_control=map_name=='esp',rolling_start=True)
        live=CostEnv(track,domain,option_summary=NativeOptionSummaryV1(map_name+':extra:fresh_cost'),**kwargs)
        reference=OriginalEnv(track,domain,**kwargs);live.reset();reference.reset()
        def stripped(v):
            if isinstance(v,dict):return {k:stripped(x)for k,x in v.items()if k not in ('wall_time_s','cycle_wall_time_s')}
            if isinstance(v,list):return [stripped(x)for x in v]
            return v
        extra_parity=0
        for i in range(2):
            if live.frame['terminal_reason']is not None:break
            t,f=live.step();plan=deepcopy(t['plan']);reference._make_plan=lambda *a,p=plan,**k:deepcopy(p)
            rt,rf=reference.step()
            assert stripped(clean(t))==stripped(clean(rt))and clean(f)==clean(rf)
            for a,b in zip(live.sim.cars,reference.sim.cars):
                assert np.array_equal(a.state,b.state)and np.array_equal(a.steer_buffer,b.steer_buffer)
            assert live.sim.physics_tick==reference.sim.physics_tick
            assert np.array_equal(live.held_actions,reference.held_actions)
            extra_parity+=1
        assert extra_parity>0
        metrics={}
        for mode in ('fresh','fresh_cost','baseline','summary','fault'):
            rows=[r for r in records if r['mode']==mode]
            metrics[mode]={k:stats([r[k]for r in rows if r[k]is not None])for k in
                ('native_s','capture_s','extraction_s','fast_batch_s','cost_pipeline_s','entry_to_result_s','process_cpu_s')}
        calls={name:stats([t for r in records if r['mode']=='summary'for t in r['component_call_times_s'].get(name,[])])for name in
            ('adapter','core_batch','length','risk','progress','risk_validation')}
        # One separately instrumented pure-data replay, not part of live timings.
        sample=next(r for r in records if r['mode']=='summary'and r['features']['adapter']['batches'])
        batch_plan=sample['features']['adapter']['batches'][0]['plan']
        tracemalloc.start()
        memory_result=adapter.evaluate_native_summary_fast_costs(sample['summary'],batch_plan,sample['native_options'],
            expected_source=sample['source'],domain=live._fast_context,clearance_ref_m=.2)
        peak=tracemalloc.get_traced_memory()[1];tracemalloc.stop()
        assert memory_result==sample['features']
        result=dict(map=map_name,startup=startup,metrics=metrics,per_call_metrics=calls,records=clean(records),
            python_peak_bytes_one_source=peak,memory_sample_options=len(sample['native_options']),
            rss_highwater_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss if resource is not None else None,
            source_steps=sum(r['mode']in ('summary','fresh_cost')for r in records),
            fixed_source_steps=sum(r['mode']=='summary'for r in records),fresh_cost_steps=extra_parity,
            options=sum(len(r['native_options'])for r in records if r['mode']in ('summary','fresh_cost')),
            comparison_sets=sum(len(r['features']['comparison_sets'])for r in records if r['mode']in ('summary','fresh_cost')),
            native_control_physics_equal=True,
            scope='real native generation plus fixed-Plan post-step in-memory Fast; IO after timing; nested timers overlap; no extra rollout',
            inspection_only=True,planning_allowed=False,formal_comparison_qualified=False,total_cost=None)
        with(output/(map_name+'_fast_native.json')).open('x')as f:json.dump(result,f,allow_nan=False,indent=2)
        print(json.dumps(dict(map=map_name,sources=result['source_steps'],options=result['options'],sets=result['comparison_sets'],metrics=metrics)))



@pytest.mark.parametrize('kind',['path_source','path_reference','grid_source','prediction_count'])
def test_source_local_geometry_and_grid_evidence_is_not_reused_incorrectly(kind):
    args=list(fixture());s=args[0]
    if kind=='path_source':
        old=s['paths'][0]['path_id'];s['paths'][0]['path_id']='older-run:s0:p0'
        s['options'][0]['path_id']='older-run:s0:p0'
    elif kind=='path_reference':s['paths'][0]['reference_only']=True
    elif kind=='grid_source':
        s['groups'][0]['requested_time_grid_id']='older-run:s0:g0:grid'
        for o in s['options']:o['requested_time_grid_id']='older-run:s0:g0:grid'
    else:s['groups'][0]['lead_prediction_count']=2
    assert not evaluate(args)['comparison_sets']



def conflicting_pp_fixture(ids=(1,1,1),path_ids=(0,99,0),*,missing_length=False):
    summary,plan,native,expected=fixture()
    original={o['candidate_id']:deepcopy(o)for o in summary['options']}
    native_by={o['candidate_id']:deepcopy(o)for o in native}
    prefix=summary['options'][0]['evaluation_id'].rsplit('e',1)[0]
    path_by={p['candidate_id']:deepcopy(p)for p in summary['paths']}
    alternate=deepcopy(path_by[1]);alternate.update(path_id=prefix+'p99',polyline_length_m=4.)
    summary['paths'].append(alternate)
    if missing_length:
        for path in summary['paths']:path['polyline_length_m']=None
    summary['options']=[];native=[]
    for index,(cid,pid)in enumerate(zip(ids,path_ids)):
        speed=1.-index*.05;record=deepcopy(original[cid]);option=deepcopy(native_by[cid])
        record.update(option_index=index,evaluation_id=prefix+'e'+str(index),target_speed_mps=speed,
                      path_id=prefix+'p'+str(pid))
        option['target_speed_mps']=speed
        summary['options'].append(record);native.append(option)
    return summary,plan,native,expected


@pytest.mark.parametrize('path_ids',[(0,99,0),(0,99,99)])
@pytest.mark.parametrize('missing_length',[False,True])
def test_conflicting_pp_sequence_is_sticky_and_has_reasons(missing_length,path_ids):
    args=conflicting_pp_fixture(path_ids=path_ids,missing_length=missing_length);before=deepcopy(args);out=evaluate(args)
    batch=out['adapter']['batches'][0]
    assert [o['native_summary_contract_valid']for o in batch['options']]==[False,False,False]
    assert 1 not in batch['tracking_geometry']
    assert all('conflicting_candidate_pp_identity'in d['reasons']for d in out['adapter']['option_validation'])
    assert not out['comparison_sets']
    assert all(o['comparison_status']=='not_comparable'for o in out['results'][0]['options'])
    assert args==before


def test_conflicting_candidate_does_not_poison_other_candidate_or_speed():
    args=conflicting_pp_fixture(ids=(1,5,1,5,1),path_ids=(0,1,99,1,0));out=evaluate(args)
    options=out['adapter']['batches'][0]['options']
    assert [o['native_summary_contract_valid']for o in options]==[False,True,False,True,False]
    assert all(o['safe']is True and o['reason']is None for o in options)
    assert set(out['adapter']['batches'][0]['tracking_geometry'])=={5}
    assert len(out['comparison_sets'])==1
    ids=out['comparison_sets'][0]['evaluation_ids']
    assert ids==[options[1]['evaluation_id'],options[3]['evaluation_id']]
    assert [o['native_safe']for o in out['results'][0]['options']]==[True]*5


def test_different_prediction_groups_do_not_share_pp_conflict_scope():
    args=list(conflicting_pp_fixture(ids=(1,1),path_ids=(0,99)))
    summary=args[0];other=deepcopy(summary['groups'][0])
    other['prediction_group_id']=other['prediction_group_id'].rsplit('g',1)[0]+'g1'
    other['requested_time_grid_id']=other['prediction_group_id']+':grid'
    summary['groups'].append(other);summary['options'][1].update(
        prediction_group_id=other['prediction_group_id'],requested_time_grid_id=other['requested_time_grid_id'])
    out=evaluate(args)
    assert len(out['adapter']['batches'])==2
    assert all(b['options'][0]['native_summary_contract_valid']for b in out['adapter']['batches'])



def test_same_pp_identity_two_speeds_remains_eligible():
    args=conflicting_pp_fixture(ids=(1,1),path_ids=(0,0));before=deepcopy(args);out=evaluate(args)
    options=out['adapter']['batches'][0]['options']
    assert all(o['native_summary_contract_valid']for o in options)
    assert len({o['target_speed_mps']for o in options})==2
    assert len(out['comparison_sets'])==1
    assert all(row['comparison_status']=='eligible_for_exploratory_features'for row in out['results'][0]['options'])
    assert args==before


def test_distinct_plan_calls_do_not_leak_conflict_scope():
    # Synthetic independent valid Plan views; never blend two Plans into one summary.
    first=conflicting_pp_fixture(ids=(1,5),path_ids=(0,1))
    second=deepcopy(first);summary,plan,native,expected=second
    plan['plan_id']=9;summary['source']['plan_id']=9
    for group in summary['groups']:group['source_plan_id']=9
    for path in summary['paths']:path['source_plan_id']=9
    for option in summary['options']:option['source_plan_id']=9
    alternate=next(path['path_id']for path in summary['paths']if path['path_id'].endswith('p99'))
    summary['options'][0]['path_id']=alternate
    a=evaluate(first);b=evaluate(second)
    assert a['adapter']['batches'][0]['source']['plan_id']!=b['adapter']['batches'][0]['source']['plan_id']
    for result in (a,b):
        assert len(result['comparison_sets'])==1
        assert all(o['native_summary_contract_valid']for o in result['adapter']['batches'][0]['options'])


@pytest.mark.parametrize('index',[0,1])
def test_missing_candidate_id_key_rejects_before_geometry_tracking(index):
    args=list(fixture())
    del args[0]['options'][index]['candidate_id']
    before=deepcopy(args)
    out=evaluate(args)
    assert out['adapter']['errors']==['malformed_option_identity_fields']
    assert out['adapter']['batches']==[] and out['adapter']['option_validation']==[]
    assert out['results']==[] and out['comparison_sets']==[]
    assert out['total_cost']is None and out['planning_allowed']is False
    assert args==before

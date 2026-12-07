"""Synthetic pure-policy and guarded completed-pool regression tests."""
from copy import deepcopy
from dataclasses import FrozenInstanceError, replace
import json
import math
import subprocess
import sys

import pytest

from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import (
    FEATURES, WeightedFastCostPolicyV1, select_weighted_fast_cost_v1)


def policy(weights=(.1,.75,.15), scales=(3.,.2,1.), **kwargs):
    return WeightedFastCostPolicyV1(weights, scales, .2, **kwargs)


def data():
    source=dict(run_id='synthetic',geometry_id='g',geometry_revision='r',frame_id='map',
                source_control_step=0,source_sim_time_s=1.,source_pose=[0.,0.,0.],plan_id=1)
    pool=[dict(evaluation_id='e'+str(i),option_index=i,candidate_id=cid,target_speed_mps=1.2,
               safe=True,reason=None) for i,cid in enumerate((1,5))]
    rows=[]
    for option,length,risk,progress in zip(pool,(3.,3.1),(.05,0.),(-.5,-.4)):
        rows.append(dict(option, native_safe=True,native_reason=None,reference_only=False,
            comparison_status='eligible_for_exploratory_features',evaluation_complete=True,
            requested_horizon_s=1.6,checked_horizon_s=1.6,checked_start_s=0.,
            prediction_group_id='g0',requested_time_grid_id='g0:grid',
            fast_length_m=length,fast_min_clearance_shortfall_m=risk,fast_native_progress_cost_m=progress,
            feature_method={},inspection_only=True,planning_allowed=False,
            formal_comparison_qualified=False,total_cost=None))
    return pool,rows,source


def run(weights=(.1,.75,.15), mutate=None, **kwargs):
    pool,rows,source=data()
    if mutate:mutate(pool,rows,source)
    return select_weighted_fast_cost_v1(pool,rows,policy(weights),pool[1],source=source,pool_id='pool0',**kwargs)


def test_formula_normalization_units_and_negative_progress():
    result=run();assert result['pool_returned_option']['candidate_id']==5
    for row in result['ranking']:
        raw=row['raw_features'];expected=.1*raw[FEATURES[0]]/3+.75*raw[FEATURES[1]]/.2+.15*raw[FEATURES[2]]
        assert row['total_cost']==pytest.approx(expected)
        assert row['normalized'][FEATURES[2]]<0
        assert sum(row['weighted'].values())==pytest.approx(row['total_cost'])
        assert set(row['raw_units'].values())=={'m'}
    assert result['real_vehicle_authorized']is False


def test_different_explicit_weights_change_argmin_without_changing_features():
    assert run()['pool_returned_option']['candidate_id']==5
    assert run((.1,.05,.85))['pool_returned_option']['candidate_id']==1


@pytest.mark.parametrize('weights',[(1.,1.,1.),(-.1,.5,.6),(True,0.,0.),(float('nan'),0.,1.),
    (float('inf'),0.,0.),(1.,0.),(0.,0.,0.),('1',0.,0.)])
def test_policy_rejects_bad_weights(weights):
    with pytest.raises((ValueError,TypeError)):policy(weights)


@pytest.mark.parametrize('value',[0.,-1.,float('nan'),float('inf'),True,None,'3'])
@pytest.mark.parametrize('index',range(3))
def test_policy_rejects_bad_scales(value,index):
    scales=[3.,.2,1.];scales[index]=value
    with pytest.raises((ValueError,TypeError)):policy(scales=scales)


@pytest.mark.parametrize('value',[-1.,float('nan'),float('inf'),True,None,'0.2'])
def test_policy_rejects_clearance_reference(value):
    with pytest.raises((ValueError,TypeError)):WeightedFastCostPolicyV1((1.,0.,0.),(3.,.2,1.),value)


def test_policy_is_immutable_and_owns_inputs():
    weights=[.1,.75,.15];scales=[3.,.2,1.];p=WeightedFastCostPolicyV1(weights,scales,.2)
    weights[0]=99;scales[0]=99
    assert p.weights[0]==.1 and p.scales_m[0]==3.
    with pytest.raises(FrozenInstanceError):p.weights=(1.,0.,0.)


@pytest.mark.parametrize('kind',['partial','unknown','reference','missing','conflict','group','grid','coverage','speed','value','reason'])
def test_one_bad_native_safe_candidate_falls_back_whole_pool(kind):
    def mutate(pool,rows,source):
        row=rows[0]
        if kind=='partial':row['evaluation_complete']=False
        elif kind=='unknown':row['native_safe']=None
        elif kind=='reference':row['reference_only']=True
        elif kind=='missing':row[FEATURES[0]]=None
        elif kind=='conflict':row['comparison_status']='not_comparable'
        elif kind=='group':row['prediction_group_id']='other'
        elif kind=='grid':row['requested_time_grid_id']='other'
        elif kind=='coverage':row['checked_horizon_s']=.4
        elif kind=='speed':row['target_speed_mps']=.3
        elif kind=='value':row[FEATURES[2]]=float('nan')
        else:pool[0]['reason']='hard_gate_failed';row['native_reason']='hard_gate_failed'
    result=run(mutate=mutate)
    assert result['cost_fallback']and result['pool_returned_option']['candidate_id']==5
    assert result['ranking']==[]and result['total_cost']is None


def test_unsafe_is_never_selected_even_with_arbitrarily_good_score():
    def mutate(pool,rows,source):pool[0]['safe']=False;rows[0][FEATURES[2]]=-1e99
    r=run((0.,0.,1.),mutate)
    assert not r['cost_fallback']and [x['candidate_id']for x in r['ranking']]==[5]


def test_no_native_safe_is_not_fabricated_selection():
    pool,rows,s=data()
    for o in pool:o['safe']=False
    r=select_weighted_fast_cost_v1(pool,rows,policy(),None,source=s,pool_id='p')
    assert r['pool_returned_option']is None and r['ranking']==[]
    assert r['status']=='no_native_safe_options'


def test_native_tie_preference_and_stable_evaluation_order():
    pool,rows,s=data();rows[0].update({k:rows[1][k]for k in FEATURES})
    a=select_weighted_fast_cost_v1(pool,rows,policy(),pool[1],source=s,pool_id='p')
    assert a['ranking'][0]['candidate_id']==5
    # Native choice is outside a two-way minimum: tie follows original evaluation order.
    third=dict(pool[1],evaluation_id='e2',candidate_id=4,option_index=2)
    thirdrow=dict(rows[1],evaluation_id='e2',candidate_id=4,fast_length_m=99.)
    b=select_weighted_fast_cost_v1(pool+[third],rows+[thirdrow],policy(),third,source=s,pool_id='p')
    assert b['ranking'][0]['candidate_id']==1


def test_nonfinite_normalization_and_invalid_runtime_policy_fallback():
    pool,rows,s=data();rows[0][FEATURES[0]]=1e308
    p=policy(scales=(1e-308,.2,1.))
    r=select_weighted_fast_cost_v1(pool,rows,p,pool[1],source=s,pool_id='p')
    assert r['cost_fallback_reason']=='nonfinite_score'
    object.__setattr__(p,'weights',(float('nan'),0.,1.))
    r=select_weighted_fast_cost_v1(pool,rows,p,pool[1],source=s,pool_id='p')
    assert r['cost_fallback_reason']=='invalid_policy'


@pytest.mark.parametrize('field',['run_id','geometry_id','geometry_revision','frame_id','source_control_step','source_sim_time_s','source_pose','plan_id'])
def test_missing_source_falls_back(field):
    def mutate(pool,rows,source):source.pop(field)
    assert run(mutate=mutate)['cost_fallback']


def test_json_and_no_input_mutation_or_raw_flag_promotion():
    pool,rows,s=data();before=deepcopy((pool,rows,s))
    r=select_weighted_fast_cost_v1(pool,rows,policy(),pool[1],source=s,pool_id='p')
    assert (pool,rows,s)==before;json.dumps(r,allow_nan=False)
    r['source']['source_pose'][0]=99;assert s['source_pose'][0]==0.
    assert all(o['inspection_only']and o['total_cost']is None for o in rows)


def active_pool():
    from test_native_option_summary_v1 import NativeOptionSummaryV1,states,PP
    from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import guard_option_summary
    guard=guard_option_summary(NativeOptionSummaryV1('tokens'))
    guard.bind_context(map_id='synthetic',geometry_id='g',geometry_revision='r',frame_id='map')
    ego,lead=states();guard.begin_source(ego,lead)
    guard.attach_plan(dict(plan_id=1,geometry_id='g',source_control_step=0,source_sim_time_s=1.,source_pose=ego['pose']))
    import numpy as np
    group=guard.begin_group('candidates',np.array([0.,.05]),np.tile([5.,0.,0.],(2,1)),.7)
    guard.begin_pool('synthetic-pool')
    guard.begin_option(group,1,1.,path_type='state_matched_trajectory')
    guard.complete_rollout(PP(),checked_start_s=0.,checked_end_s=.05,checked_sample_count=2,
        requested_count=2,termination_reason='horizon_reached')
    token=guard.finish_option(dict(safe=True,reason=None,min_pair_clearance_m=.3,relative_s_progress_m=.5))
    source=dict(guard.snapshot()['source'])
    return guard,token,source,group


def test_pool_complete_not_source_complete_and_token_is_immutable_owned():
    guard,token,source,_=active_pool();view=guard.completed_pool_view([token],source)
    assert not view['errors']and view['pool_complete']and not view['source_complete']
    with pytest.raises(FrozenInstanceError):token.evaluation_id='bad'
    view['guarded_snapshot']['options'].clear();assert guard.snapshot()['options']
    copied=replace(token)
    assert guard.completed_pool_view([copied],source)['errors']


@pytest.mark.parametrize('kind',['reset','next_source','finished','active','foreign','duplicate','wrong_source','next_pool','ended_pool'])
def test_pool_view_rejects_stale_or_invalid_tokens(kind):
    guard,token,source,group=active_pool();tokens=[token]
    if kind=='reset':guard.invalidate()
    elif kind=='next_source':
        from test_native_option_summary_v1 import states
        guard.begin_source(*states())
    elif kind=='finished':guard.finish_source()
    elif kind=='next_pool':guard.begin_pool('other-pool')
    elif kind=='ended_pool':guard.end_pool()
    elif kind=='active':guard.begin_option(group,5,1.)
    elif kind=='foreign':_,token,_,_=active_pool();tokens=[token]
    elif kind=='duplicate':tokens=[token,token]
    else:source['source_control_step']=99
    assert guard.completed_pool_view(tokens,source)['errors']


def test_pure_selector_import_does_not_import_native_runtime():
    code="""import sys
class Block:
 def find_spec(self,fullname,path=None,target=None):
  if any(x in fullname for x in ('two_car_env','two_car_decision','Simulator','MultiCarSim','PurePursuit','rclpy')):
   raise AssertionError('native import '+fullname)
sys.meta_path.insert(0,Block())
from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import WeightedFastCostPolicyV1
WeightedFastCostPolicyV1((.1,.75,.15),(3.,.2,1.),.2)
"""
    subprocess.run([sys.executable,'-c',code],check=True)


def native_fixture(mode='native', *, confirm=False, initial_mode='cruise', slow_pool=False, observer_fault=False):
    import numpy as np
    from test_native_option_summary_v1 import setup, states, PP, NativeOptionSummaryV1, failing_observer
    from test_fast_cost_v1 import context
    from f1tenth_benchmarks.research.overtaking.two_car_decision import OvertakingSelector
    base,_=setup(False)
    observer=(failing_observer('begin_group') if observer_fault else NativeOptionSummaryV1('unit-native')) if mode!='native' else None
    chosen_policy=policy() if mode=='conservative' else policy((.1,.05,.85)) if mode=='progress' else None
    ctx=dict(run_id='unit-native' if not observer_fault else 'synthetic-fault',map_id='synthetic',
             geometry_id='g',geometry_revision='r',frame_id='map')
    selector=OvertakingSelector(base.geometry,base.sim,base.controller,1.2,1,confirm_pass=confirm,
        option_summary=observer,cost_policy=chosen_policy,cost_domain=context(),cost_source_context=ctx if chosen_policy else None)
    ego,lead=states();lead['delta_s_unwrapped_m']=1.15 if slow_pool else 5.
    paths=[dict(candidate_id=i,path_type='reference_centerline'if i==3 else'state_matched_trajectory',
        sampled_valid=i in (1,3,5),footprint_sampled_valid=i in (1,3,5),reason=None if i in (1,3,5)else'synthetic_static',
        target_d_m=(-1. if i<3 else 1. if i>3 else 0.),reference_s_origin=0.,points=[dict(x=0.,y=0.)],
        spline=dict(knots=[0.]*4+[3.]*4,coefficients=[0.]*4,degree=3))for i in range(1,6)]
    plan=dict(plan_id=1,geometry_id='g',source_control_step=0,source_sim_time_s=1.,source_pose=ego['pose'],
              paths=paths,generator_settings=dict(lookahead_m=3.))
    counts=dict(pursuit=0,rollout=0,order=[])
    def pursuit(path):
        counts['pursuit']+=1;pp=PP();pp.cid=path['candidate_id'];length=3. if pp.cid!=5 else 3.1
        pp.path=np.column_stack((np.linspace(0.,length,4),np.zeros(4)));pp.l2s=np.full(3,(length/3)**2)
        return pp
    selector.controller.pursuit=pursuit
    def rollout(pp,speed,lead_centres,lead_rate,times,path_s=None):
        counts['rollout']+=1;counts['order'].append((pp.cid,speed))
        safe=(pp.cid!=3 and not(slow_pool and speed==1.2))or(pp.cid==3 and speed<1.2)
        result=dict(safe=safe,reason=None if safe else'predicted_pair_clearance',first_rejection_s=None if safe else 0.,
            min_pair_clearance_m=(.19 if pp.cid==1 else .21)if safe else .05,
            relative_s_progress_m=.5 if pp.cid==1 else .4)
        if selector.option_summary is not None:
            selector.option_summary.complete_rollout(pp,checked_start_s=0.,checked_end_s=float(times[-1]),
                checked_sample_count=len(times),requested_count=len(times),termination_reason='horizon_reached')
        return result
    selector._rollout=rollout
    selector.mode=initial_mode
    if selector.option_summary is not None:
        selector.option_summary.bind_context(**{k:ctx[k]for k in ('map_id','geometry_id','geometry_revision','frame_id')})
        selector.option_summary.begin_source(ego,lead);selector.option_summary.attach_plan(plan)
    return selector,plan,ego,lead,counts


def test_native_best_side_enabled_really_replaces_15mm_preference_band():
    outputs=[];calls=[]
    for mode in ('native','conservative','progress'):
        selector,plan,ego,lead,count=native_fixture(mode)
        output=selector(plan,ego,lead);outputs.append(output);calls.append(count)
    assert [o['selected_candidate_id']for o in outputs]==[5,5,1]
    assert calls[0]==calls[1]==calls[2]  # no extra pursuit/rollout, same native evaluation order
    assert 'cost_selection'not in outputs[0]
    trace=outputs[2]['cost_selection'];assert trace['native_pool_choice']['candidate_id']==5
    assert trace['cost_pool_recommendation']['candidate_id']==1
    assert trace['executed_candidate_id']==1 and not trace['cost_fallback']
    assert [r['candidate_id']for r in trace['pools'][0]['ranking']]==[1,5]
    assert all(r['inspection_only']and r['total_cost']is None for r in trace['pools'][0]['feature_rows'])


def test_pending_side_guard_records_recommendation_not_executed_choice():
    selector,plan,ego,lead,_=native_fixture('progress',confirm=True,initial_mode='follow')
    output=selector(plan,ego,lead);trace=output['cost_selection']
    assert trace['cost_pool_recommendation']['candidate_id']==1
    assert output['selected_candidate_id']==3 and output['selection_reason']=='follow'
    assert trace['outer_guard_override']and trace['outer_guard_reason']=='pending_side_confirmation'
    assert selector.pending_steps==1


def test_two_side_pools_same_prediction_group_have_separate_ids_and_speed():
    selector,plan,ego,lead,_=native_fixture('progress',slow_pool=True)
    result=selector(plan,ego,lead)['cost_selection'];pools=result['pools']
    assert len(pools)==2 and pools[0]['pool_id']!=pools[1]['pool_id']
    assert pools[0]['ranking']==[]
    assert pools[1]['ranking']and all(row['target_speed_mps']==pytest.approx(.7)for row in pools[1]['ranking'])
    assert pools[0]['target_speed_mps']==1.2 and pools[1]['target_speed_mps']==pytest.approx(.7)


@pytest.mark.parametrize('fault',['observer','adapter','scoring','coverage','source','policy'])
def test_native_cost_faults_fall_back_without_changing_safe_choice(fault,monkeypatch):
    from f1tenth_benchmarks.research.overtaking import fast_cost_selector_v1 as module
    selector,plan,ego,lead,_=native_fixture('progress',observer_fault=fault=='observer')
    def broken(*a,**k):raise RuntimeError('synthetic cost boundary error')
    if fault=='adapter':monkeypatch.setattr(module,'evaluate_native_summary_fast_costs',broken)
    elif fault=='scoring':monkeypatch.setattr(module,'select_weighted_fast_cost_v1',broken)
    elif fault=='coverage':
        original=selector.option_summary.observer.complete_rollout
        def incomplete(*a,**k):
            k.update(checked_sample_count=k['requested_count']-1,checked_end_s=.1,termination_reason='lookahead_unavailable')
            return original(*a,**k)
        selector.option_summary.observer.complete_rollout=incomplete
    elif fault=='source':selector.cost_source_context['geometry_revision']='wrong'
    elif fault=='policy':object.__setattr__(selector.cost_policy,'weights',(-1.,1.,1.))
    output=selector(plan,ego,lead);trace=output['cost_selection']
    assert output['selected_candidate_id']==5 and trace['cost_fallback']
    assert trace['pools'][0]['ranking']==[]and trace['pools'][0]['total_cost']is None


def test_native_error_is_not_swallowed_as_cost_fallback():
    selector,plan,ego,lead,_=native_fixture('progress')
    def broken(*a,**k):raise RuntimeError('native simulation failed')
    selector._rollout=broken
    with pytest.raises(RuntimeError,match='native simulation failed'):selector(plan,ego,lead)


def test_raceline_prefix_preserves_global_indices_without_entering_side_pool():
    import numpy as np
    from test_native_option_summary_v1 import PP
    selector,plan,ego,lead,_=native_fixture('progress');guard=selector.option_summary
    # Fresh source: the raceline evaluation truly predates Plan attachment.
    guard.begin_source(ego,lead)
    group=guard.begin_group('raceline',np.array([0.,.05]),np.tile([5.,0.,0.],(2,1)),.7)
    guard.begin_option(group,None,.9,reference='raceline')
    guard.complete_rollout(PP(),checked_start_s=0.,checked_end_s=.05,checked_sample_count=2,
        requested_count=2,termination_reason='horizon_reached')
    native=dict(candidate_id=None,reference='raceline',target_speed_mps=.9,safe=False,
        reason='predicted_pair_clearance',min_pair_clearance_m=.05,relative_s_progress_m=0.)
    guard.finish_option(native);guard.attach_plan(plan)
    out=selector(plan,ego,lead,native_option_prefix=[native])
    assert out['selected_candidate_id']==1 and not out['cost_selection']['cost_fallback']
    assert all(row['option_index']>=1 for row in out['cost_selection']['pools'][0]['ranking'])
    assert all(row['candidate_id']is not None for row in out['cost_selection']['pools'][0]['ranking'])

@pytest.mark.parametrize('mode',['cruise','return','pace','yield','raceline'])
def test_not_invoked_modes_are_recorded_without_invented_costs(mode):
    from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import finalize_selection_v1
    _,_,source=data()
    result=finalize_selection_v1([],source,policy(),None,.3,mode)
    assert not result['cost_selection_invoked'] and result['not_invoked_reason']=='no_side_pool'
    assert result['pools']==[]
    assert result['total_cost']is None and result['cost_pool_recommendation']is None
    assert result['executed_mode']==mode and result['real_vehicle_authorized']is False


def test_completed_pool_rejects_omitted_finished_evaluation_token():
    # A pool-level view must not call a strict subset of its issued tokens complete.
    from test_native_option_summary_v1 import PP
    guard,first,source,group=active_pool()
    guard.begin_option(group,5,1.,path_type='state_matched_trajectory')
    guard.complete_rollout(PP(),checked_start_s=0.,checked_end_s=.05,checked_sample_count=2,
        requested_count=2,termination_reason='horizon_reached')
    second=guard.finish_option(dict(safe=True,reason=None,min_pair_clearance_m=.3,relative_s_progress_m=.5))
    assert guard.completed_pool_view([first],source)['errors']==['incomplete_pool_token_coverage']
    assert guard.completed_pool_view([first,second],source)['pool_complete']is True

@pytest.mark.parametrize('margin',[-1.,True,float('nan'),float('inf')])
def test_switch_margin_rejects_invalid(margin):
    with pytest.raises(ValueError):policy(switch_margin=margin)

@pytest.mark.parametrize('incumbent,challenger',[(1,2),(4,5),(5,4)])
@pytest.mark.parametrize('gain,expected',[ (.03125,'held'),(.0625,'held'),(.125,'switched')])
def test_same_side_current_scores_and_strict_margin(incumbent,challenger,gain,expected):
    pool,rows,source=data()
    for option,row,cid,cost in zip(pool,rows,(incumbent,challenger),(1.,1.-gain)):
        option['candidate_id']=row['candidate_id']=cid
        row[FEATURES[2]]=cost
    result=select_weighted_fast_cost_v1(pool,rows,policy((0.,0.,1.),switch_margin=.0625),pool[1],
        source=source,pool_id='pool0',previous_executed_candidate_id=incumbent)
    assert result['raw_cost_winner']['candidate_id']==challenger
    assert result['pool_returned_option']['candidate_id']==(incumbent if expected=='held'else challenger)
    assert result['hysteresis_held']is(expected=='held')
    assert result['previous_candidate_current_cost']==1.

@pytest.mark.parametrize('fault',['unsafe','missing','coverage','invalid','source','token','cross_side'])
def test_hysteresis_never_rescues_unqualified_current_incumbent(fault):
    pool,rows,source=data()
    pool[1]['candidate_id']=rows[1]['candidate_id']=2
    errors=()
    if fault=='unsafe':pool[0]['safe']=False
    elif fault=='missing':pool.pop(0);rows.pop(0)
    elif fault=='coverage':rows[0]['evaluation_complete']=False
    elif fault=='invalid':rows[0][FEATURES[0]]=None
    elif fault=='source':source['geometry_revision']=None
    elif fault=='token':errors=('stale_token',)
    else:pool[1]['candidate_id']=rows[1]['candidate_id']=5
    result=select_weighted_fast_cost_v1(pool,rows,policy(switch_margin=100.),pool[-1],source=source,
        pool_id='p',contract_errors=errors,previous_executed_candidate_id=1)
    assert not result['hysteresis_held']
    if fault not in ('unsafe','missing','cross_side'):assert result['cost_fallback']


def consecutive_fixture(side=-1):
    selector,plan,ego,lead,counts=native_fixture('progress')
    selector.cost_policy=policy((0.,0.,1.),switch_margin=.0625)
    ids=(1,2)if side<0 else(5,4)
    for path in plan['paths']:
        if path['candidate_id']in ids:path.update(sampled_valid=True,footprint_sampled_valid=True,reason=None)
    original=selector._rollout;progress={ids[0]:1.,ids[1]:.9}
    def current(*a,**kw):
        r=original(*a,**kw)
        if a[0].cid in progress:r['relative_s_progress_m']=progress[a[0].cid]
        return r
    selector._rollout=current
    def call(step,execute=True):
        ego.update(control_step=step,sim_time_s=1.+step*.1)
        lead.update(control_step=step,sim_time_s=ego['sim_time_s'])
        plan.update(plan_id=step+1,source_control_step=step,source_sim_time_s=ego['sim_time_s'])
        selector.option_summary.begin_source(ego,lead);selector.option_summary.attach_plan(plan)
        out=selector(plan,ego,lead)
        selector.option_summary.finish_source()
        if execute:selector.record_cost_execution(out['cost_selection'])
        return out
    return selector,plan,progress,call,counts,ids


@pytest.mark.parametrize('side',[-1,1])
def test_real_selector_consecutive_current_costs_hold_then_switch(side):
    selector,plan,progress,call,counts,ids=consecutive_fixture(side)
    first=call(0);assert first['selected_candidate_id']==ids[0]
    progress.update({ids[0]:.5,ids[1]:.53125}) # old score 1. must never be reused
    before=counts['rollout'];second=call(1);pool=second['cost_selection']['pools'][0]
    assert counts['rollout']-before==2
    assert pool['raw_cost_winner']['candidate_id']==ids[1]
    assert second['selected_candidate_id']==ids[0]and pool['hysteresis_executed']
    assert pool['previous_candidate_current_cost']==-.5
    progress[ids[1]]=.625
    third=call(2);assert third['selected_candidate_id']==ids[1]
    assert third['cost_selection']['pools'][0]['hysteresis_reason']=='improvement_exceeds_margin'


@pytest.mark.parametrize('fault',['reset','mode','map','revision','step','no_execution','fallback','path_type'])
def test_actual_execution_history_cannot_survive_invalid_context(fault):
    selector,plan,progress,call,counts,ids=consecutive_fixture()
    first=call(0,execute=fault!='no_execution')
    if fault=='reset':selector.reset()
    elif fault=='mode':selector.mode='follow'
    elif fault=='map':selector.cost_source_context['map_id']='other'
    elif fault=='revision':selector.cost_source_context['geometry_revision']='other'
    elif fault=='fallback':
        first['cost_selection']['cost_fallback']=True;selector.record_cost_execution(first['cost_selection'])
    elif fault=='path_type':plan['paths'][0]['path_type']='other'
    progress.update({ids[0]:.5,ids[1]:.53125})
    out=call(3 if fault=='step'else 1)
    assert not any(p['hysteresis_held'] for p in out['cost_selection']['pools'])


def test_recommendation_does_not_fake_executed_hysteresis():
    from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import finalize_selection_v1
    pool,rows,source=data();pool[1]['candidate_id']=rows[1]['candidate_id']=2
    trace=select_weighted_fast_cost_v1(pool,rows,policy(switch_margin=100.),pool[1],source=source,
        pool_id='p',previous_executed_candidate_id=1)
    assert trace['hysteresis_held']
    result=finalize_selection_v1([trace],source,policy(),3,.7,'follow',pending_steps=1)
    assert result['outer_guard_override']and not result['hysteresis_executed']
    assert result['executed_candidate_id']==3

@pytest.mark.parametrize('margin',[0.,.0625,2.])
def test_switch_margin_default_and_owned_metadata(margin):
    p=policy(switch_margin=margin)
    assert p.switch_margin==margin and p.metadata()['switch_margin']==margin
    assert policy().switch_margin==0.


def test_pool_fault_clears_execution_history_and_does_not_rearm(monkeypatch):
    from f1tenth_benchmarks.research.overtaking import fast_cost_selector_v1 as module
    selector,plan,progress,call,counts,ids=consecutive_fixture()
    call(0);original=module.evaluate_native_summary_fast_costs
    def conflict(*args,**kwargs):
        out=original(*args,**kwargs);out['adapter']['errors'].append('synthetic_geometry_conflict');return out
    monkeypatch.setattr(module,'evaluate_native_summary_fast_costs',conflict)
    progress.update({1:.5,2:.53125});out=call(1)
    assert out['cost_selection']['cost_fallback']and selector._cost_previous_execution is None
    monkeypatch.setattr(module,'evaluate_native_summary_fast_costs',original)
    out=call(2);assert not out['cost_selection']['hysteresis_held']


def test_current_geometry_regenerated_under_same_slot_not_reused():
    selector,plan,progress,call,counts,ids=consecutive_fixture()
    call(0)
    # Change current analytic coefficients without changing side/slot ID. The
    # ordinary guarded Adapter must assess this new Plan and PP in this source.
    plan['paths'][0]['spline']['coefficients']=[.01]*4
    progress.update({1:.5,2:.53125});before=counts['pursuit'];out=call(1)
    assert counts['pursuit']-before==2
    assert out['cost_selection']['hysteresis_held']
    assert out['selected_path']['spline']['coefficients']==[.01]*4


def test_hysteresis_execution_flag_requires_env_acknowledgement():
    selector,plan,progress,call,counts,ids=consecutive_fixture()
    call(0);progress.update({1:.5,2:.53125})
    output=call(1,execute=False);trace=output['cost_selection']
    assert trace['hysteresis_held']and not trace['hysteresis_executed']
    assert selector._cost_previous_execution is None
    selector.record_cost_execution(trace)
    assert trace['hysteresis_executed']and selector._cost_previous_execution['candidate_id']==1

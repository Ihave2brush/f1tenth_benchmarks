"""Synthetic native-loop instrumentation tests; no grid construction or control."""
from copy import deepcopy
from types import SimpleNamespace as NS
import json
import numpy as np
import pytest
from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import NativeOptionSummaryV1
from f1tenth_benchmarks.research.overtaking.two_car_decision import OvertakingSelector


class Car:
    def __init__(self):self.state=np.zeros(7);self.steer_buffer=np.zeros(2)
    def update_pose(self,steer,speed):self.state[0]+=speed*.01;return self.state


class PP:
    def __init__(self,fail_at=None):
        self.path=np.array([[0.,0.],[1.,0.],[2.,0.],[3.,0.]]);self.l2s=np.ones(3);self.calls=0;self.fail_at=fail_at
    def nearest(self,xy):return None,0.,float(xy[0]),0
    def plan(self,*args):
        self.calls+=1
        if self.fail_at is not None and self.calls>=self.fail_at:raise ValueError('synthetic unavailable')
        return [0.,1.],{}


class Curve:
    def sample(self,s):
        s=np.asarray(s);return np.column_stack((s,np.zeros(len(s)))),np.tile([1.,0.],(len(s),1)),np.zeros(len(s)),np.zeros(len(s))


def states():
    f=dict(e_psi=0.,jacobian=1.,s_wrapped=5.,d=0.)
    ego=dict(control_step=0,sim_time_s=1.,pose=[0.,0.,0.],speed_mps=1.2,frenet=dict(f,s_wrapped=0.))
    lead=dict(control_step=0,sim_time_s=1.,pose=[5.,0.,0.],speed_mps=.7,frenet=f,delta_s_unwrapped_m=5.)
    return ego,lead


def setup(enabled=True):
    trace=NativeOptionSummaryV1('synthetic')if enabled else None
    if trace:trace.bind_context(map_id='synthetic',geometry_id='g',geometry_revision='r',frame_id='map');trace.begin_source(*states())
    body=NS(radius=.1,centres=lambda pose:np.asarray([pose[:2]]))
    sim=NS(cars=[Car()],bodies=[body],params=NS(timestep=.01),pair_clearance=.05,wall_clearance=.05,physics_tick=0,map=NS(intersects=lambda *a:False))
    controller=NS(config=NS(lookahead_m=3.),lookahead=lambda speed:.6,pursuit=lambda path:PP())
    selector=OvertakingSelector(NS(curve=Curve()),sim,controller,1.2,1,option_summary=trace)
    return selector,trace


def rollout(*,distance=5.,fail_at=None,trace=True,cid=1,speed=1.):
    selector,summary=setup(trace);pp=PP(fail_at);times=np.arange(5)*.05
    poses=np.column_stack((np.full(5,distance),np.zeros(5),np.zeros(5)))
    if summary:
        group=summary.begin_group('candidates',times,poses,.7);summary.begin_option(group,cid,speed,path_type='state_matched_trajectory')
    centres=[selector.body.centres(p)for p in poses];before=selector.sim.cars[0].state.copy()
    result=selector._rollout(pp,speed,centres,.7,times)
    if summary:summary.finish_option(result)
    assert np.array_equal(selector.sim.cars[0].state,before)
    return result,summary.snapshot()if summary else None,pp.calls


def test_full_checked_grid_and_disabled_native_parity():
    result,summary,calls=rollout();old,_,oldcalls=rollout(trace=False)
    assert result==old and calls==oldcalls
    o=summary['options'][0];assert o['checked_end_s']==.2 and o['checked_start_s']==0.
    assert o['checked_sample_count']==5 and o['evaluation_complete']and not o['partial']
    assert o['termination_reason']=='horizon_reached'and summary['paths'][0]['polyline_length_m']==3.
    json.dumps(summary,allow_nan=False)


def test_contact_does_not_mean_early_stop():
    result,s,_=rollout(distance=.15);o=s['options'][0]
    assert not result['safe']and result['reason']=='predicted_pair_clearance'
    assert o['first_rejection_s']==0. and o['checked_end_s']==.2 and o['evaluation_complete']


def test_pp_failure_checked_end_is_previous_actual_check():
    result,s,_=rollout(fail_at=8);o=s['options'][0]
    assert result['first_rejection_s']==.1
    assert o['checked_end_s']==.05 and o['checked_sample_count']==2
    assert o['partial']and not o['evaluation_complete']and o['termination_reason']=='lookahead_unavailable'


def test_contact_then_pp_failure_preserves_first_native_reason():
    result,s,_=rollout(distance=.15,fail_at=8);o=s['options'][0]
    assert result['reason']=='predicted_pair_clearance'
    assert o['termination_reason']=='lookahead_unavailable'and o['checked_end_s']==.05


def test_static_rejection_never_claims_rollout_or_length():
    selector,s=setup();ego,lead=states()
    paths=[dict(candidate_id=i,path_type='reference_centerline'if i==3 else'state_matched_trajectory',sampled_valid=False,footprint_sampled_valid=False,reason='synthetic_static',target_d_m=0.)for i in range(1,6)]
    result=selector(dict(paths=paths),ego,lead)
    snap=s.snapshot();assert not snap['paths']
    assert len(snap['options'])==len(result['costs']['options'])
    assert all(o['checked_end_s']is None and not o['rollout_attempted']and not o['evaluation_complete']for o in snap['options'])


def test_same_pp_two_speeds_one_path_and_independent_evaluations():
    selector,s=setup();pp=PP();times=np.arange(5)*.05;poses=np.tile([5.,0.,0.],(5,1));g=s.begin_group('candidates',times,poses,.7)
    for speed in (1.,.8):
        s.begin_option(g,1,speed,path_type='state_matched_trajectory');r=selector._rollout(pp,speed,[selector.body.centres(p)for p in poses],.7,times);s.finish_option(r)
    out=s.snapshot();assert len(out['paths'])==1
    assert out['options'][0]['evaluation_id']!=out['options'][1]['evaluation_id']
    assert out['options'][0]['prediction_group_id']==out['options'][1]['prediction_group_id']
    assert out['options'][0]['relative_s_progress_m']!=out['options'][1]['relative_s_progress_m']
    s.finish_source();assert not s.pp_cache


def test_identical_grids_from_distinct_prediction_calls_not_merged():
    selector,s=setup();ego,lead=states();times=np.arange(5)*.05
    poses,rate=selector._predict_lead(lead,times);a=s.begin_group('candidates',times,poses,rate)
    poses,rate=selector._predict_lead(lead,times);b=s.begin_group('candidates',times,poses,rate)
    assert a['prediction_group_id']!=b['prediction_group_id']


def test_raceline_before_plan_and_actual_group_capture():
    selector,s=setup();ego,lead=states();pp=PP();race=NS(local_plan=lambda pose,gap:(pp,1.2))
    returned,speed,options,decision=selector.try_raceline(race,ego,lead)
    assert returned is pp and s.snapshot()['groups'][0]['kind']=='raceline'
    s.attach_plan(dict(plan_id=4,geometry_id='g',source_control_step=0,source_sim_time_s=1.,source_pose=ego['pose']))
    snap=s.snapshot();assert snap['source']['plan_id']==4 and snap['options'][0]['source_plan_id']is None
    assert snap['options'][0]['reference_only']and snap['paths'][0]['method']=='native_existing_path_s_total'


def test_source_and_snapshot_owned_no_input_mutation():
    selector,s=setup();ego,lead=states();before=deepcopy((ego,lead));s.begin_source(ego,lead)
    snap=s.snapshot();snap['source']['source_pose'][0]=99
    assert s.snapshot()['source']['source_pose'][0]==0. and(ego,lead)==before
    first=s.epoch;s.begin_source(ego,lead);assert s.epoch==first+1


def test_invalid_source_and_missing_group_remain_unknown():
    selector,s=setup();ego,lead=states();lead['sim_time_s']=2.;s.begin_source(ego,lead)
    s.begin_option(None,1,1.,path_type='state_matched_trajectory');s.finish_option(dict(safe=None))
    r=s.snapshot();assert r['errors']and r['options'][0]['prediction_group_id']is None
    assert r['options'][0]['checked_end_s']is None


# Failure injection is confined to observer methods, not native calculations.
CALLBACKS = ('bind_context', 'bind_model', 'begin_source', 'attach_plan',
             'begin_group', 'begin_option', 'complete_rollout', 'finish_option',
             'finish_source', 'snapshot')


def failing_observer(method, after=True, error_type=RuntimeError):
    class FaultObserver(NativeOptionSummaryV1):
        pass
    original = getattr(NativeOptionSummaryV1, method)
    def fail(self, *args, **kwargs):
        if after:
            original(self, *args, **kwargs)
        raise error_type('synthetic observer fault')
    setattr(FaultObserver, method, fail)
    return FaultObserver('synthetic-fault')


def guarded_cycle(observer, step=0):
    from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import guard_option_summary
    guard = guard_option_summary(observer)
    guard.bind_context(map_id='synthetic',geometry_id='g',geometry_revision='r',frame_id='map')
    guard.bind_model(sample_dt_s=.05,body_radius_m=.1,pair_threshold_m=.09,wall_threshold_m=.07)
    ego,lead=states()
    for state in (ego,lead):state.update(control_step=step,sim_time_s=1.+step*.1)
    guard.begin_source(ego,lead)
    guard.attach_plan(dict(plan_id=step,geometry_id='g',source_control_step=step,source_sim_time_s=ego['sim_time_s'],source_pose=ego['pose']))
    group=guard.begin_group('candidates',np.array([0.,.05]),np.tile([5.,0.,0.],(2,1)),.7)
    guard.begin_option(group,1,1.,path_type='state_matched_trajectory')
    guard.complete_rollout(PP(),checked_start_s=0.,checked_end_s=.05,
        checked_sample_count=2,requested_count=2,termination_reason='horizon_reached')
    guard.finish_option(dict(safe=True,reason=None,min_pair_clearance_m=.3,relative_s_progress_m=.5))
    guard.finish_source()
    return guard,guard.snapshot()


@pytest.mark.parametrize('method',CALLBACKS)
@pytest.mark.parametrize('after',[False,True])
def test_observer_exception_invalidates_whole_current_source(method,after):
    observer=failing_observer(method,after)
    guard,out=guarded_cycle(observer,step=4)
    assert not out['summary_valid']and out['observer_status']=='unavailable'
    assert out['observer_failure_reason']==method+':RuntimeError'
    assert out['observer_failures_total']==1
    assert out['observer_failures_by_callback']=={method:1}
    assert out['source']['source_control_step']==4
    assert out['options']==out['paths']==out['groups']==[]
    assert not observer.pp_cache and observer.active is None and observer.data is None
    assert out['total_cost']is None and not out['planning_allowed']
    json.dumps(out,allow_nan=False)


def test_success_then_failure_then_recovery_never_returns_old_source():
    from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import guard_option_summary
    observer=NativeOptionSummaryV1('recover');guard,out=guarded_cycle(observer)
    assert out['summary_valid']
    original=observer.begin_option
    def broken(*a,**k):original(*a,**k);raise RuntimeError('after partial write')
    observer.begin_option=broken
    ego,lead=states()
    for s in (ego,lead):s.update(control_step=1,sim_time_s=1.1)
    guard.begin_source(ego,lead);guard.begin_option(None,1,1.);guard.finish_source()
    bad=guard.snapshot();assert bad['source']['source_control_step']==1 and not bad['options']
    observer.begin_option=original
    for s in (ego,lead):s.update(control_step=2,sim_time_s=1.2)
    guard.begin_source(ego,lead);guard.finish_source();good=guard.snapshot()
    assert good['summary_valid']and good['source']['source_control_step']==2
    assert good['observer_failures_total']==1 and good['options']==[]
    assert guard_option_summary(guard)is guard


@pytest.mark.parametrize('kind',['stale','malformed','memory_error'])
def test_bad_snapshot_does_not_look_like_success(kind):
    observer=NativeOptionSummaryV1('bad');guard,out=guarded_cycle(observer)
    if kind=='stale':
        stale=deepcopy(out);stale['source']['source_control_step']=-1
        observer.snapshot=lambda:stale
    elif kind=='malformed':observer.snapshot=lambda:[]
    else:
        def broken():raise MemoryError('synthetic, not real exhaustion')
        observer.snapshot=broken
    r=guard.snapshot();assert not r['summary_valid']and r['options']==[]
    assert r['observer_failures_total']==1 and not observer.pp_cache


def test_native_collision_error_is_not_swallowed_by_observer_guard():
    selector,s=setup();times=np.array([0.,.05]);poses=np.tile([5.,0.,0.],(2,1))
    def broken(*a,**k):raise RuntimeError('native collision failed')
    selector.sim.map.intersects=broken
    with pytest.raises(RuntimeError,match='native collision failed'):
        selector._rollout(PP(),1.,[selector.body.centres(p)for p in poses],.7,times)


def test_native_pp_error_outside_native_valueerror_policy_is_not_swallowed():
    selector,s=setup();times=np.array([0.,.05]);poses=np.tile([5.,0.,0.],(2,1));pp=PP()
    def broken(*a,**k):raise RuntimeError('native PP failed')
    pp.plan=broken
    with pytest.raises(RuntimeError,match='native PP failed'):
        selector._rollout(pp,1.,[selector.body.centres(p)for p in poses],.7,times)


def test_baseexception_is_not_claimed_as_recoverable_observer_fault():
    from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import guard_option_summary
    guard=guard_option_summary(failing_observer('bind_model',after=False,error_type=KeyboardInterrupt))
    with pytest.raises(KeyboardInterrupt):guard.bind_model()


def test_guard_releases_pp_and_keeps_only_bounded_failure_counters():
    import weakref,gc
    from f1tenth_benchmarks.research.overtaking.native_option_summary_v1 import guard_option_summary
    observer=NativeOptionSummaryV1('bounded');guard=guard_option_summary(observer)
    guard.bind_context(map_id='synthetic',geometry_id='g',geometry_revision='r',frame_id='map')
    ego,lead=states()
    for i in range(1000):
        for state in (ego,lead):state.update(control_step=i,sim_time_s=float(i)*.1)
        guard.begin_source(ego,lead)
        pp=PP();ref=weakref.ref(pp)
        guard.begin_option(None,1,1.);guard.complete_rollout(pp,checked_start_s=0.,checked_end_s=.05,checked_sample_count=2,requested_count=2,termination_reason='horizon_reached')
        guard.finish_option(dict(safe=True));guard.finish_source();del pp
        assert ref()is None and len(observer.data['options'])==1 and len(observer.pp_cache)==0
    assert guard.failures_total==0 and guard.failures_by_callback=={}


# Optional real-native acceptance is not collected unless explicitly requested.
# This avoids silently skipping tests or requiring private domains in normal CI.
import os as _os
if _os.environ.get('NATIVE_SUMMARY_RUN_NATIVE') == '1':
    @pytest.mark.parametrize('map_name', ['esp', 'new'])
    def test_native_fixed_plan_acceptance(map_name, monkeypatch, tmp_path):
        import gc,time,tracemalloc
        try:
            import resource
        except ImportError:
            resource = None
        from pathlib import Path
        from f1tenth_benchmarks.research.overtaking.track_data import TrackData
        from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain
        from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv
        domain_name='NATIVE_SUMMARY_DOMAIN_'+map_name.upper()
        if not _os.environ.get(domain_name):
            pytest.fail('explicit existing domain required: '+domain_name)
        directory=Path(_os.environ[domain_name]).expanduser().resolve()
        root=Path(__file__).resolve().parents[2]
        monkeypatch.chdir(root)
        def no_build(*a,**k):raise AssertionError('acceptance must load an existing domain')
        monkeypatch.setattr(MillimetreDomain,'build',classmethod(no_build))
        t=time.perf_counter()
        track=TrackData(root/f'maps/frenet/{map_name}/geometry',root/f'maps/{map_name}.yaml')
        # Same configured road margin as native CLI defaults; unrelated to pair clearance.
        from f1tenth_benchmarks.utils.BasePlanner import load_parameter_file
        margin=load_parameter_file('simulator_params').vehicle_width/2+.05
        domain=MillimetreDomain.load(directory,track.geometry,expected_margin=margin)
        assert domain.step==pytest.approx(.005 if map_name=='new' else .001)
        startup_s=time.perf_counter()-t
        def clean(v):
            if isinstance(v,np.ndarray):return clean(v.tolist())
            if isinstance(v,np.generic):return clean(v.item())
            if isinstance(v,dict):return {k:clean(x)for k,x in v.items()}
            if isinstance(v,(tuple,list)):return [clean(x)for x in v]
            if isinstance(v,float)and not np.isfinite(v):return None
            return v
        def strip(v):
            if isinstance(v,dict):return {k:strip(x)for k,x in v.items()if k not in ('wall_time_s','cycle_wall_time_s')}
            if isinstance(v,list):return [strip(x)for x in v]
            return v
        def physical(env):return clean(dict(states=[c.state for c in env.sim.cars],
            buffers=[c.steer_buffer for c in env.sim.cars],tick=env.sim.physics_tick,held_actions=env.held_actions))
        def percentiles(values):
            a=np.asarray(values)*1000.
            return dict(n=len(a),median_ms=float(np.median(a)),p95_ms=float(np.percentile(a,95)),
                p99_ms=float(np.percentile(a,99)),max_ms=float(max(a)))if len(a)else None
        class Fault(NativeOptionSummaryV1):
            fail_method='begin_group'
            def __getattribute__(self,name):
                method=super().__getattribute__(name)
                if name in CALLBACKS and name==super().__getattribute__('fail_method'):
                    def broken(*a,**k):
                        method(*a,**k)
                        raise RuntimeError('portable native injected fault')
                    return broken
                return method
        runs=[];reset_runs=[];timings={m:[]for m in ('baseline','summary','fault')};fresh=[]
        steps=int(_os.environ.get('NATIVE_SUMMARY_STEPS','3'))
        if not 1<=steps<=10:pytest.fail('NATIVE_SUMMARY_STEPS must be 1..10')
        # Two short scenarios, not a parameter sweep. Each has fresh native Plans.
        cases=[dict(start=0.,gap=1.2,lead=.75),
               dict(start=12. if map_name=='esp' else 0.,gap=1.6,lead=.8)]
        for case_index,case in enumerate(cases):
            kwargs=dict(ego_speed=1.2,lead_speed=case['lead'],gap=case['gap'],ego_start_s=case['start'],
                phase=2,original_esp_control=map_name=='esp',rolling_start=True)
            producer=TwoCarOvertakingEnv(track,domain,**kwargs);frame=producer.reset();plans=[];produced=[]
            for i in range(steps):
                if frame['terminal_reason']is not None:break
                start=time.perf_counter();transition,frame=producer.step();elapsed=time.perf_counter()-start
                plans.append(deepcopy(transition['plan']));fresh.append(elapsed)
                produced.append(dict(transition=strip(clean(transition)),frame=clean(frame),physics=physical(producer)))
            assert plans,'no native Plan produced'
            plans_before=deepcopy(plans)
            observers={'baseline':None,'summary':NativeOptionSummaryV1(f'{map_name}:{case_index}:summary'),
                       'fault':Fault(f'{map_name}:{case_index}:fault')}
            envs={m:TwoCarOvertakingEnv(track,domain,option_summary=o,**kwargs)for m,o in observers.items()}
            for env in envs.values():env.reset()
            dispatch={m:[]for m in ('summary','fault')}
            for mode in dispatch:
                guard=envs[mode].option_summary;invoke=guard._invoke
                def timed(name,*a,_fn=invoke,_mode=mode,**k):
                    start=time.perf_counter()
                    try:return _fn(name,*a,**k)
                    finally:dispatch[_mode].append(time.perf_counter()-start)
                guard._invoke=timed
            for i,plan in enumerate(plans):
                records={};order=('baseline','summary','fault')
                order=order[i%3:]+order[:i%3]
                for mode in order:
                    env=envs[mode];env._make_plan=lambda *a,p=plan,**k:deepcopy(p)
                    if mode=='fault':observers[mode].fail_method=('begin_group','finish_option','snapshot')[i%3]
                    if mode in dispatch:dispatch[mode].clear()
                    cpu0=time.process_time();start=time.perf_counter()
                    transition,frame=env.step();step_s=time.perf_counter()-start;cpu_s=time.process_time()-cpu0
                    snap=None;extraction_s=None;callback_s=None
                    if mode!='baseline':
                        start=time.perf_counter();snap=env.option_summary.snapshot();extraction_s=time.perf_counter()-start
                        callback_s=sum(dispatch[mode])
                        assert not observers[mode].pp_cache and observers[mode].active is None
                        assert snap['source']['source_control_step']==i
                        if mode=='fault':
                            assert snap['observer_status']=='unavailable'and not snap['summary_valid']
                            assert snap['options']==snap['groups']==snap['paths']==[]
                            assert snap['observer_failures_total']==i+1
                        else:
                            assert snap['summary_valid']and snap['observer_status']=='available'
                            opts=transition['costs']['options'];assert len(opts)==len(snap['options'])
                            groups={g['prediction_group_id']:g for g in snap['groups']}
                            assert len(groups)==len(snap['groups'])and len({o['evaluation_id']for o in snap['options']})==len(opts)
                            for n,o in zip(opts,snap['options']):
                                assert (n['candidate_id'],n['target_speed_mps'],n['safe'],n.get('reason'))==(o['candidate_id'],o['target_speed_mps'],o['native_safe'],o['native_reason'])
                                for key in ('min_pair_clearance_m','relative_s_progress_m','first_rejection_s'):
                                    assert o[key]==clean(n.get(key))
                                g=groups[o['prediction_group_id']];grid=g['requested_sample_times_s']
                                assert o['requested_time_grid_id']==g['requested_time_grid_id']
                                if o['rollout_attempted']:
                                    assert o['checked_end_s']==grid[o['checked_sample_count']-1]
                                    assert o['evaluation_complete']==(o['checked_sample_count']==len(grid)and o['termination_reason']=='horizon_reached')
                                else:assert o['checked_end_s']is None and not o['evaluation_complete']
                    timing=dict(step_s=step_s,selector_s=transition['decision']['wall_time_s'],cpu_s=cpu_s,
                        extraction_s=extraction_s,callback_dispatch_subtotal_s=callback_s)
                    timings[mode].append(timing)
                    records[mode]=dict(transition=strip(clean(transition)),frame=clean(frame),physics=physical(env),summary=snap)
                for mode in ('summary','fault'):
                    for key in ('transition','frame','physics'):assert records[mode][key]==records['baseline'][key],(map_name,case_index,i,mode,key)
                for key in ('transition','frame','physics'):assert records['baseline'][key]==produced[i][key]
                runs.append(dict(case=case_index,source_step=i,records=records))
            assert plans==plans_before
            old_summary=envs['summary'].option_summary.snapshot()
            old_ids={o['evaluation_id']for o in old_summary['options']}
            reset_records={};reset_counters={}
            for mode,env in envs.items():
                before=env.option_summary.failures_total if mode!='baseline'else None
                first=env.reset();second=env.reset()
                assert clean(first)==clean(second)
                reset_records[mode]=dict(frame=clean(second),physics=physical(env))
                if mode!='baseline':
                    guard=env.option_summary;snapshot=guard.snapshot()
                    assert snapshot['source']is None and not snapshot['summary_valid']
                    assert snapshot['options']==snapshot['groups']==snapshot['paths']==[]
                    assert guard.failures_total==before
                    assert observers[mode].data is None and not observers[mode].pp_cache
                    assert observers[mode].active is None
                    reset_counters[mode]=before
            for mode in ('summary','fault'):assert reset_records[mode]==reset_records['baseline']
            recovered={}
            for mode,env in envs.items():
                env._make_plan=lambda *a,p=plans[0],**k:deepcopy(p)
                transition,frame=env.step()
                recovered[mode]=dict(transition=strip(clean(transition)),frame=clean(frame),physics=physical(env))
            for mode in ('summary','fault'):assert recovered[mode]==recovered['baseline']
            new_summary=envs['summary'].option_summary.snapshot()
            assert new_summary['summary_valid']and new_summary['source']['source_control_step']==0
            assert new_summary['source']['source_epoch']>old_summary['source']['source_epoch']
            assert not old_ids.intersection(o['evaluation_id']for o in new_summary['options'])
            reset_runs.append(dict(case=case_index,reset_control_physics_equal=True,
                previous_epoch=old_summary['source']['source_epoch'],next_epoch=new_summary['source']['source_epoch'],
                new_option_count=len(new_summary['options']),failure_counters_before_next_step=reset_counters))
        # Separately instrument snapshot allocation; do not contaminate timing with tracemalloc.
        guard=envs['summary'].option_summary;gc.collect();tracemalloc.start();guard.snapshot()
        snapshot_peak=tracemalloc.get_traced_memory()[1];tracemalloc.stop()
        stats={mode:{key:percentiles([r[key]for r in rows if r[key]is not None])
            for key in rows[0]}for mode,rows in timings.items()}
        result=dict(map=map_name,source_steps=len(runs),native_control_physics_equal=True,
            initialization_s=startup_s,fresh_full_step=percentiles(fresh),metrics=stats,timings=timings,runs=runs,
            reset_runs=reset_runs,reset_control_physics_equal=True,
            snapshot_python_peak_bytes=snapshot_peak,rss_highwater_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss if resource is not None else None,
            scope='fixed-Plan timings exclude generation; callback subtotal includes snapshot dispatch, excludes per-grid scalar tracking; no cost computation',
            inspection_only=True,planning_allowed=False,formal_comparison_qualified=False,total_cost=None)
        output=Path(_os.environ.get('NATIVE_SUMMARY_REPORT_DIR',str(tmp_path))).expanduser().resolve()
        output.mkdir(parents=True,exist_ok=True)
        with (output/(map_name+'_native_acceptance.json')).open('x')as f:json.dump(result,f,allow_nan=False,indent=2)
        print(json.dumps(dict(map=map_name,sources=len(runs),parity=True,metrics=stats,report=str(output))))



def test_step_finalizer_releases_on_native_error_without_swallowing_it():
    observer=NativeOptionSummaryV1('native-abort');guard,out=guarded_cycle(observer)
    # Leave a source active, including a PP strong reference.
    ego,lead=states();guard.begin_source(ego,lead);guard.begin_option(None,1,1.)
    pp=PP();guard.complete_rollout(pp,checked_start_s=0.,checked_end_s=.05,checked_sample_count=2,requested_count=2,termination_reason='horizon_reached')
    assert observer.pp_cache
    def native():raise RuntimeError('real native error')
    with pytest.raises(RuntimeError,match='real native error'):guard.wrap_step(native)()
    assert not observer.pp_cache and observer.data is None and observer.active is None
    snap=guard.snapshot();assert snap['observer_failure_reason']=='native_step_aborted'
    assert snap['observer_failures_total']==0 and snap['options']==[]



def test_native_failure_before_begin_source_does_not_return_old_header():
    observer=NativeOptionSummaryV1('pre-source-abort');guard,old=guarded_cycle(observer,step=7)
    assert old['source']['source_control_step']==7
    def native():raise RuntimeError('native before any source')
    with pytest.raises(RuntimeError,match='native before any source'):guard.wrap_step(native)()
    unavailable=guard.snapshot()
    assert unavailable['source']is None and unavailable['options']==[]
    assert unavailable['observer_failure_reason']=='native_step_aborted'
    assert unavailable['observer_failures_total']==0



def test_guard_invalidate_discards_owned_source_and_never_reuses_ids():
    import weakref
    observer=NativeOptionSummaryV1('reset-owned')
    guard,old=guarded_cycle(observer,step=0)
    ego,lead=states();guard.begin_source(ego,lead);guard.begin_option(None,1,1.)
    pp=PP();reference=weakref.ref(pp)
    guard.complete_rollout(pp,checked_start_s=0.,checked_end_s=.05,
        checked_sample_count=2,requested_count=2,termination_reason='horizon_reached')
    assert observer.pp_cache and observer.active is not None
    del pp
    guard.invalidate('env_reset')
    snap=guard.snapshot()
    assert snap['source']is None and not snap['summary_valid']
    assert snap['observer_failure_reason']=='env_reset'
    assert snap['options']==snap['groups']==snap['paths']==[]
    assert observer.data is None and observer.active is None and not observer.pp_cache
    assert reference()is None
    guard,good=guarded_cycle(guard,step=0)
    assert good['summary_valid']and good['source']['source_control_step']==0
    assert good['source']['source_epoch']>old['source']['source_epoch']
    assert good['options'][0]['evaluation_id']!=old['options'][0]['evaluation_id']
    assert good['groups'][0]['prediction_group_id']!=old['groups'][0]['prediction_group_id']


@pytest.mark.parametrize('fault',[None,'begin_option','bind_model'])
def test_repeated_invalidate_preserves_lifetime_counters_and_initialization_fault(fault):
    observer=NativeOptionSummaryV1('reset-counters')if fault is None else failing_observer(fault)
    guard,old=guarded_cycle(observer)
    counters=(guard.failures_total,dict(guard.failures_by_callback),guard.initialization_failure)
    epoch=observer.epoch
    for _ in range(3):
        guard.invalidate('env_reset');snap=guard.snapshot()
        assert not snap['summary_valid']and snap['source']is None and not snap['options']
        assert (guard.failures_total,guard.failures_by_callback,guard.initialization_failure)==counters
        assert observer.epoch==epoch
    guard.begin_source(*states());fresh=guard.snapshot()
    assert fresh['summary_valid']==(fault!='bind_model')
    if fault=='bind_model':assert fresh['observer_failure_reason']=='bind_model:RuntimeError'
    assert fresh['observer_failures_total']==old['observer_failures_total']


@pytest.mark.parametrize('failure_point',['tracker','sim'])
def test_public_reset_invalidates_before_native_reset_error(failure_point,monkeypatch):
    from f1tenth_benchmarks.research.overtaking import two_car_env as module
    observer=NativeOptionSummaryV1('reset-abort');guard,old=guarded_cycle(observer)
    assert old['summary_valid']
    def fail(*a,**k):raise RuntimeError('native reset failed')
    monkeypatch.setattr(module,'CoreLapTracker',fail if failure_point=='tracker'else lambda *a,**k:object())
    monkeypatch.setattr(module,'BudgetedDomainGenerator',lambda *a,**k:object())
    env=NS(option_summary=guard,vehicle=NS(max_speed=1.2),geometry=NS(reference=lambda s:dict(xy=[s,0.],psi=0.)),
        track=NS(control_path=np.array([[0.,0.],[1.,0.]])),start_s=[0.,1.],domain=object(),
        budget_s=.01,phase=2,length=10.,initial_speeds=None,sim=NS(reset=fail))
    with pytest.raises(RuntimeError,match='native reset failed'):module.TwoCarOvertakingEnv.reset(env)
    snap=guard.snapshot();assert not snap['summary_valid']and snap['source']is None
    assert snap['options']==snap['groups']==snap['paths']==[]
    assert snap['observer_failures_total']==0

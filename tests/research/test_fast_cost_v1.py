"""Portable Fast metric tests, synthetic and explicitly not vehicle validation."""
from copy import deepcopy
from types import SimpleNamespace
import json
import numpy as np
import pytest
from scipy.integrate import quad
from f1tenth_benchmarks.research.overtaking import fast_cost_v1 as m


def context(k=0.,geometry='g',revision='r'):
    domain=SimpleNamespace(metadata={'geometry_id':geometry},length=10.,arrays={'sites':np.arange(.05,10.,.1),'kappa':np.full(100,k)})
    return m.FastDomainContext.from_domain(domain,geometry_id=geometry,geometry_revision=revision)


def batch():
    source=dict(geometry_id='g',geometry_revision='r',frame_id='map',source_control_step=0,source_sim_time_s=1.,source_pose=[0.,0.,0.],plan_id=0)
    paths=[dict(candidate_id=i,path_type='reference_centerline'if i==3 else 'state_matched_trajectory',sampled_valid=True,footprint_sampled_valid=True,reference_s_origin=0.,points=[dict(x=0.,y=0.)],spline=dict(knots=[0.]*4+[3.]*4,coefficients=[0.]*4,degree=3))for i in range(1,6)]
    plan=dict(source,paths=paths,generator_settings={'lookahead_m':3.})
    options=[dict(candidate_id=1,target_speed_mps=v,safe=True,reason=None,min_pair_clearance_m=.15,relative_s_progress_m=v-.5,
                  evaluation_id='e'+str(i),prediction_group_id='group',requested_horizon_s=2.,checked_horizon_s=2.,evaluation_complete=True)for i,v in enumerate([1.,.8])]
    return dict(source=source,native_source=deepcopy(source),plan=plan,options=options)


def run(b=None,ctx=None):return m.evaluate_fast_cost_features(b or batch(),clearance_ref_m=.2,domain=ctx or context())


def test_straight_exact_value_and_no_weights():
    r=run();assert r['length_evaluations']==1
    for row in r['options']:
        assert row['fast_length_m']==pytest.approx(3.)
        assert row['fast_min_clearance_shortfall_m']==pytest.approx(.05)
        assert row['fast_native_progress_cost_m']<0
        assert row['comparison_status']=='eligible_for_exploratory_features'
        assert row['total_cost']is None and row['formal_comparison_qualified']is False
        assert row['inspection_only']and not row['planning_allowed']
    assert 'selected_candidate_id'not in r


def test_curve_offset_and_seam():
    b=batch();p=b['plan']['paths'][0];p['spline']['coefficients']=[.2]*4;p['reference_s_origin']=9.8
    assert run(b,context(.1))['options'][0]['fast_length_m']==pytest.approx(2.94)


def test_spline_origin_precedence_and_invalid_origin():
    b=batch();p=b['plan']['paths'][0];p['reference_s_origin']=None
    assert run(b)['options'][0]['fast_length_m']is None
    p['spline']['source_s_origin']=.2
    assert run(b)['options'][0]['fast_length_m']==pytest.approx(3.)


def test_detour_convergence_to_offline_math():
    b=batch();p=b['plan']['paths'][0];p['spline']['coefficients']=[0.,.3,.3,0.]
    exact=quad(lambda s:np.hypot(1.,.3*(1-2*s/3)),0,3)[0]
    results=[m.evaluate_fast_cost_features(b,clearance_ref_m=.2,domain=context(),length_step_m=h)['options'][0]['fast_length_m']for h in [.2,.1,.02]]
    assert results[0]>results[1]>results[2]>3.
    assert abs(results[-1]-exact)<1e-5


def test_existing_pp_preferred_and_different_speeds_not_mixed(monkeypatch):
    b=batch();b['tracking_geometry']={1:dict(l2s=[1.,4.])}
    def forbidden(*a,**k):raise AssertionError('spline unnecessarily re-evaluated')
    monkeypatch.setattr(m,'BSpline',forbidden)
    r=run(b);assert [o['fast_length_m']for o in r['options']]==[3.,3.]
    assert r['options'][0]['fast_native_progress_cost_m']!=r['options'][1]['fast_native_progress_cost_m']


def test_no_domain_no_reconstruction():
    r=m.evaluate_fast_cost_features(batch(),clearance_ref_m=.2)
    assert r['options'][0]['fast_length_m']is None
    assert r['options'][0]['fast_min_clearance_shortfall_m']is not None


def test_polyline_reuse():
    b=batch();p=b['plan']['paths'][0];del p['spline'];p['points']=[dict(x=0.,y=0.),dict(x=3.,y=4.)]
    assert run(b)['options'][0]['fast_length_m']==5.


@pytest.mark.parametrize('field,value',[('geometry_id','other'),('geometry_revision','other'),('frame_id','odom'),('source_control_step',1),('source_sim_time_s',2.),('source_pose',[1.,0.,0.]),('plan_id',1)])
def test_source_join_mismatch(field,value):
    b=batch();b['native_source'][field]=value;r=run(b)
    assert r['errors']
    assert all(o['fast_length_m']is None and o['fast_native_progress_cost_m']is None for o in r['options'])


def test_plan_order_and_geometry_context():
    b=batch();b['plan']['paths'].reverse();assert run(b)['errors']==['candidate_order_or_id_mismatch']
    assert run(batch(),context(revision='other'))['errors']==['domain_revision_mismatch']


@pytest.mark.parametrize('kind',['unsafe','unknown','partial','missing_end','missing_group','reference','rejected','footprint'])
def test_statuses_not_upgraded(kind):
    b=batch();o=b['options'][0]
    if kind=='unsafe':o.update(safe=False,reason='predicted_pair_clearance')
    elif kind=='unknown':o['safe']=None
    elif kind=='partial':o.update(evaluation_complete=False,checked_horizon_s=.5)
    elif kind=='missing_end':del o['checked_horizon_s']
    elif kind=='missing_group':del o['prediction_group_id']
    elif kind=='reference':o['candidate_id']=3
    elif kind=='rejected':b['plan']['paths'][0]['sampled_valid']=False
    else:b['plan']['paths'][0]['footprint_sampled_valid']=None
    row=run(b)['options'][0];assert row['comparison_status']=='not_comparable'
    assert row['formal_comparison_qualified']is False
    if kind=='unsafe':assert row['native_reason']=='predicted_pair_clearance'
    if kind=='reference':assert row['reference_only']and row['length_scope']=='reference_geometry_only'


@pytest.mark.parametrize('value',[None,float('nan'),float('inf')])
def test_missing_numeric_never_zero(value):
    b=batch();b['options'][0].update(min_pair_clearance_m=value,relative_s_progress_m=value)
    row=run(b)['options'][0];assert row['fast_min_clearance_shortfall_m']is None and row['fast_native_progress_cost_m']is None
    json.dumps(run(b),allow_nan=False)


def test_signed_clearance_and_negative_progress():
    b=batch();b['options'][0].update(min_pair_clearance_m=-.1,relative_s_progress_m=-.3)
    row=run(b)['options'][0];assert row['fast_min_clearance_shortfall_m']==pytest.approx(.3)
    assert row['fast_native_progress_cost_m']==.3


def test_stale_and_future():
    b=batch()
    for now in [0.,3.]:
        r=m.evaluate_fast_cost_features(b,clearance_ref_m=.2,domain=context(),now_sim_time_s=now,max_age_s=.2)
        assert r['errors']==['future_or_stale_source']


def test_raceline_missing_plan_retained():
    b=batch();b['plan']=None;b['options']=[dict(candidate_id=None,reference='raceline',safe=True,target_speed_mps=1.,min_pair_clearance_m=.3,relative_s_progress_m=.5)]
    row=run(b)['options'][0];assert row['reference_only']and row['fast_length_m']is None
    assert row['fast_min_clearance_shortfall_m']==0. and row['evaluation_id']is None


def test_no_mutation_or_historical_trust():
    b=batch();before=deepcopy(b);r=run(b);assert b==before
    assert 'metadata_join' in r['source_binding_level'];json.dumps(r,allow_nan=False)


def test_no_expensive_imports():
    from pathlib import Path
    source=Path(m.__file__).read_text()
    for forbidden in ('import hashlib','import json','import subprocess','import os','exact_projection','offline_rollout','two_car_decision','two_car_env','path_length_feature'):
        assert forbidden not in source


def test_invalid_speed_does_not_poison_shared_length():
    b=batch();b['options'][0]['target_speed_mps']=None
    rows=run(b)['options'];assert rows[0]['fast_length_m']is None
    assert rows[1]['fast_length_m']==3.


def test_bad_source_and_horizon_json_nulls():
    b=batch();b['source']['source_pose']=[float('nan'),0,0]
    assert run(b)['source']is None;json.dumps(run(b),allow_nan=False)
    b=batch();b['options'][0]['checked_horizon_s']=float('nan')
    assert run(b)['options'][0]['checked_horizon_s']is None
    json.dumps(run(b),allow_nan=False)


def test_raceline_before_any_plan():
    b=batch();b['plan']=None;b['source']['plan_id']=None;b['native_source']['plan_id']=None
    b['options']=[dict(candidate_id=None,reference='raceline',safe=True,target_speed_mps=1.,min_pair_clearance_m=.15)]
    row=run(b)['options'][0];assert row['fast_min_clearance_shortfall_m']==pytest.approx(.05)
    assert row['comparison_status']=='not_comparable'and row['reference_only']


def test_invalid_option_schema_rejected():
    b=batch();b['options']={}
    with pytest.raises(ValueError,match='invalid_native_options'):run(b)


@pytest.mark.parametrize('missing', ['length', 'risk', 'progress', None])
def test_light_feature_schema_does_not_invent_optional_features(missing):
    b=batch()
    if missing=='length':
        for path in b['plan']['paths']:path['spline']=None
    if missing=='risk':b['options'][0]['min_pair_clearance_m']=None
    if missing=='progress':b['options'][0]['relative_s_progress_m']=None
    before=deepcopy(b);r=run(b);row=r['options'][0]
    assert r['feature_schema_version']==row['feature_schema_version']==1
    expected={'fast_length','fast_risk','fast_progress'}-({'fast_'+missing}if missing else set())
    assert set(row['available_features'])==expected
    assert row['optional_features']=={} and row['total_cost']is None
    assert row['feature_method']['fast_risk']=='native_min_signed_clearance_shortfall_m'
    assert b==before
    json.dumps(r,allow_nan=False)


def test_core_and_summary_adapter_import_without_native_runtime(tmp_path):
    import pathlib,subprocess,sys
    base=pathlib.Path(__file__).resolve().parents[2]
    # A fresh interpreter actively forbids loading repository native runtime.
    script="""
import sys,importlib.abc
class BlockNative(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if fullname.startswith(('f1tenth_benchmarks.simulator','simulator','rclpy')) or fullname.rsplit('.',1)[-1] in ('two_car_env','two_car_decision','dynamics_simulator','pure_pursuit','rollout_diagnostics_v1'):
            raise AssertionError('native runtime import: '+fullname)
sys.meta_path.insert(0,BlockNative())
from f1tenth_benchmarks.research.overtaking.fast_cost_v1 import fast_risk,fast_progress
from f1tenth_benchmarks.research.overtaking.fast_cost_summary_adapter_v1 import adapt_native_option_summary
assert fast_risk(.15,.2)>0 and fast_progress(.5)==-.5
print('pure-data import and computation passed')
"""
    r=subprocess.run([sys.executable,'-c',script],cwd=base,text=True,capture_output=True)
    assert r.returncode==0,r.stderr
    assert 'pure-data import and computation passed'in r.stdout

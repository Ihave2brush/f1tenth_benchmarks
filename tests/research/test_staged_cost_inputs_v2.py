from copy import deepcopy
import json
import pytest
from test_path_length_feature_v1 import case
from runtime_cost_test_support_v1 import case as runtime_case
from f1tenth_benchmarks.research.overtaking.path_length_feature_v1 import evaluate_path_length_features
from f1tenth_benchmarks.research.overtaking.staged_cost_inputs_v2 import PlanLengthCacheV2,prepare_plan_lengths_v2,component_readiness_v2,plan_ready_key
from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import evaluate_runtime_cost_core,prepare_projection_bundle

@pytest.mark.parametrize('kind,amplitude,offset',[('straight',0.,0.),('straight',.5,0.),('circle',0.,.3),('variable',.2,.1)])
def test_same_exact_integral_and_checks(kind,amplitude,offset):
 p,g=case(kind,amplitude=amplitude,offset=offset);before=deepcopy(p)
 old=evaluate_path_length_features(p,g);new=prepare_plan_lengths_v2(p,g,revision='r1')
 for a,b in zip(old['paths'],new['length_result']['paths']):
  assert a['candidate_id']==b['candidate_id'] and a['reason']==b['reason']
  assert a['frenet_integral_length_m']==pytest.approx(b['frenet_integral_length_m'],abs=1e-12)
  assert len(b['xy_lengths'])==1 and b['quadrature_difference_estimate_m']==a['quadrature_difference_estimate_m']
 assert p==before and not new['historical_authentication_verified']

def test_cache_roundtrip_and_capacity():
 p,g=case();cache=PlanLengthCacheV2(g.geometry_id,'map','r1',capacity=2)
 for i in range(3):
  q=deepcopy(p);q['plan_id']=i;cache.install(json.loads(json.dumps(prepare_plan_lengths_v2(q,g,revision='r1'))))
 assert cache.stats()['entries']==2 and cache.evictions==1
 p['plan_id']=0;assert cache.get(p)==(None,None)
 p['plan_id']=2;assert cache.get(p)[0] is not None

@pytest.mark.parametrize('field',['source_sim_time_s','source_pose','geometry_id','frame_id','sampled_valid','spline','candidate_order'])
def test_full_plan_identity_invalidation(field):
 p,g=case();cache=PlanLengthCacheV2(g.geometry_id,'map','r1');cache.install(prepare_plan_lengths_v2(p,g,revision='r1'));q=deepcopy(p)
 if field=='source_sim_time_s':q[field]+=.1
 elif field=='source_pose':q[field][0]+=.01
 elif field=='geometry_id':q[field]='different'
 elif field=='frame_id':q[field]='other'
 elif field=='sampled_valid':q['paths'][0][field]=False
 elif field=='spline':q['paths'][0][field]['coefficients'][2]+=.1
 else:q['paths'].reverse()
 if field=='geometry_id':
  with pytest.raises(ValueError):cache.get(q)
 else:assert cache.get(q)==(None,None)

def test_same_plan_different_speeds_share_preparation():
 p,g=case();cache=PlanLengthCacheV2(g.geometry_id,'map','r1');cache.install(prepare_plan_lengths_v2(p,g,revision='r1'))
 for speed in (.5,1.,1.2):assert cache.get(p)[0].entries[1]==pytest.approx(3.)
 assert cache.hits==3 and cache.stats()['entries']==1

@pytest.mark.parametrize('field',['revision','geometry_id','frame_id','binding','plan_key','values'])
def test_inconsistent_prepared_rejected(field):
 p,g=case();value=prepare_plan_lengths_v2(p,g,revision='r1')
 if field=='binding':value[field]['plan_sha256']='bad'
 elif field=='plan_key':value[field]=('bad',)
 elif field=='values':value[field][1]=float('nan')
 else:value[field]='bad'
 with pytest.raises((ValueError,TypeError)):PlanLengthCacheV2(g.geometry_id,'map','r1').install(value)

def test_native_rejected_and_reference_not_upgraded():
 p,g=case(reference=True);p['paths'][0].update(sampled_valid=False,reason='native_reject')
 new=prepare_plan_lengths_v2(p,g,revision='r1');rows=new['length_result']['paths']
 assert rows[0]['frenet_integral_length_m']is None and rows[0]['reason']=='native_reject'
 assert rows[2]['reference_only'] and not rows[2]['eligible_for_control']

@pytest.mark.parametrize('native_safe',[True,False,None])
def test_risk_progress_do_not_wait_for_length_or_approve_safety(native_safe):
 record,ctx=runtime_case();record['source']['ego_state']['valid']=True;record['source']['lead_state']['valid']=True;record['options'][0]['native_safe']=native_safe;before=deepcopy(record)
 out=component_readiness_v2(evaluate_runtime_cost_core(record,ctx,projection_bundle=prepare_projection_bundle(record,ctx)))
 row=out['options'][0]
 assert row['length_m']is None and row['length_status']=='unavailable'
 assert row['risk_status']=='available' and row['progress_status']=='available'
 assert row['native_safe']is native_safe and not row['formal_comparison_qualified'] and not row['planning_allowed']
 assert not row['three_components_ready_for_inspection']and out['total_cost']is None and record==before
 json.dumps(out,allow_nan=False)

def test_missing_samples_never_become_zero_cost():
 record,ctx=runtime_case();record['options'][0]['samples']=[];record['options'][0]['evaluation_complete']=False
 result=component_readiness_v2(evaluate_runtime_cost_core(record,ctx))
 assert result['options'][0]['risk_status']=='unavailable' and result['options'][0]['risk_m2_s']is None
 assert result['options'][0]['progress_status']=='unavailable'

def test_partial_integrals_stay_partial():
 r,c=runtime_case()
 for role in ('ego_state','lead_state'):r['source'][role]['valid']=True
 o=r['options'][0];o['samples']=o['samples'][:-1];o['evaluation_complete']=False;o['last_integrated_t_s']=.05
 out=component_readiness_v2(evaluate_runtime_cost_core(r,c,projection_bundle=prepare_projection_bundle(r,c)))['options'][0]
 assert out['risk_status']=='partial' and out['progress_status']=='partial'
 assert out['risk_m2_s']is None and out['progress_m_s']is None and not out['three_components_ready_for_inspection']

def test_reference_modeled_progress_and_invalid_source_remain_separate():
 r,c=runtime_case()
 for role in ('ego_state','lead_state'):r['source'][role]['valid']=True
 r['plan_snapshot']['paths'][0]['path_type']='reference_centerline';r['options'][0]['source_path_type']='reference_centerline';r['options'][0]['reference_only']=True
 result=component_readiness_v2(evaluate_runtime_cost_core(r,c,projection_bundle=prepare_projection_bundle(r,c)))['options'][0]
 assert result['status']=='reference_only'and result['progress_status']=='available'and result['progress_scope']=='modeled_ego_rollout'
 assert result['length_scope']=='reference_geometry_only'and not result['formal_comparison_qualified']
 r['source']['ego_state']['valid']=False
 result=component_readiness_v2(evaluate_runtime_cost_core(r,c))['options'][0]
 assert result['risk_status']=='unavailable'and result['risk_m2_s']is None

def test_invalid_runtime_join_cannot_advertise_valid_length():
 from test_realtime_cost_core_v1 import ready
 r,c,length,projection=ready();r['source']['source_sim_time_s']+=.1
 original=evaluate_runtime_cost_core(r,c,length_cache=length,projection_bundle=projection)
 assert original['options'][0]['length_m']is None and original['options'][0]['reasons']
 row=component_readiness_v2(original)['options'][0]
 assert row['length_m']is None and row['length_status']=='unavailable'
 assert row['length_reason']=='invalid_source_contract'
 assert row['risk_status']=='unavailable' and row['progress_status']=='unavailable'
 assert not row['three_components_ready_for_inspection'] and row['status']=='rejected'

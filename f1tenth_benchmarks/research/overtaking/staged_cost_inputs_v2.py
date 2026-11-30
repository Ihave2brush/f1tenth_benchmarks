"""Versioned read-only plan-ready length and independent component readiness.

No new cost formula. Full Plan-value keys are content joins, not authentication.
All hashing/binding work below belongs in a background worker, never Planner.
"""
from collections import OrderedDict
from copy import deepcopy
import math
from time import perf_counter
from .realtime_cost_core_v1 import tree
from .realtime_cost_inputs_v1 import prepare_runtime_length_cache
from .path_length_feature_v1 import evaluate_path_length_features,_verify_v2_in_memory

FLAGS=dict(inspection_only=True,planning_allowed=False,formal_comparison_qualified=False)
SCHEMA='plan_ready_length_v2/1'

def plan_ready_key(plan,geometry_id,revision):
    if not isinstance(revision,str) or not revision:raise ValueError('geometry_revision_required')
    if not isinstance(plan,dict) or plan.get('geometry_id')!=geometry_id:raise ValueError('plan_geometry_mismatch')
    return (revision,geometry_id,tree(plan))

def prepare_plan_lengths_v2(plan,geometry,*,revision):
    started=perf_counter();key=plan_ready_key(plan,geometry.geometry_id,revision)
    # Same 16/32 Gauss rule, knot/seam splitting, origin/pose/chart and binding
    # checks. The .02/.01 XY density reports are diagnostic, NOT the cost integral.
    result=evaluate_path_length_features(plan,geometry,sampling_steps_m=(.05,))
    values={p['candidate_id']:p['frenet_integral_length_m'] for p in result['paths'] if p['frenet_integral_length_m'] is not None}
    return dict(schema=SCHEMA,plan_key=key,plan_snapshot=deepcopy(plan),geometry_id=geometry.geometry_id,frame_id=(result.get('plan_binding')or{}).get('source',{}).get('frame_id'),revision=revision,
        binding=result['plan_binding'],binding_status=result['binding_status'],values=values,length_result=result,
        preparation_s=perf_counter()-started,source_classification='background_plan_snapshot_audit_time_binding',historical_authentication_verified=False,**FLAGS)

class PlanLengthCacheV2:
    def __init__(self,geometry_id,frame_id,revision,*,capacity=4):
        if type(capacity)is not int or capacity<1:raise ValueError('bounded_cache_capacity_required')
        self.geometry_id=geometry_id;self.frame_id=frame_id;self.revision=revision;self.capacity=capacity;self.entries=OrderedDict();self.hits=0;self.misses=0;self.evictions=0
    def install(self,prepared):
        if prepared.get('schema')!=SCHEMA:raise ValueError('length_schema_mismatch')
        if (prepared.get('geometry_id'),prepared.get('frame_id'),prepared.get('revision'))!=(self.geometry_id,self.frame_id,self.revision):raise ValueError('geometry_frame_revision_mismatch')
        plan=prepared['plan_snapshot'];key=plan_ready_key(plan,self.geometry_id,self.revision)
        if key!=tree(prepared.get('plan_key')):raise ValueError('length_plan_content_mismatch')
        metadata=dict(geometry_id=self.geometry_id,frame_id=self.frame_id)
        if prepared.get('binding') is None:raise ValueError('missing_length_binding')
        _verify_v2_in_memory(plan,metadata,prepared['binding'])
        raw_values=prepared.get('values')
        if not isinstance(raw_values,dict):raise ValueError('invalid_length_values')
        try:
            if any(type(k)not in(int,str) or str(int(k))!=str(k)for k in raw_values):raise ValueError('invalid_candidate_id')
            values={int(k):v for k,v in raw_values.items()}
            if len(values)!=len(raw_values):raise ValueError('duplicate_candidate_id')
        except (ValueError,TypeError):raise ValueError('invalid_length_candidate_ids')
        expected={r['candidate_id']:r['frenet_integral_length_m'] for r in prepared['length_result']['paths'] if r['frenet_integral_length_m']is not None}
        if values!=expected:raise ValueError('length_values_result_mismatch')
        if any(not isinstance(v,(int,float)) or isinstance(v,bool) or not math.isfinite(v) or v<=0 for v in values.values()):raise ValueError('invalid_length_values')
        # This verifies content consistency of trusted local producer output;
        # it does not independently recalculate geometry or authenticate history.
        cache=prepare_runtime_length_cache(plan,self.geometry_id,values,method='cached_frenet_integral')
        self.entries.pop(key,None);self.entries[key]=(cache,deepcopy(prepared))
        while len(self.entries)>self.capacity:self.entries.popitem(last=False);self.evictions+=1
    def get(self,plan):
        if plan is None:self.misses+=1;return None,None
        key=plan_ready_key(plan,self.geometry_id,self.revision)
        if key not in self.entries:self.misses+=1;return None,None
        self.hits+=1;item=self.entries.pop(key);self.entries[key]=item;return item
    def stats(self):return dict(entries=len(self.entries),capacity=self.capacity,hits=self.hits,misses=self.misses,evictions=self.evictions)

def component_readiness_v2(result):
    """Availability for inspection, independent from native safety/eligibility.

    Retain all original Core fields, nulls, partial values and native outcomes.
    C3 length is reference geometry; projected Progress is modeled ego motion.
    """
    output=deepcopy(result);output['component_schema']='independent_cost_readiness_v2/1'
    for row in output['options']:
        row['length_status']=('available_reference_geometry' if row['reference_only'] else 'available_geometry') if row['length_m']is not None else 'unavailable'
        row['risk_status']='available' if row['risk_m2_s']is not None else 'partial' if row['partial_risk_m2_s']is not None else 'unavailable'
        row['progress_status']='available' if row['progress_m_s']is not None else 'partial' if row['partial_progress_m_s']is not None else 'unavailable'
        row['progress_scope']='modeled_ego_rollout' if row['progress_status']!='unavailable' else None
        row['three_components_ready_for_inspection']=bool(row['length_m']is not None and row['risk_status']=='available' and row['progress_status']=='available')
        row.update(FLAGS)
    output['total_cost']=None;output.update(FLAGS);return output

"""Opt-in small native observation: no control callbacks, IO, hashes or rollout.

IDs identify actual instrumented calls in a caller-named run, not authentication.
No poses/time-series rollout is copied. PP references are source-bounded and
excluded from the small owned snapshot.
"""
from copy import deepcopy
from functools import wraps
import math
import numpy as np

FLAGS=dict(inspection_only=True,planning_allowed=False,formal_comparison_qualified=False,total_cost=None)


def finite(x):
    return isinstance(x,(int,float,np.number)) and not isinstance(x,(bool,np.bool_)) and math.isfinite(x)


def value(x):return float(x)if finite(x)else None


class NativeOptionSummaryV1:
    def __init__(self,run_id):
        if not isinstance(run_id,str)or not run_id:raise ValueError('explicit_run_id_required')
        self.run_id=run_id;self.epoch=-1;self.context=None;self.model=None;self.data=None
        self.active=None;self.pp_cache={}

    def bind_context(self,*,map_id,geometry_id,geometry_revision,frame_id):
        if not all(isinstance(x,str)and x for x in (map_id,geometry_id,geometry_revision))or frame_id!='map':
            raise ValueError('explicit_native_map_context_required')
        self.context=dict(map_id=map_id,geometry_id=geometry_id,geometry_revision=geometry_revision,frame_id=frame_id)

    def bind_model(self,*,sample_dt_s,body_radius_m,pair_threshold_m,wall_threshold_m):
        self.model=dict(sample_dt_s=sample_dt_s,body_radius_m=body_radius_m,
                        pair_threshold_m=pair_threshold_m,wall_threshold_m=wall_threshold_m)

    def begin_source(self,ego,lead):
        self.epoch+=1;self.active=None;self.pp_cache={}
        source=dict(run_id=self.run_id,source_epoch=self.epoch,source_control_step=ego.get('control_step'),
                    source_sim_time_s=ego.get('sim_time_s'),source_pose=list(ego.get('pose',[])),
                    lead_source_pose=list(lead.get('pose',[])),lead_source_sim_time_s=lead.get('sim_time_s'),plan_id=None)
        errors=[]
        if self.context is None:errors.append('missing_native_context')
        if (type(source['source_control_step'])is not int or not finite(source['source_sim_time_s'])
            or len(source['source_pose'])!=3 or not all(finite(x)for x in source['source_pose'])
            or lead.get('control_step')!=source['source_control_step']
            or source['lead_source_sim_time_s']!=source['source_sim_time_s']):errors.append('invalid_or_mixed_source')
        self.data=dict(schema='native_option_summary_v1',version=1,source=dict(source,**(self.context or {})),
            model=dict(self.model or {}),groups=[],paths=[],options=[],errors=errors,
            identity_evidence='actual_native_call_capture_not_content_or_historical_authentication',**FLAGS)

    def attach_plan(self,plan):
        if self.data is None:return
        if plan is None:return
        src=self.data['source']
        for key in ('source_control_step','source_sim_time_s','source_pose','geometry_id'):
            if plan.get(key)!=src.get(key):self.data['errors'].append('plan_source_mismatch:'+key)
        src['plan_id']=plan.get('plan_id')

    def begin_group(self,kind,times,lead_poses,lead_rate):
        if self.data is None:return None
        grid=np.asarray(times);poses=np.asarray(lead_poses)
        if (grid.ndim!=1 or not len(grid)or not np.isfinite(grid).all()or np.any(np.diff(grid)<=0)
            or poses.shape!=(len(grid),3)):
            self.data['errors'].append('invalid_native_prediction_group');return None
        prefix=f'{self.run_id}:s{self.epoch}:g{len(self.data["groups"])}'
        group=dict(prediction_group_id=prefix,requested_time_grid_id=prefix+':grid',kind=kind,
            source_plan_id=self.data['source']['plan_id'],requested_sample_times_s=grid.tolist(),
            requested_start_s=float(grid[0]),requested_horizon_s=float(grid[-1]),
            lead_prediction_count=len(poses),lead_s_rate_mps=value(lead_rate),
            identity_evidence='assigned_at_actual_predict_lead_call')
        self.data['groups'].append(group);return group

    def begin_option(self,group,candidate_id,speed,*,path_type=None,reference=None):
        if self.data is None:return
        index=len(self.data['options']);prefix=f'{self.run_id}:s{self.epoch}:e{index}'
        self.active=dict(option_index=index,evaluation_id=prefix,prediction_group_id=group['prediction_group_id']if group else None,
            requested_time_grid_id=group['requested_time_grid_id']if group else None,
            source_plan_id=self.data['source']['plan_id'],candidate_id=candidate_id,target_speed_mps=value(speed),
            path_type=path_type,reference=reference,reference_only=path_type=='reference_centerline'or reference=='raceline',
            rollout_attempted=False,checked_start_s=None,checked_end_s=None,checked_sample_count=0,
            evaluation_complete=False,partial=False,termination_reason='not_run',path_id=None,**FLAGS)

    def complete_rollout(self,pp,*,checked_start_s,checked_end_s,checked_sample_count,requested_count,termination_reason,polyline_length_m=None):
        if self.active is None:return
        option=self.active
        # Keep a strong source-local reference: Python id reuse cannot alias paths.
        key=(id(pp),option['candidate_id'],option['source_plan_id'])
        if key not in self.pp_cache:
            method='native_existing_path_s_total' if finite(polyline_length_m) else 'native_pp_l2s_sum_sqrt'
            length=value(polyline_length_m)
            if length is None:
                try:
                    l2s=np.asarray(getattr(pp,'l2s',None),float)
                    length=float(np.sqrt(l2s).sum())if l2s.ndim==1 and len(l2s)and np.isfinite(l2s).all()and np.all(l2s>=0)else None
                except (TypeError,ValueError):
                    length=None
            path=dict(path_id=f'{self.run_id}:s{self.epoch}:p{len(self.pp_cache)}',candidate_id=option['candidate_id'],
                source_plan_id=option['source_plan_id'],reference_only=option['reference_only'],
                polyline_length_m=length,method=method,point_count=len(pp.path))
            self.pp_cache[key]=(pp,path);self.data['paths'].append(path)
        path=self.pp_cache[key][1]
        complete=termination_reason=='horizon_reached'and checked_sample_count==requested_count
        option.update(rollout_attempted=True,checked_start_s=checked_start_s,checked_end_s=checked_end_s,
            checked_sample_count=checked_sample_count,evaluation_complete=complete,
            partial=not complete,termination_reason=termination_reason,path_id=path['path_id'],
            evaluation_scope='native_pair_grid_with_short_circuit_wall_gate')

    def finish_option(self,result):
        if self.active is None:return
        self.active.update(native_safe=result.get('safe'),native_reason=result.get('reason'),
            first_rejection_s=value(result.get('first_rejection_s')),min_pair_clearance_m=value(result.get('min_pair_clearance_m')),
            relative_s_progress_m=value(result.get('relative_s_progress_m')))
        if not self.active['rollout_attempted']:
            self.active['termination_reason']='not_run:'+str(result.get('reason')or'unknown')
        self.data['options'].append(self.active);self.active=None

    def finish_source(self):
        self.pp_cache.clear()  # release PP ownership; data contains scalar summaries only

    def snapshot(self):
        return deepcopy(self.data)  # bounded small summary, never a Plan/rollout copy


class OptionSummaryGuardV1:
    """Contain observer Exceptions at observation boundaries only.

    Not a sandbox: callbacks must be read-only and must terminate. BaseException,
    process death, native faults and permanent resource exhaustion are not caught.
    A failed source is discarded as a whole, never returned as partial success.
    """
    def __init__(self, observer):
        self.observer = observer
        self.source = None
        self.context = {}
        self.failures_total = 0
        self.failures_by_callback = {}
        self.failure = None
        self.initialization_failure = None
        self.sequence = -1

    def _release(self, *, discard=False):
        # Base recorder storage only: do not call another user callback to clean up.
        self.observer.pp_cache = {}
        self.observer.active = None
        if discard:
            self.observer.data = None

    def _failed(self, name, error):
        self.failures_total += 1
        self.failures_by_callback[name] = self.failures_by_callback.get(name, 0) + 1
        self.failure = name + ':' + type(error).__name__
        if name in ('bind_context', 'bind_model'):
            self.initialization_failure = self.failure
        self._release(discard=True)

    def _invoke(self, name, *args, **kwargs):
        if self.failure is not None:
            return None
        try:
            return getattr(self.observer, name)(*args, **kwargs)
        except Exception as error:
            self._failed(name, error)
            return None

    def invalidate(self, reason='env_reset'):
        """Discard delivery state without rewinding IDs or lifetime counters.

        No observer callback is executed. Keep context/model and initialization
        failures; the next begin_source establishes a fresh source epoch.
        """
        self.source = None
        self.failure = reason
        self._release(discard=True)

    def bind_context(self, **context):
        self.context = dict(context)
        return self._invoke('bind_context', **context)

    def bind_model(self, **model):
        return self._invoke('bind_model', **model)

    def begin_source(self, ego, lead):
        self._release(discard=True)
        self.sequence += 1
        self.failure = self.initialization_failure
        # This header belongs to the attempted current source even if begin_source
        # fails before the observer writes anything. It creates no evaluation IDs.
        self.source = dict(self.context, run_id=self.observer.run_id,
            observer_source_sequence=self.sequence,
            source_control_step=ego.get('control_step'),
            source_sim_time_s=ego.get('sim_time_s'),
            source_pose=list(ego.get('pose', [])), plan_id=None)
        return self._invoke('begin_source', ego, lead)

    def attach_plan(self, plan):
        return self._invoke('attach_plan', plan)

    def begin_group(self, *args, **kwargs):
        return self._invoke('begin_group', *args, **kwargs)

    def begin_option(self, *args, **kwargs):
        return self._invoke('begin_option', *args, **kwargs)

    def complete_rollout(self, *args, **kwargs):
        return self._invoke('complete_rollout', *args, **kwargs)

    def finish_option(self, result):
        return self._invoke('finish_option', result)

    def finish_source(self):
        self._invoke('finish_source')
        self._release(discard=self.failure is not None)

    def wrap_step(self, native_step):
        """Opt-in finalizer: native errors propagate, observer storage is released."""
        @wraps(native_step)
        def observed_step(*args, **kwargs):
            self.source = None  # no previous header if native fails before begin_source
            self._release(discard=True)
            completed = False
            try:
                result = native_step(*args, **kwargs)
                completed = True
                return result
            finally:
                if not completed:
                    # This is not counted or swallowed as an observer exception.
                    self.failure = 'native_step_aborted'
                self._release(discard=self.failure is not None)
        return observed_step

    def _invalid_snapshot(self):
        return dict(schema='native_option_summary_v1', version=1,
            source=deepcopy(self.source), model={}, groups=[], paths=[], options=[],
            errors=['observer_unavailable:' + (self.failure or 'no_current_source')],
            summary_valid=False, observer_status='unavailable',
            observer_failure_reason=self.failure or 'no_current_source',
            observer_failures_total=self.failures_total,
            observer_failures_by_callback=dict(self.failures_by_callback), **FLAGS)

    def snapshot(self):
        if self.source is None or self.failure is not None:
            return self._invalid_snapshot()
        data = self._invoke('snapshot')
        if self.failure is not None:
            return self._invalid_snapshot()
        try:
            expected = {k: v for k, v in self.source.items()
                        if k not in ('observer_source_sequence', 'plan_id')}
            valid = (isinstance(data, dict)
                and data.get('schema') == 'native_option_summary_v1'
                and data.get('version') == 1
                and all(isinstance(data.get(k), list) for k in ('groups', 'paths', 'options', 'errors'))
                and isinstance(data.get('source'), dict)
                and all(data['source'].get(k) == v for k, v in expected.items()))
            if not valid:
                raise ValueError('malformed or stale observer snapshot')
        except Exception as error:
            self._failed('snapshot', error)
            return self._invalid_snapshot()
        data.update(summary_valid=not bool(data.get('errors')),
            observer_status='available', observer_failure_reason=None,
            observer_failures_total=self.failures_total,
            observer_failures_by_callback=dict(self.failures_by_callback), **FLAGS)
        return data


def guard_option_summary(observer):
    """One shared guard per Env/Selector; None keeps the native disabled path."""
    if observer is None or isinstance(observer, OptionSummaryGuardV1):
        return observer
    return OptionSummaryGuardV1(observer)

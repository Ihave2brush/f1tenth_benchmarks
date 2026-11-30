"""Isolated two-process plan-ready / risk-progress shadow scheduler.

Uses V1 owned depth-one SharedSlot; no native controls, IO or new cost formula.
Local trusted pickle only. Lifecycle waits never run inside Planner callbacks.
"""
from collections import OrderedDict
import multiprocessing as mp
import os,pickle,resource
from time import monotonic_ns,perf_counter,sleep
from .live_cost_shadow_v1 import SharedSlot,BoundedBytes,completion_status
from .staged_cost_inputs_v2 import FLAGS,PlanLengthCacheV2,plan_ready_key,prepare_plan_lengths_v2,component_readiness_v2
from .track_data import TrackData
from .realtime_cost_inputs_v1 import RuntimeCostContext
from .realtime_cost_core_v1 import evaluate_runtime_cost_core
from .exact_projection_accelerator_v1 import ExactGeometryView,prepare_exact_projection,exact_compiled_ray
from .rollout_diagnostics_v1 import validate_record
from ..core.geometry.tracker import TrackingOptions


def _open_context(config):
    track=TrackData(config['geometry_dir'],config['map_yaml'])
    if track.provenance['manifest_sha256']!=config['revision']:raise ValueError('geometry_revision_mismatch')
    return track

def _send(slot,value,seq):return slot.put(pickle.dumps(dict(value,**FLAGS),protocol=5),seq)
def _cpu():
    u=resource.getrusage(resource.RUSAGE_SELF);return u.ru_utime+u.ru_stime,u.ru_maxrss

def _status(elapsed,age,config,budget):
    return completion_status(elapsed,age,dict(processing_budget_s=config[budget],max_age_s=config['max_age_s']))

def _fault(job,config,budget):
    """Explicit test injection, never inferred from ordinary machine speed."""
    fault=job.get('fault')
    if fault is not None and (not config.get('allow_fault_injection') or fault not in ('delay','crash','overrun','stale')):
        raise ValueError('fault_injection_disabled')
    if fault=='crash':os._exit(17)
    if fault=='delay':sleep(config.get('fault_delay_s',.3))
    if fault=='overrun':sleep(2*config[budget])
    if fault=='stale':sleep(2*config['max_age_s'])


def _length_worker(specs,stop,config):
    inp,out,updates=[SharedSlot(x)for x in specs];job=None
    try:
        started=perf_counter();track=_open_context(config);g=track.geometry;cache=PlanLengthCacheV2(g.geometry_id,track.manifest['frame_id'],config['revision'],capacity=config['length_cache_capacity'])
        _send(out,dict(kind='ready',worker='length',initialization_s=perf_counter()-started,pid=os.getpid()),-1)
        while not stop.value:
            item=inp.take()
            if item is None:sleep(.001);continue
            payload,enqueued=item;started=perf_counter();job=None
            try:
                job=pickle.loads(payload);job['dequeued_ns']=monotonic_ns();seq=job['sequence'];cpu,_=_cpu()
                _fault(job,config,'length_budget_s')
                age=(monotonic_ns()-job['source_steady_ns'])/1e9
                if age>config['max_age_s']:
                    _send(out,dict(kind='length_status',sequence=seq,status='stale_before_start',result=None,source_steady_ns=job['source_steady_ns']),seq);continue
                _,prepared=cache.get(job['plan'])
                hit=prepared is not None
                if prepared is None:
                    prepared=prepare_plan_lengths_v2(job['plan'],g,revision=config['revision']);cache.install(prepared)
                elapsed=perf_counter()-started;age=(monotonic_ns()-job['source_steady_ns'])/1e9;nowcpu,rss=_cpu()
                status=_status(elapsed,age,config,'length_budget_s')
                if status=='diagnostic_only':status='plan_prepared'
                event=dict(kind='length_status',sequence=seq,status=status,source_steady_ns=job['source_steady_ns'],source_control_step=job['plan'].get('source_control_step'),source_sim_time_s=job['plan'].get('source_sim_time_s'),run_id=job['run_id'],
                    queue_delay_s=(job['dequeued_ns']-enqueued)/1e9 if 'dequeued_ns'in job else None,compute_s=elapsed,age_s=age,cpu_s=nowcpu-cpu,maxrss_kib=rss,cache_hit=hit,cache=cache.stats(),
                    prepared=prepared if status=='plan_prepared' else None)
                _send(out,event,seq)
                if status=='plan_prepared':_send(updates,dict(prepared=prepared),seq)
            except Exception as exc:_send(out,dict(kind='length_status',sequence=job.get('sequence',-2)if isinstance(job,dict)else-2,status='invalid_input',reason=type(exc).__name__+':'+str(exc),result=None),-2)
    except Exception as exc:_send(out,dict(kind='initialization_error',worker='length',reason=str(exc)),-2)
    finally:
        for s in (inp,out,updates):s.close()


def _rollout_worker(specs,stop,config):
    inp,updates,riskout,progressout,fullout=[SharedSlot(x)for x in specs]
    recent=OrderedDict();last_full=-1
    try:
        t=perf_counter();track=_open_context(config);g=track.geometry
        context=RuntimeCostContext(g,risk_policy=config['risk_policy'],tracking_options=TrackingOptions(**config['tracking_options']))
        view=ExactGeometryView(g,revision=config['revision'],capacity=config.get('projection_capacity',2048));ref=g.reference(0.);exact_compiled_ray(view.raster,ref['xy'],[1.,0.],view.corridor);view.clear()
        cache=PlanLengthCacheV2(g.geometry_id,track.manifest['frame_id'],config['revision'],capacity=config['length_cache_capacity'])
        _send(progressout,dict(kind='ready',worker='rollout',initialization_s=perf_counter()-t,pid=os.getpid()),-1)
        def publish(slot,stage,job,result,start,enqueued,**extra):
            elapsed=perf_counter()-start;age=(monotonic_ns()-job['source_steady_ns'])/1e9
            status=_status(elapsed,age,config,'processing_budget_s')
            _,rss=_cpu();src=job['record']['source']
            _send(slot,dict(kind='cost_diagnostic',stage=stage,sequence=job['sequence'],run_id=job['run_id'],source_control_step=src['source_control_step'],source_sim_time_s=src['source_sim_time_s'],source_steady_ns=job['source_steady_ns'],queue_delay_s=(job['dequeued_ns']-enqueued)/1e9,
                compute_s=elapsed,age_s=age,maxrss_kib=rss,status=status,overrun=elapsed>config['processing_budget_s'],stale=age>config['max_age_s'],result=component_readiness_v2(result)if status=='diagnostic_only'else None,**extra),job['sequence'])
        while not stop.value:
            # Length messages never block the newest rollout, and at most one
            # is consumed per loop. Projection is retained per option/source.
            update=updates.take()
            if update:
                try:
                    prepared=pickle.loads(update[0])['prepared'];cache.install(prepared)
                    for seq,(job,projection,enqueued)in list(recent.items()):
                        if seq<=last_full:continue
                        length,_=cache.get(job['record'].get('plan_snapshot'))
                        if length is None:continue
                        start=perf_counter();result=evaluate_runtime_cost_core(job['record'],context,length_cache=length,projection_bundle=projection)
                        if any(o['features_complete']for o in result['options']):
                            publish(fullout,'length_enriched',job,result,start,enqueued,length_cache=cache.stats());last_full=seq
                except Exception as exc:_send(fullout,dict(kind='length_update_rejected',status='invalid_input',reason=str(exc),result=None),-2)
            item=inp.take()
            if item is None:sleep(.001);continue
            payload,enqueued=item;job=None
            try:
                job=pickle.loads(payload);job['dequeued_ns']=monotonic_ns();start=perf_counter();cpu,_=_cpu()
                _fault(job,config,'processing_budget_s')
                if (monotonic_ns()-job['source_steady_ns'])/1e9>config['max_age_s']:
                    _send(progressout,dict(kind='cost_diagnostic',stage='progress',sequence=job['sequence'],status='stale_before_start',source_steady_ns=job['source_steady_ns'],result=None),job['sequence']);continue
                record=job['record'];validate_record(record)
                if (record['metadata']['geometry_id'],record['metadata']['frame_id'])!=(g.geometry_id,track.manifest['frame_id']):raise ValueError('geometry_frame_mismatch')
                length,_=cache.get(record.get('plan_snapshot'))
                risk=evaluate_runtime_cost_core(record,context,length_cache=length)
                publish(riskout,'risk',job,risk,start,enqueued,projection_s=0.)
                t=perf_counter();projection=prepare_exact_projection(record,context,view=view,geometry_revision=config['revision']);projection_s=perf_counter()-t
                result=evaluate_runtime_cost_core(record,context,length_cache=length,projection_bundle=projection);nowcpu,_=_cpu()
                publish(progressout,'progress',job,result,start,enqueued,projection_s=projection_s,progress_stage_s=perf_counter()-t,cpu_s=nowcpu-cpu,length_cache=cache.stats())
                recent[job['sequence']]=(job,projection,enqueued)
                while len(recent)>config['retained_rollouts']:recent.popitem(last=False)
                if any(o['features_complete']for o in result['options'])and job['sequence']>last_full:
                    publish(fullout,'full_at_rollout',job,result,start,enqueued,projection_s=projection_s,length_cache=cache.stats());last_full=job['sequence']
            except Exception as exc:_send(progressout,dict(kind='cost_diagnostic',stage='progress',sequence=job.get('sequence',-2)if isinstance(job,dict)else-2,status='invalid_input',reason=type(exc).__name__+':'+str(exc),result=None),-2)
    except Exception as exc:_send(progressout,dict(kind='initialization_error',worker='rollout',reason=str(exc)),-2)
    finally:
        for s in (inp,updates,riskout,progressout,fullout):s.close()


class StagedCostProcessV2:
    """Two spawned workers; each input/output stream is bounded and latest-only.

    Separate risk/progress/full streams prevent an old full enrichment from
    overwriting a newer risk diagnostic. No historical trust is established.
    """
    def __init__(self,config,*,capacity=4*1024*1024):
        self.config=dict(config);self.config.setdefault('length_budget_s',3.);self.config.setdefault('length_cache_capacity',4);self.config.setdefault('retained_rollouts',8)
        for k in ('length_budget_s','max_age_s','processing_budget_s'):
            if type(self.config.get(k))not in(int,float)or not 0<self.config[k]<float('inf'):raise ValueError('explicit_positive_worker_policy')
        for k in ('length_cache_capacity','retained_rollouts'):
            if type(self.config[k])is not int or self.config[k]<1:raise ValueError('bounded_cache_required')
        if type(capacity)is not int or capacity<1024:raise ValueError('bounded_slot_required')
        self.ctx=mp.get_context('spawn');self.slots={k:SharedSlot.create(self.ctx,capacity)for k in ('plans','length','updates','rollouts','risk','progress','full')};self.stop=self.ctx.RawValue('b',0)
        self.processes={};self.ready={'length':False,'rollout':False};self.last_sequence=-1;self.last_plan_key=None;self.delivered={};self.cursor=0;self.latest_observed_sequence=-1
    def start(self):
        if self.processes:raise RuntimeError('already_started')
        specs=lambda names:tuple(self.slots[n].spec for n in names)
        self.processes['length']=self.ctx.Process(target=_length_worker,args=(specs(('plans','length','updates')),self.stop,self.config),daemon=True)
        self.processes['rollout']=self.ctx.Process(target=_rollout_worker,args=(specs(('rollouts','updates','risk','progress','full')),self.stop,self.config),daemon=True)
        for p in self.processes.values():p.start()
    def health(self):return {k:dict(ready=self.ready[k],alive=p.is_alive(),exitcode=p.exitcode)for k,p in self.processes.items()}
    def poll(self):
        names=('length','risk','progress','full')
        for i in range(4):
            index=(self.cursor+i)%4;name=names[index];item=self.slots[name].take()
            if item is None:continue
            self.cursor=(index+1)%4;event=pickle.loads(item[0]);event['stream']=name
            if event.get('kind')=='ready':self.ready[event['worker']]=True
            if event.get('kind')=='cost_diagnostic'and event.get('status')=='diagnostic_only':
                age=(monotonic_ns()-event['source_steady_ns'])/1e9;seq=event['sequence']
                if age>self.config['max_age_s']or seq<=self.delivered.get(name,-1):event.update(status='stale_at_consumer',result=None)
                else:
                    self.delivered[name]=seq
                    self.latest_observed_sequence=max(self.latest_observed_sequence,seq)
                event['consumer_age_s']=age
                # Historical enrichment remains inspectable in its own stream,
                # but must not replace a newer cross-stream latest-value view.
                event['latest_view_eligible']=bool(event['status']=='diagnostic_only' and seq>=self.latest_observed_sequence)
                event['latest_observed_sequence']=self.latest_observed_sequence
                event['latest_submitted_sequence']=self.last_sequence
            return event
        return None
    def wait_ready(self,timeout_s=60.):
        if not self.processes:raise RuntimeError('worker_not_started')
        started=perf_counter();events=[]
        while perf_counter()-started<timeout_s:
            event=self.poll()
            if event:
                events.append(event)
                if event.get('kind')=='initialization_error':raise RuntimeError(event['reason'])
            if all(self.ready.values()):return dict(kind='ready',workers=events,initialization_s=perf_counter()-started)
            if any(not p.is_alive()for p in self.processes.values()):raise RuntimeError('worker_died_during_startup')
            sleep(.005)
        raise TimeoutError('staged_worker_initialization_timeout')
    def _submit(self,slot,worker,job):
        started=perf_counter();p=self.processes.get(worker)
        if p is None or not self.ready[worker]or not p.is_alive():return dict(accepted=False,reason='worker_unavailable',**FLAGS)
        if type(job.get('source_steady_ns'))is not int:return dict(accepted=False,reason='missing_source_clock',**FLAGS)
        age=(monotonic_ns()-job['source_steady_ns'])/1e9
        if age<0 or age>self.config['max_age_s']:return dict(accepted=False,reason='stale_source',**FLAGS)
        if job.get('fault')is not None and(not self.config.get('allow_fault_injection')or job['fault']not in('delay','crash','overrun','stale')):return dict(accepted=False,reason='fault_injection_disabled',**FLAGS)
        if type(job.get('sequence'))is not int or not isinstance(job.get('run_id'),str)or not job['run_id']:return dict(accepted=False,reason='missing_transport_identity',**FLAGS)
        t=perf_counter();stream=BoundedBytes(self.slots[slot].spec.capacity)
        try:pickle.Pickler(stream,protocol=5).dump(job)
        except (ValueError,TypeError,pickle.PicklingError)as exc:return dict(accepted=False,reason=str(exc),**FLAGS)
        snapshot=perf_counter()-t;payload=stream.getvalue();t=perf_counter();answer=self.slots[slot].put(payload,job['sequence']);enqueue=perf_counter()-t
        return dict(answer,sequence=job['sequence'],snapshot_s=snapshot,enqueue_s=enqueue,submit_s=perf_counter()-started,payload_bytes=len(payload),length_status='unavailable_until_exact_plan_ready',**FLAGS)
    def submit_plan(self,plan,*,sequence,run_id,source_steady_ns,fault=None):
        process=self.processes.get('length')
        if process is None or not self.ready['length']or not process.is_alive():return dict(accepted=False,reason='worker_unavailable',**FLAGS)
        if type(sequence)is not int or not isinstance(run_id,str)or not run_id or type(source_steady_ns)is not int:return dict(accepted=False,reason='missing_transport_identity',**FLAGS)
        age=(monotonic_ns()-source_steady_ns)/1e9
        if age<0 or age>self.config['max_age_s']:return dict(accepted=False,reason='stale_source',**FLAGS)
        try:key=plan_ready_key(plan,plan.get('geometry_id'),self.config['revision'])
        except (ValueError,TypeError,AttributeError)as exc:return dict(accepted=False,reason=str(exc),**FLAGS)
        if key==self.last_plan_key and fault is None:return dict(accepted=True,deduplicated=True,length_status='not_asserted_ready',**FLAGS)
        answer=self._submit('plans','length',dict(plan=plan,sequence=sequence,run_id=run_id,source_steady_ns=source_steady_ns,fault=fault))
        if answer['accepted']:self.last_plan_key=key
        return answer
    def submit(self,record,*,lengths=None,sequence,run_id,source_steady_ns,fault=None):
        if type(sequence)is not int or sequence<=self.last_sequence:return dict(accepted=False,reason='source_sequence_order',**FLAGS)
        answer=self._submit('rollouts','rollout',dict(record=record,sequence=sequence,run_id=run_id,source_steady_ns=source_steady_ns,fault=fault))
        if answer['accepted']:self.last_sequence=sequence
        return answer
    def stats(self):return {k:dict(replacements=s.spec.replacements.value,capacity_bytes=s.spec.capacity)for k,s in self.slots.items()}
    def close(self):
        self.stop.value=1
        for p in self.processes.values():
            p.join(timeout=.5)
            if p.is_alive():p.terminate();p.join(timeout=.5)
        for s in self.slots.values():s.close(True)

"""Isolated live research bridge; owned depth-one IPC and no control outputs.

Reuses Geometry Worker V2 SharedSlot/BoundedBytes/lifecycle design, without its
Geometry V2 archive or old research harness dependencies. Local trusted pickle
only. Soft overrun rejection does not preempt in-flight compute; close can kill.
"""
from dataclasses import dataclass
from collections import OrderedDict
import io, math, multiprocessing as mp, os, pickle, resource
from multiprocessing import shared_memory
from time import perf_counter, monotonic_ns, sleep
from .track_data import TrackData
from .exact_projection_accelerator_v1 import ExactGeometryView, prepare_exact_projection, exact_compiled_ray
from .realtime_cost_core_v1 import evaluate_runtime_cost_core
from .realtime_cost_inputs_v1 import RuntimeCostContext,prepare_runtime_length_cache,_length_key
from .path_length_feature_v1 import evaluate_path_length_features
from .rollout_diagnostics_v1 import validate_record, RolloutDiagnostics
from ..core.geometry.tracker import TrackingOptions
FLAGS=dict(inspection_only=True,planning_allowed=False,formal_comparison_qualified=False)
@dataclass
class SlotSpec:
    name:str
    capacity:int
    length:object
    sequence:object
    lock:object
    enqueue_ns:object
    replacements:object


class SharedSlot:
    def __init__(self,spec):
        self.spec=spec;self.memory=shared_memory.SharedMemory(name=spec.name)

    @classmethod
    def create(cls,ctx,capacity):
        mem=shared_memory.SharedMemory(create=True,size=capacity)
        spec=SlotSpec(mem.name,capacity,ctx.RawValue('i',0),ctx.RawValue('q',-1),ctx.Lock(),ctx.RawValue('q',0),ctx.RawValue('q',0))
        obj=cls.__new__(cls);obj.spec=spec;obj.memory=mem;return obj

    def put(self,payload,sequence):
        if len(payload)>self.spec.capacity:return dict(accepted=False,reason='oversize')
        if not self.spec.lock.acquire(False):return dict(accepted=False,reason='slot_busy_drop_new')
        try:
            replaced=self.spec.sequence.value if self.spec.length.value else None
            if replaced is not None:self.spec.replacements.value+=1
            self.memory.buf[:len(payload)]=payload
            self.spec.enqueue_ns.value=monotonic_ns()
            self.spec.length.value=len(payload);self.spec.sequence.value=sequence
            return dict(accepted=True,replaced_sequence=replaced,enqueue_steady_ns=self.spec.enqueue_ns.value)
        finally:self.spec.lock.release()

    def take(self):
        if not self.spec.lock.acquire(False):return None
        try:
            n=self.spec.length.value
            if not n:return None
            data=bytes(self.memory.buf[:n]);stamp=self.spec.enqueue_ns.value;self.spec.length.value=0
            return data,stamp
        finally:self.spec.lock.release()

    def close(self,unlink=False):
        self.memory.close()
        if unlink:
            try:self.memory.unlink()
            except FileNotFoundError:pass


class BoundedBytes(io.BytesIO):
    def __init__(self,limit):super().__init__();self.limit=limit
    def write(self,data):
        if self.tell()+len(data)>self.limit:raise ValueError('snapshot_oversize')
        return super().write(data)


def completion_status(elapsed_s, age_s, config):
    """Original soft-budget policy; pure so tests need no machine-speed guess."""
    return ('overrun_discarded' if elapsed_s > config['processing_budget_s']
            else 'stale_result_discarded' if age_s > config['max_age_s']
            else 'diagnostic_only')


def _worker(input_spec,output_spec,stop,config):
    inp=SharedSlot(input_spec);out=SharedSlot(output_spec)
    def publish(value,seq):return out.put(pickle.dumps(dict(value,**FLAGS),protocol=5),seq)
    try:
        begin=perf_counter();sleep(config.get('startup_delay_s',0.))
        track=TrackData(config['geometry_dir'],config['map_yaml']);geometry=track.geometry
        if track.provenance['manifest_sha256']!=config['revision']:raise ValueError('geometry_revision_mismatch')
        context=RuntimeCostContext(geometry,risk_policy=config['risk_policy'],tracking_options=TrackingOptions(**config['tracking_options']))
        view=ExactGeometryView(geometry,revision=config['revision'],capacity=config.get('projection_capacity',2048))
        ref=geometry.reference(0.);exact_compiled_ray(view.raster,ref['xy'],[1.,0.],view.corridor);view.clear()
        lengths=OrderedDict();last_run=None
        publish(dict(kind='ready',initialization_s=perf_counter()-begin,pid=os.getpid(),geometry_id=geometry.geometry_id),-1)
        while not stop.value:
            item=inp.take()
            if item is None:sleep(.001);continue
            payload,enqueued=item;start_ns=monotonic_ns();job=None
            try:
                t=perf_counter();job=pickle.loads(payload);decode_s=perf_counter()-t
                seq=job['sequence'];source_ns=job['source_steady_ns']
                fault=job.get('fault')
                if fault is not None and (not config.get('allow_fault_injection') or fault not in ('delay','crash','overrun','stale')):
                    raise ValueError('fault_injection_disabled_or_invalid')
                if job.get('fault')=='crash':os._exit(17)
                if job.get('fault')=='delay':sleep(config.get('fault_delay_s',.3))
                if fault=='stale':sleep(2*config['max_age_s'])
                if (monotonic_ns()-source_ns)/1e9>config['max_age_s']:
                    publish(dict(kind='diagnostic',sequence=seq,status='stale_before_start',result=None,source_steady_ns=source_ns),seq);continue
                cpu=resource.getrusage(resource.RUSAGE_SELF);begin=perf_counter();record=job['record']
                if fault=='overrun':sleep(2*config['processing_budget_s'])
                validate_record(record)
                if record['metadata']['geometry_id']!=geometry.geometry_id or record['metadata']['frame_id']!=track.manifest['frame_id']:
                    raise ValueError('geometry_frame_mismatch')
                if job['run_id']!=last_run:view.clear();last_run=job['run_id']
                plan=record.get('plan_snapshot');cache=None;length_result=None;length_s=0.;length_state='unavailable_no_plan';key=None
                if plan is not None:
                    key=_length_key(plan,geometry.geometry_id)
                    if key in lengths:
                        cache,length_result=lengths.pop(key);lengths[key]=(cache,length_result);length_state='exact_plan_cache_hit'
                    elif job.get('skip_length_preparation'):
                        length_state='unavailable_pending_exact_plan'
                    else:
                        # Pending is explicit; no previous Plan's length is substituted.
                        # Pending is represented in submit receipt; never overwrite a completed output with progress chatter.
                        t=perf_counter()
                        length_result=evaluate_path_length_features(plan,geometry)
                        values={p['candidate_id']:p['frenet_integral_length_m'] for p in length_result['paths'] if p['frenet_integral_length_m'] is not None}
                        cache=prepare_runtime_length_cache(plan,geometry.geometry_id,values,method='cached_frenet_integral')
                        length_s=perf_counter()-t;length_state='prepared_exact_plan_audit_time_binding'
                        lengths[key]=(cache,length_result)
                        while len(lengths)>config.get('length_cache_capacity',4):lengths.popitem(last=False)
                t=perf_counter();projection=prepare_exact_projection(record,context,view=view,geometry_revision=config['revision']);projection_s=perf_counter()-t
                t=perf_counter();result=evaluate_runtime_cost_core(record,context,length_cache=cache,projection_bundle=projection);adapter_core_s=perf_counter()-t
                elapsed=perf_counter()-begin;age=(monotonic_ns()-source_ns)/1e9
                status=completion_status(elapsed,age,config)
                usage=resource.getrusage(resource.RUSAGE_SELF)
                publish(dict(kind='diagnostic',status=status,sequence=seq,source_steady_ns=source_ns,
                    source_control_step=record['source']['source_control_step'],source_sim_time_s=record['source']['source_sim_time_s'],
                    queue_delay_s=(start_ns-enqueued)/1e9,decode_s=decode_s,length_prepare_s=length_s,projection_s=projection_s,
                    adapter_core_s=adapter_core_s,worker_compute_s=elapsed,age_s=age,overrun=elapsed>config['processing_budget_s'],stale=age>config['max_age_s'],length_status=length_state,
                    worker_cpu_s=usage.ru_utime+usage.ru_stime-cpu.ru_utime-cpu.ru_stime,worker_maxrss_kib=usage.ru_maxrss,
                    length_cache_entries=len(lengths),projection_cache_stats=view.cache_stats(),
                    result=result if status=='diagnostic_only' else None,
                    rejected_result_reason=None if status=='diagnostic_only' else status,
                    length_results=length_result if status=='diagnostic_only' else None),seq)
            except Exception as exc:
                publish(dict(kind='diagnostic',sequence=job.get('sequence',-2) if isinstance(job,dict) else -2,status='invalid_input',reason=type(exc).__name__+':'+str(exc),result=None),-2)
    except Exception as exc:publish(dict(kind='initialization_error',reason=type(exc).__name__+':'+str(exc)),-2)
    finally:inp.close();out.close()

class LiveShadowCostProcess:
    """One producer, one worker. Pickle IPC is trusted local-process data only.

    put/get locks are never waited for; a busy slot drops data explicitly.
    start/wait_ready/close are lifecycle operations, never Planner callbacks.
    """
    def __init__(self,config,*,capacity=4*1024*1024):
        self.config=dict(config);self.ctx=mp.get_context('spawn')
        if type(capacity) is not int or capacity<1024:raise ValueError('invalid_slot_capacity')
        for name in ('max_age_s','processing_budget_s'):
            if type(config.get(name)) not in (int,float) or not math.isfinite(config[name]) or config[name]<=0:raise ValueError('explicit_positive_worker_policy')
        self.input=SharedSlot.create(self.ctx,capacity);self.output=SharedSlot.create(self.ctx,capacity)
        self.stop=self.ctx.RawValue('b',0);self.process=None;self.ready=False;self.last_sequence=-1;self.delivered=-1

    def start(self):
        self.process=self.ctx.Process(target=_worker,args=(self.input.spec,self.output.spec,self.stop,self.config),daemon=True)
        self.process.start()

    def poll(self):
        data=self.output.take()
        if data is None:return None
        result=pickle.loads(data[0])
        if result.get('kind')=='ready':self.ready=True;return result
        if result.get('status')=='diagnostic_only':
            age=(monotonic_ns()-result['source_steady_ns'])/1e9
            if age>self.config['max_age_s'] or result['sequence']<=self.delivered:
                result.update(status='stale_at_consumer',result=None,length_results=None)
            else:self.delivered=result['sequence']
            result['consumer_age_s']=age
        return result

    def wait_ready(self,timeout_s=30.):
        start=perf_counter()
        while perf_counter()-start<timeout_s:
            result=self.poll()
            if result and result.get('kind')=='ready':return result
            if result and result.get('kind')=='initialization_error':raise RuntimeError(result['reason'])
            if not self.process.is_alive():raise RuntimeError('worker_died_during_startup')
            sleep(.005)
        raise TimeoutError('worker_initialization_timeout')

    def submit(self,record,*,lengths,sequence,run_id,source_steady_ns,fault=None,skip_length_preparation=False):
        start=perf_counter()
        if not self.ready or self.process is None or not self.process.is_alive():return dict(accepted=False,reason='worker_unavailable')
        if not isinstance(record,dict) or not isinstance(record.get('source'),dict) or type(source_steady_ns) is not int:
            return dict(accepted=False,reason='invalid_source_contract')
        if fault is not None and (not self.config.get('allow_fault_injection') or fault not in ('delay','crash','overrun','stale')):
            return dict(accepted=False,reason='fault_injection_disabled_or_invalid')
        if type(sequence) is not int or sequence<=self.last_sequence:return dict(accepted=False,reason='source_sequence_order')
        self.last_sequence=sequence
        now=monotonic_ns();age=(now-source_steady_ns)/1e9
        if age<0 or age>self.config['max_age_s']:return dict(accepted=False,reason='stale_source')
        if not isinstance(run_id,str) or not run_id:return dict(accepted=False,reason='missing_run_id')
        identity=run_id+':'+str(record.get('source',{}).get('source_control_step'))+':'+str(sequence)
        job=dict(record=record,lengths=lengths,sequence=sequence,identity=identity,run_id=run_id,source_steady_ns=source_steady_ns,
            enqueue_steady_ns=now,fault=fault,skip_length_preparation=skip_length_preparation)
        try:
            snapshot_start=perf_counter();stream=BoundedBytes(self.input.spec.capacity);pickle.Pickler(stream,protocol=5).dump(job);snapshot_s=perf_counter()-snapshot_start
            payload=stream.getvalue();enqueue_start=perf_counter();answer=self.input.put(payload,sequence);enqueue_s=perf_counter()-enqueue_start
            return dict(answer,sequence=sequence,identity=identity,snapshot_s=snapshot_s,enqueue_s=enqueue_s,
                submit_s=perf_counter()-start,payload_bytes=len(payload),length_status='unavailable_until_matching_worker_result',length_m=None)
        except (ValueError,TypeError,pickle.PicklingError) as exc:return dict(accepted=False,reason=str(exc),submit_s=perf_counter()-start)

    def close(self):
        self.stop.value=1
        if self.process is not None:
            self.process.join(timeout=.5)
            if self.process.is_alive():self.process.terminate();self.process.join(timeout=.5)
        self.input.close(True);self.output.close(True)


class LiveCostObserver(RolloutDiagnostics):
    """Optional observer installed after env construction; Selector logic unchanged.

    Existing Diagnostics finalization still hashes/serializes synchronously.
    This is measured as Diagnostics overhead, separate from owned IPC snapshot.
    Evidence here is audit-time only, never historical producer authentication.
    """
    def __init__(self,worker=None,*,run_id='native_live'):
        super().__init__(source_classification='native_live_shadow_research')
        self.worker=worker;self.run_id=run_id;self.timings=[];self.outputs=[]
    def begin_frame(self,*args):
        self.source_steady_ns=monotonic_ns();t=perf_counter();super().begin_frame(*args);self.begin_capture_s=perf_counter()-t
    def finish_frame(self,*args):
        t=perf_counter();record=super().finish_frame(*args);finalize=perf_counter()-t
        receipt=None
        if self.worker is not None:
            try:
                receipt=self.worker.submit(record,lengths=None,sequence=record['source']['source_control_step'],run_id=self.run_id,source_steady_ns=self.source_steady_ns)
            except Exception as exc:
                receipt=dict(accepted=False,reason='worker_submit_failed:'+type(exc).__name__)
        self.timings.append(dict(source_control_step=record['source']['source_control_step'],begin_capture_s=self.begin_capture_s,diagnostics_finalize_s=finalize,submit=receipt))
        return record

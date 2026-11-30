"""Native newly generated ESP/new Plans + opt-in read-only process shadow.

All paired runs reuse only Plans generated in this very experiment; initial
native worker run also invokes the genuine budgeted generator every step.
No original result is overwritten. No control fields from costs are consumed.
"""
import argparse,copy,csv,hashlib,json,math,os,platform,resource,subprocess,sys,time
from pathlib import Path
from dataclasses import asdict
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from f1tenth_benchmarks.research.continuous_logging import _json_safe
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain
from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv
from f1tenth_benchmarks.research.overtaking.rollout_diagnostics_v1 import write_sidecar,validate_record
from f1tenth_benchmarks.research.overtaking.live_cost_shadow_v1 import LiveShadowCostProcess,LiveCostObserver
from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import prepare_projection_bundle,evaluate_runtime_cost_core
from f1tenth_benchmarks.research.overtaking.realtime_cost_inputs_v1 import RuntimeCostContext,prepare_runtime_length_cache
from f1tenth_benchmarks.research.core.geometry.tracker import TrackingOptions

ROOT=Path(__file__).resolve().parents[1]
POLICY=dict(schema_version=1,policy_id='live_shadow_research_no_weights',experimental=True,components=dict(risk=dict(mode='exposure_integral',clearance_ref_m=.2,clearance_scale_m=.1,time_scale_s=2.,valid_clearance_m=[-10.,100.],valid_horizon_s=[.01,2.])))
PROJECTION=TrackingOptions(max_dt_s=.2,max_speed_mps=4.,max_acceleration_mps2=8.,position_slack_m=.05,progress_slack_m=.05)
FLAGS=dict(inspection_only=True,planning_allowed=False,formal_comparison_qualified=False)
def clean(v):return json.loads(json.dumps(_json_safe(v),allow_nan=False))
def write(p,v):
 with p.open('x') as f:json.dump(clean(v),f,indent=2,allow_nan=False)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def strip(v):
 if isinstance(v,dict):return {k:strip(x) for k,x in v.items() if k not in ('wall_time_s','cycle_wall_time_s')}
 if isinstance(v,list):return [strip(x) for x in v]
 return v
def physics(env):return clean(dict(tick=env.sim.physics_tick,states=[c.state for c in env.sim.cars],buffers=[c.steer_buffer for c in env.sim.cars],held=env.held_actions))
def stats(a):
 if not a:return None
 x=np.array(a)*1000
 return dict(n=len(a),median_ms=float(np.median(x)),p95_ms=float(np.percentile(x,95)),p99_ms=float(np.percentile(x,99)),max_ms=float(max(x)))
def config_for(track,map_name,max_age,budget):return dict(geometry_dir=str(ROOT/f'maps/frenet/{map_name}/geometry'),map_yaml=str(ROOT/f'maps/{map_name}.yaml'),revision=track.provenance['manifest_sha256'],risk_policy=POLICY,tracking_options=vars(PROJECTION),max_age_s=max_age,processing_budget_s=budget,length_cache_capacity=4)
def make_env(track,domain,map_name):return TwoCarOvertakingEnv(track,domain,ego_speed=1.2,lead_speed=.7,gap=1.2,ego_start_s=0.,phase=2,original_esp_control=map_name=='esp',rolling_start=True,rollout_diagnostics=False)

def load_or_build_domain(track,map_name,folder,esp_domain=None):
 if map_name=='esp' and esp_domain is not None:
  domain=MillimetreDomain.load(esp_domain,track.geometry,expected_margin=.185)
  if not math.isclose(domain.step,.001,rel_tol=0,abs_tol=1e-12):raise ValueError('ESP requires a matching 1 mm domain')
  return domain,'loaded_explicit_domain'
 domain=MillimetreDomain.build(track.geometry,step=.001 if map_name=='esp' else .005,margin=.185)
 domain.save(folder/'domain')
 return domain,'built_with_native_MillimetreDomain'

def source_git():
 try:
  return dict(producer_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True,stderr=subprocess.DEVNULL).strip(),
              dirty_worktree=bool(subprocess.check_output(['git','status','--porcelain=v1'],cwd=ROOT,text=True,stderr=subprocess.DEVNULL).strip()))
 except (OSError,subprocess.CalledProcessError):return dict(producer_commit=None,dirty_worktree=None,git_reason='Git identity unavailable; source hashes are not historical authentication')

def metric(events,key):return stats([e[key] for e in events if key in e and e[key] is not None])

def rss_stats(events):
 a=np.asarray([e['worker_maxrss_kib']for e in events if 'worker_maxrss_kib'in e])
 if not len(a):return None
 return dict(n=len(a),unit='KiB',median=float(np.median(a)),p95=float(np.percentile(a,95)),p99=float(np.percentile(a,99)),max=float(a.max()))

def write_cost_csv(path,rows):
 fields=['map','run_label','source_control_step','source_sim_time_s','evaluation_id','prediction_group_id','candidate_id','reference_id','target_speed_mps','native_safe','native_reason','reference_only','status','length_m','risk_m2_s','progress_m_s','partial_risk_m2_s','partial_progress_m_s','pair_complete','length_scope','reasons']
 with path.open('x',newline='')as f:
  writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
  for row in rows:writer.writerow({k:json.dumps(row[k]) if isinstance(row.get(k),(dict,list))else row.get(k) for k in fields})

def run_mode(folder,track,domain,map_name,steps,mode,*,plans=None,max_age=5.,budget=2.,worker_crash_at_step=None):
 folder.mkdir();env=make_env(track,domain,map_name);worker=None;trace=None;events=[];receipts=[];times=[];generated=[];records=[];states=[];native_costs=[]
 if mode=='worker':
  worker=LiveShadowCostProcess(config_for(track,map_name,max_age,budget));worker.start()
  # Lifecycle preparation BEFORE Planner starts. Separate startup recorded.
  events.append(worker.wait_ready(60.))
 if mode!='disabled':
  trace=LiveCostObserver(worker,run_id=map_name+':'+folder.name);env.rollout_diagnostics=trace;env.selector.diagnostics=trace
 original=env._make_plan
 def generate(*a,**kw):
  t=time.perf_counter();plan=original(*a,**kw);generated.append(dict(source_step=env.control_step,elapsed_s=time.perf_counter()-t));return plan
 env._make_plan=generate
 frames=[clean(env.reset())];t0=time.monotonic();last_tick=t0;cpu0=resource.getrusage(resource.RUSAGE_SELF)
 try:
  for step in range(steps):
   if frames[-1]['terminal_reason'] is not None:break
   if worker is not None and step==worker_crash_at_step:
    # Explicit fault setup outside the measured Planner callback.
    worker.process.terminate();worker.process.join(timeout=5.)
    if worker.process.is_alive():raise RuntimeError('fault_setup_did_not_stop_worker')
   if plans is not None:
    expected=plans[step]
    if expected['source_pose']!=frames[-1]['ego_state']['pose']:raise ValueError('paired_source_pose_mismatch')
    env._make_plan=lambda *a,p=expected,**kw:copy.deepcopy(p)
   before=copy.deepcopy(frames[-1]);t=time.perf_counter();transition,frame=env.step();elapsed=time.perf_counter()-t
   stamp=time.monotonic();times.append(dict(step=step,step_s=elapsed,control_step_period_s=stamp-last_tick,selection_and_native_step_s=transition['cycle_wall_time_s']));last_tick=stamp
   frames[-1]=clean(dict(before,**transition));frames.append(clean(frame));states.append(physics(env));native_costs.append(clean(transition['costs']))
   if trace:
    record=copy.deepcopy(trace.last_record);validate_record(record);records.append(record)
   if worker:
    while True:
     result=worker.poll()
     if result is None:break
     result['received_during_control_loop']=True;events.append(result)
   print(map_name,folder.name,step,'selected',transition['selected_candidate_id'],'options',len(transition['costs']['options']),'step_s',round(elapsed,4),flush=True)
  loop_s=time.monotonic()-t0
  # Drain is after simulation only; never wait in env.step/callback.
  if worker:
   until=time.monotonic()+15.;last_event=time.monotonic()
   while time.monotonic()<until:
    event=worker.poll()
    if event:
     event['received_during_control_loop']=False;events.append(event);last_event=time.monotonic()
    if time.monotonic()-last_event>2.5:break
    time.sleep(.005)
  cpu=resource.getrusage(resource.RUSAGE_SELF)
  report=dict(map=map_name,mode=mode,run_label=folder.name,plans='fresh_native_budgeted_generation' if plans is None else 'paired_replay_of_this_experiments_fresh_plans',steps=len(times),config=asdict(env.config),domain_step_m=domain.step,
    pair_clearance_setting_m=env.sim.pair_clearance,physics_tick_s=env.sim.params.timestep,physics_integration_step_s=env.sim.cars[0].time_step/env.sim.cars[0].integration_substeps,
    control_dt_s=env.sim.substeps*env.sim.params.timestep,loop_wall_s=loop_s,drain_not_in_planner=True,parent_cpu_s=cpu.ru_utime+cpu.ru_stime-cpu0.ru_utime-cpu0.ru_stime,parent_maxrss_kib=cpu.ru_maxrss,
    generation_times=generated,timings=times,capture=trace.timings if trace else [],worker_policy=config_for(track,map_name,max_age,budget),**FLAGS)
  write(folder/'frames.json',frames);write(folder/'report.json',report);write(folder/'physics.json',states);write(folder/'worker_events.json',events)
  if records:write_sidecar(folder/'rollout_diagnostics.jsonl',records)
  return dict(frames=frames,states=states,records=records,events=events,report=report)
 finally:
  if worker:worker.close()

def parity(a,b):return strip(a['frames'])==strip(b['frames']) and a['states']==b['states']
def validate_costs(run,geometry):
 records={r['source']['source_control_step']:r for r in run['records']};rows=[]
 for event in run['events']:
  if event.get('status')!='diagnostic_only':continue
  record=records[event['source_control_step']];result=event['result'];cache=None
  if record['plan_snapshot'] is not None and event.get('length_results') is not None:
   values={r['candidate_id']:r['frenet_integral_length_m'] for r in event['length_results']['paths'] if r['frenet_integral_length_m'] is not None}
   cache=prepare_runtime_length_cache(record['plan_snapshot'],geometry.geometry_id,values,method='cached_frenet_integral')
  context=RuntimeCostContext(geometry,risk_policy=POLICY,tracking_options=PROJECTION)
  original=evaluate_runtime_cost_core(record,context,length_cache=cache,projection_bundle=prepare_projection_bundle(record,context));maximum=0.
  if len(result['options'])!=len(original['options']):raise ValueError('option_count_mismatch')
  for x,y in zip(result['options'],original['options']):
   for k in ('candidate_id','evaluation_id','prediction_group_id','target_speed_mps','status','reasons','native_safe','native_reason','reference_only','source_control_step','source_sim_time_s','geometry_id','frame_id','checked_range_s','pair_complete'):
    if x[k]!=y[k]:raise ValueError('native_cost_status_mismatch:'+k)
   for k in ('length_m','risk_m2_s','progress_m_s','partial_risk_m2_s','partial_progress_m_s'):
    if (x[k] is None)!=(y[k] is None):raise ValueError('null_mismatch:'+k)
    if x[k] is not None:
     maximum=max(maximum,abs(x[k]-y[k]))
     if abs(x[k]-y[k])>1e-9:raise ValueError('exact_cost_mismatch:'+k)
   rows.append(dict(map=run['report']['map'],run_label=run['report']['run_label'],source_step=record['source']['source_control_step'],**x))
  if result['total_cost'] is not None:raise ValueError('unexpected_total')
 return rows

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--maps',nargs='+',default=['esp','new'],choices=['esp','new']);p.add_argument('--steps',type=int,default=3);p.add_argument('--esp-domain',type=Path,help='Optional matching native 1 mm ESP domain; otherwise build and save it before simulation');a=p.parse_args()
 if not 1<=a.steps<=10:raise ValueError('short test only')
 if len(set(a.maps))!=len(a.maps):raise ValueError('duplicate maps')
 a.output.mkdir(exist_ok=False,parents=True);summary=[];allrows=[]
 for name in a.maps:
  folder=a.output/name;folder.mkdir();t=time.perf_counter();track=TrackData(ROOT/f'maps/frenet/{name}/geometry',ROOT/f'maps/{name}.yaml');init=time.perf_counter()-t
  t=time.perf_counter();domain,domain_source=load_or_build_domain(track,name,folder,a.esp_domain);domain_s=time.perf_counter()-t
  # Genuine new generation with shadow active (not saved-data replay).
  fresh_disabled=run_mode(folder/'native_fresh_disabled',track,domain,name,a.steps,'disabled')
  live=run_mode(folder/'native_live_worker',track,domain,name,a.steps,'worker')
  plans=[f['plan'] for f in live['frames'][:-1]]
  disabled=run_mode(folder/'paired_disabled',track,domain,name,len(plans),'disabled',plans=plans)
  capture=run_mode(folder/'paired_capture',track,domain,name,len(plans),'capture',plans=plans)
  shadow=run_mode(folder/'paired_shadow',track,domain,name,len(plans),'worker',plans=plans)
  crashed=run_mode(folder/'paired_worker_crash',track,domain,name,len(plans),'worker',plans=plans,worker_crash_at_step=min(1,len(plans)-1))
  if not parity(live,disabled) or not parity(disabled,capture) or not parity(disabled,shadow):raise ValueError('native_control_or_physics_changed')
  if not parity(disabled,crashed) or not any(x['submit'].get('reason')=='worker_unavailable' for x in crashed['report']['capture']):raise ValueError('worker_crash_changed_native_control')
  if capture['records']!=shadow['records']:raise ValueError('diagnostics_changed')
  for r in (live,shadow):allrows+=validate_costs(r,track.geometry)
  events=[e for e in live['events'] if e.get('kind')=='diagnostic'];accepted=[c['submit'] for c in live['report']['capture'] if c['submit'].get('accepted')];good=[e for e in events if e.get('status')=='diagnostic_only']
  summary.append(dict(map=name,steps=len(plans),new_plan_generation=True,native_control_physics_and_sidecar_equal=True,geometry_init_s=init,domain_load_or_build_s=domain_s,geometry_id=track.geometry.geometry_id,geometry_revision=track.provenance['manifest_sha256'],
   fresh_native_disabled_step=stats([x['step_s'] for x in fresh_disabled['report']['timings']]),fresh_disabled_generation=stats([x['elapsed_s'] for x in fresh_disabled['report']['generation_times']]),live_generation=stats([x['elapsed_s'] for x in live['report']['generation_times']]),
   native_live_step=stats([x['step_s'] for x in live['report']['timings']]),paired_disabled_step=stats([x['step_s'] for x in disabled['report']['timings']]),paired_capture_step=stats([x['step_s'] for x in capture['report']['timings']]),paired_shadow_step=stats([x['step_s'] for x in shadow['report']['timings']]),
   accepted=len(accepted),diagnostics_received=len(events),usable_results=len(good),result_per_source_rate=len(good)/len(plans),usable_during_loop=sum(e.get('received_during_control_loop',False) for e in good),worker_compute=stats([e['worker_compute_s'] for e in events if 'worker_compute_s'in e]),
   snapshot=stats([x['snapshot_s'] for x in accepted]),enqueue=stats([x['enqueue_s'] for x in accepted]),projection=stats([e['projection_s'] for e in events if 'projection_s'in e]),new_plan_length=stats([e['length_prepare_s'] for e in events if e.get('length_prepare_s',0)>0]),
   queue_delay=stats([e['queue_delay_s'] for e in events if 'queue_delay_s'in e]),result_age=stats([e['age_s'] for e in events if 'age_s'in e]),statuses=[e.get('status') for e in events],source_replacements=sorted(set(x.get('replaced_sequence') for x in accepted if x.get('replaced_sequence')is not None)),**FLAGS))
  item=summary[-1];online=[e for e in good if e.get('received_during_control_loop')];item.update(
   loop_wall_s=live['report']['loop_wall_s'],usable_during_drain=len(good)-len(online),online_update_hz=len(online)/live['report']['loop_wall_s'],
   diagnostics_finalization=stats([x['diagnostics_finalize_s'] for x in live['report']['capture']]),
   capture_begin=stats([x['begin_capture_s'] for x in live['report']['capture']]),adapter_core=metric(events,'adapter_core_s'),
   worker_cpu=stats([e['worker_cpu_s']for e in events if 'worker_cpu_s'in e]),worker_rss=rss_stats(events),
   overrun_count=sum(e.get('overrun',False)for e in events),stale_count=sum(e.get('stale',False)or e.get('status','').startswith('stale')for e in events),
   submit_rejections=[x['submit'] for x in live['report']['capture'] if not x['submit'].get('accepted')],
   parent_cpu_s=live['report']['parent_cpu_s'],parent_maxrss_kib=live['report']['parent_maxrss_kib'],domain_source=domain_source,worker_crash_native_parity=True,
   online_result_age=metric(online,'consumer_age_s'),drain_result_age=metric([e for e in good if not e.get('received_during_control_loop')],'consumer_age_s'))
  write(folder/'manifest.json',dict(track_manifest=track.manifest,track_provenance=track.provenance,**source_git(),source_hashes={str(f.relative_to(ROOT)):sha(f) for f in [* (ROOT/'f1tenth_benchmarks/research/overtaking').glob('*.py'),ROOT/'params/vehicle_params.yaml',ROOT/'params/simulator_params.yaml',ROOT/'params/GlobalPurePursuit.yaml',ROOT/'tools/run_live_cost_shadow_v1.py',ROOT/'f1tenth_benchmarks/simulator/dynamics_simulator.py',ROOT/'f1tenth_benchmarks/research/run_recorded_candidate_pp.py',ROOT/'f1tenth_benchmarks/research/collision/discs.py',ROOT/'f1tenth_benchmarks/research/collision/multi_car.py']},source_binding='diagnostics_snapshot_and_worker_audit_time_binding_not_producer_authentication',**FLAGS))
 write(a.output/'summary.json',summary);write(a.output/'cost_options.json',allrows);write_cost_csv(a.output/'cost_options.csv',allrows);write(a.output/'validation_report.json',dict(native_new_generation=True,paired_control_actions_safe_reason_states_buffers_ticks_identical=True,diagnostics_equal=True,cost_rows_verified=len(allrows),cost_tolerance=1e-9,source_mode='new_native_generation_and_explicit_same_plan_paired_replay',**FLAGS));write(a.output/'environment.json',dict(python=platform.python_version(),platform=platform.platform(),processor=platform.processor(),cpu_count=os.cpu_count(),**FLAGS))
 print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':main()

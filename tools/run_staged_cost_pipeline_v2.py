"""Fresh native ESP/new simulation, independent readiness and same-Plan A/B.

Reuses V1 native environment, experiment helpers and original cost algorithms.
No controller reads cost results. Exclusive external output directories only.
"""
import argparse,copy,csv,json,resource,time,platform,os,sys
from pathlib import Path
from dataclasses import asdict
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.run_live_cost_shadow_v1 import (ROOT,POLICY,PROJECTION,FLAGS,clean,write,sha,strip,physics,stats,config_for,make_env,run_mode,parity,validate_costs,load_or_build_domain,source_git)
from f1tenth_benchmarks.research.overtaking.staged_cost_process_v2 import StagedCostProcessV2
from f1tenth_benchmarks.research.overtaking.live_cost_shadow_v1 import LiveCostObserver
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain
from f1tenth_benchmarks.research.overtaking.rollout_diagnostics_v1 import validate_record,write_sidecar
from f1tenth_benchmarks.research.overtaking.realtime_cost_inputs_v1 import RuntimeCostContext,prepare_runtime_length_cache
from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import prepare_projection_bundle,evaluate_runtime_cost_core,tree
from f1tenth_benchmarks.research.overtaking.path_length_feature_v1 import evaluate_path_length_features


def run_v2(folder,track,domain,name,steps,*,plans=None):
 folder.mkdir();env=make_env(track,domain,name);config=config_for(track,name,5.,2.);worker=StagedCostProcessV2(config);worker.start();startup=worker.wait_ready(90.)
 trace=LiveCostObserver(worker,run_id=name+':'+folder.name);env.rollout_diagnostics=trace;env.selector.diagnostics=trace
 original=env._make_plan;generation=[];plan_submit=[]
 def produce(*args,**kw):
  t=time.perf_counter();plan=original(*args,**kw)if plans is None else copy.deepcopy(plans[env.control_step]);generation.append(dict(source_control_step=env.control_step,seconds=time.perf_counter()-t))
  if plan['source_pose']!=env.frame['ego_state']['pose']:raise ValueError('plan_source_pose_mismatch')
  t=time.perf_counter()
  try:receipt=worker.submit_plan(plan,sequence=env.control_step,run_id=trace.run_id,source_steady_ns=trace.source_steady_ns)
  except Exception as exc:receipt=dict(accepted=False,reason='plan_submit_failed:'+type(exc).__name__)
  plan_submit.append(dict(source_control_step=env.control_step,callback_s=time.perf_counter()-t,receipt=receipt));return plan
 env._make_plan=produce;frames=[clean(env.reset())];records=[];states=[];events=[];timings=[];start=time.monotonic();last=start;cpu0=resource.getrusage(resource.RUSAGE_SELF)
 try:
  for i in range(steps):
   if frames[-1]['terminal_reason']is not None:break
   before=copy.deepcopy(frames[-1]);t=time.perf_counter();transition,frame=env.step();elapsed=time.perf_counter()-t;now=time.monotonic()
   timings.append(dict(step=i,step_s=elapsed,period_s=now-last));last=now
   frames[-1]=clean(dict(before,**transition));frames.append(clean(frame));states.append(physics(env));record=copy.deepcopy(trace.last_record);validate_record(record);records.append(record)
   while True:
    event=worker.poll()
    if event is None:break
    event['received_during_control_loop']=True;events.append(event)
   print(name,folder.name,i,'selected',transition['selected_candidate_id'],'options',len(record['options']),'step_s',round(elapsed,4),flush=True)
  loop_s=time.monotonic()-start;end=time.monotonic()+15;last_event=time.monotonic()
  while time.monotonic()<end:
   event=worker.poll()
   if event:event['received_during_control_loop']=False;events.append(event);last_event=time.monotonic()
   if time.monotonic()-last_event>2.5:break
   time.sleep(.003)
  cpu=resource.getrusage(resource.RUSAGE_SELF)
  report=dict(map=name,mode='staged_v2',run_label=folder.name,fresh_native_generation=plans is None,steps=len(timings),loop_wall_s=loop_s,config=asdict(env.config),domain_step_m=domain.step,worker_config=config,startup=startup,
   control_dt_s=env.sim.substeps*env.sim.params.timestep,
   timing=timings,generation=generation,plan_submit=plan_submit,rollout_submit=trace.timings,queues=worker.stats(),health=worker.health(),parent_cpu_s_including_drain=cpu.ru_utime+cpu.ru_stime-cpu0.ru_utime-cpu0.ru_stime,parent_maxrss_kib=cpu.ru_maxrss,**FLAGS)
  write(folder/'frames.json',frames);write(folder/'report.json',report);write(folder/'physics.json',states);write(folder/'worker_events.json',events);write_sidecar(folder/'rollout_diagnostics.jsonl',records)
  return dict(frames=frames,states=states,events=events,records=records,report=report)
 finally:worker.close()


def verify_v2(run,geometry):
 records={r['source']['source_control_step']:r for r in run['records']};gold={};rows=[];max_error=0.
 for event in run['events']:
  if not event.get('result'):continue
  source=event['source_control_step'];record=records[source]
  if source not in gold:
   cache=None;full_length=None
   if record['plan_snapshot']is not None:
    full_length=evaluate_path_length_features(record['plan_snapshot'],geometry);values={r['candidate_id']:r['frenet_integral_length_m']for r in full_length['paths']if r['frenet_integral_length_m']is not None}
    cache=prepare_runtime_length_cache(record['plan_snapshot'],geometry.geometry_id,values,method='cached_frenet_integral')
   ctx=RuntimeCostContext(geometry,risk_policy=POLICY,tracking_options=PROJECTION)
   projection=prepare_projection_bundle(record,ctx);gold[source]=(cache,ctx,projection,full_length)
  cache,ctx,projection,lengths=gold[source]
  for row in event['result']['options']:
   use_length=cache if row['length_m']is not None else None
   expected=evaluate_runtime_cost_core(record,ctx,length_cache=use_length,projection_bundle=None if event['stage']=='risk'else projection)
   expected=next(o for o in expected['options']if o['evaluation_id']==row['evaluation_id'])
   for k in ('candidate_id','target_speed_mps','prediction_group_id','native_safe','native_reason','reference_only','source_control_step','source_sim_time_s','status','reasons','checked_range_s'):
    if row[k]!=expected[k]:raise ValueError('source_status_mismatch:'+k)
   for k in ('length_m','risk_m2_s','partial_risk_m2_s','progress_m_s','partial_progress_m_s'):
    x,y=row[k],expected[k]
    if(x is None)!=(y is None):raise ValueError('null_mismatch:'+k)
    if x is not None:
     error=abs(x-y);max_error=max(max_error,error)
     if error>1e-9:raise ValueError('cost_mismatch:'+k)
   if event['result']['total_cost']is not None or row['formal_comparison_qualified']or row['planning_allowed']:raise ValueError('unexpected_control_or_comparison')
   rows.append(dict(map=run['report']['map'],stage=event['stage'],latest_view_eligible=event['latest_view_eligible'],received_during_control_loop=event['received_during_control_loop'],consumer_age_s=event['consumer_age_s'],**row))
 return dict(rows=rows,maximum_error=max_error,source_plans_checked=len(gold))


def summarize_v2(run):
 r=run['report'];events=run['events'];streams={}
 for stream,field in [('risk','risk_status'),('progress','progress_status'),('full','three_components_ready_for_inspection')]:
  selected=[e for e in events if e.get('stream')==stream and e.get('result')and any(o[field]is True if stream=='full'else o[field]=='available'for o in e['result']['options'])]
  online=[e for e in selected if e['received_during_control_loop']and e['latest_view_eligible']]
  streams[stream]=dict(received=len(selected),online=len(online),drain=sum(not e['received_during_control_loop']for e in selected),historical_only=sum(not e['latest_view_eligible']for e in selected),online_hz=len(online)/r['loop_wall_s'],source_steps=[e['source_control_step']for e in selected],
   computation=stats([e['compute_s']for e in selected]),consumer_age=stats([e['consumer_age_s']for e in selected]),queue_delay=stats([e['queue_delay_s']for e in selected]))
 length=[e for e in events if e.get('status')=='plan_prepared'];receipts=[c['submit']for c in r['rollout_submit']if c.get('submit')];plans=[c['receipt']for c in r['plan_submit']]
 def values(key,stream=None):return [e[key]for e in events if key in e and e[key]is not None and(stream is None or e.get('stream')==stream)]
 rss=[e['maxrss_kib']for e in events if 'maxrss_kib'in e]
 deduplicated={}
 for component,field in [('risk','risk_status'),('progress','progress_status'),('full','three_components_ready_for_inspection')]:
  seen={e['sequence'] for e in events if e.get('result')and e.get('received_during_control_loop')and e.get('latest_view_eligible')and any(o[field]is True if component=='full'else o[field]=='available'for o in e['result']['options'])}
  deduplicated[component]=dict(n=len(seen),sequences=sorted(seen),online_hz=len(seen)/r['loop_wall_s'])
 return dict(streams=streams,planner_step=stats([x['step_s']for x in r['timing']]),period=stats([x['period_s']for x in r['timing']]),
  length_prepare=stats([e['compute_s']for e in length]),length_sources=[e['source_control_step']for e in length],plan_callback=stats([x['callback_s']for x in r['plan_submit']]),
  rollout_snapshot=stats([x['snapshot_s']for x in receipts if'snapshot_s'in x]),rollout_enqueue=stats([x['enqueue_s']for x in receipts if'enqueue_s'in x]),plan_snapshot=stats([x['snapshot_s']for x in plans if'snapshot_s'in x]),plan_enqueue=stats([x['enqueue_s']for x in plans if'enqueue_s'in x]),
  diagnostics_finalization=stats([x['diagnostics_finalize_s']for x in r['rollout_submit']]),exact_projection=stats(values('projection_s','progress')),progress_stage=stats(values('progress_stage_s','progress')),startup_s=r['startup']['initialization_s'],
  worker_cpu_observed=stats(values('cpu_s')),worker_cpu_s_observed_events=sum(values('cpu_s')),worker_rss_highwater_kib=dict(n=len(rss),median=float(np.median(rss)),p95=float(np.percentile(rss,95)),p99=float(np.percentile(rss,99)),max=max(rss))if rss else None,parent_peakrss_kib=r['parent_maxrss_kib'],queues=r['queues'],deduplicated_online_sources=deduplicated,
  submit_rejections=[x for x in receipts+plans if not x.get('accepted')],overrun_events=sum(e.get('status')=='overrun_discarded'for e in events),stale_events=sum('stale'in e.get('status','')for e in events),
  non_success=[{k:e.get(k)for k in ('stream','status','reason','sequence')}for e in events if e.get('status')not in(None,'diagnostic_only','plan_prepared')],**FLAGS)


def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--esp-domain',type=Path);p.add_argument('--maps',nargs='+',default=['esp','new'],choices=['esp','new']);p.add_argument('--steps',type=int,default=6);a=p.parse_args()
 if not 1<=a.steps<=12:raise ValueError('short experiment only')
 if len(set(a.maps))!=len(a.maps):raise ValueError('duplicate_maps')
 a.output.mkdir(exist_ok=False,parents=True);summaries=[];verification=[];allrows=[]
 for name in a.maps:
  folder=a.output/name;folder.mkdir();track=TrackData(ROOT/f'maps/frenet/{name}/geometry',ROOT/f'maps/{name}.yaml')
  domain,domain_source=load_or_build_domain(track,name,folder,a.esp_domain)
  disabled=run_mode(folder/'fresh_disabled',track,domain,name,a.steps,'disabled')
  v1=run_mode(folder/'fresh_v1',track,domain,name,a.steps,'worker')
  v2=run_v2(folder/'fresh_v2',track,domain,name,a.steps)
  plans=[f['plan']for f in v2['frames'][:-1]]
  paired_disabled=run_mode(folder/'paired_disabled',track,domain,name,len(plans),'disabled',plans=plans)
  paired_v1=run_mode(folder/'paired_v1',track,domain,name,len(plans),'worker',plans=plans)
  paired_v2=run_v2(folder/'paired_v2',track,domain,name,len(plans),plans=plans)
  if not all(parity(v2,r)for r in (paired_disabled,paired_v1,paired_v2)):raise ValueError('native_control_or_physics_changed')
  if not v2['records']==paired_v1['records']==paired_v2['records']:raise ValueError('native_diagnostics_changed')
  for run in (v2,paired_v2):
   if any(e.get('status')=='invalid_input'for e in run['events']):raise ValueError('unexpected_stage_input_failure')
   if not any(e.get('status')=='plan_prepared'for e in run['events']):raise ValueError('no_valid_length_preparation')
  rows=[];maximum=0.
  for label,run in [('fresh_v2',v2),('paired_v2',paired_v2)]:
   v=verify_v2(run,track.geometry);maximum=max(maximum,v['maximum_error']);rows+=[dict(run_label=label,**r)for r in v['rows']]
  validate_costs(v1,track.geometry);validate_costs(paired_v1,track.geometry)
  allrows+=rows;write(folder/'cost_options.json',rows);write(folder/'validation_report.json',dict(native_controls_states_actions_buffers_ticks_equal=True,sidecar_equal=True,options_checked=len(rows),maximum_cost_error=maximum,tolerance=1e-9,**FLAGS))
  def v1_summary(run):
   e=[x for x in run['events']if x.get('result')];online=[x for x in e if x.get('received_during_control_loop')]
   return dict(online=len(online),drain=len(e)-len(online),online_hz=len(online)/run['report']['loop_wall_s'],age=stats([x['consumer_age_s']for x in e]),compute=stats([x['worker_compute_s']for x in e]),planner_step=stats([x['step_s']for x in run['report']['timings']]))
  summaries.append(dict(map=name,fresh_v1=v1_summary(v1),fresh_v2=summarize_v2(v2),paired_v1=v1_summary(paired_v1),paired_v2=summarize_v2(paired_v2),disabled=stats([x['step_s']for x in disabled['report']['timings']]),paired_disabled=stats([x['step_s']for x in paired_disabled['report']['timings']]),maximum_cost_error=maximum,**FLAGS))
  write(folder/'manifest.json',dict(track_manifest=track.manifest,geometry_pin=track.provenance['manifest_sha256'],domain_source=domain_source,**source_git(),source_hashes={str(f.relative_to(ROOT)):sha(f)for f in [* (ROOT/'f1tenth_benchmarks/research/overtaking').glob('*.py'),Path(__file__).resolve(),ROOT/'params/vehicle_params.yaml',ROOT/'params/simulator_params.yaml',ROOT/'f1tenth_benchmarks/simulator/dynamics_simulator.py']},**FLAGS))
 write(a.output/'summary.json',summaries);write(a.output/'component_results.json',allrows)
 fields=['map','run_label','stage','source_control_step','source_sim_time_s','evaluation_id','prediction_group_id','candidate_id','target_speed_mps','native_safe','native_reason','reference_only','status','requested_horizon_s','checked_range_s','pair_complete','length_m','risk_m2_s','progress_m_s','partial_risk_m2_s','partial_progress_m_s','length_status','risk_status','progress_status','progress_scope','three_components_ready_for_inspection','latest_view_eligible','received_during_control_loop','consumer_age_s']
 with(a.output/'component_results.csv').open('x',newline='')as f:
  writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
  for row in allrows:writer.writerow({k:json.dumps(row[k])if isinstance(row.get(k),(list,dict))else row.get(k)for k in fields})
 write(a.output/'environment.json',dict(python=platform.python_version(),platform=platform.platform(),cpu_count=os.cpu_count(),**FLAGS));print(json.dumps(summaries,indent=2),flush=True)
if __name__=='__main__':main()

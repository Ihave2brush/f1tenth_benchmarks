"""Read-only length breakdown from explicit plan inputs; no native simulation."""
import argparse,cProfile,pstats,json,time,sys
from pathlib import Path
from unittest.mock import patch
from collections import defaultdict
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from f1tenth_benchmarks.research.overtaking import path_length_feature_v1 as m
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_benchmarks.research.overtaking.staged_cost_inputs_v2 import prepare_plan_lengths_v2
ROOT=Path(__file__).resolve().parents[1]
def main():
 p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--repeats',type=int,default=3);p.add_argument('--run-label',default='fresh_v2');p.add_argument('--source-step',type=int,default=0);p.add_argument('--maps',nargs='+',default=['esp','new'],choices=['esp','new']);a=p.parse_args()
 if not 1<=a.repeats<=20:raise ValueError('bounded_repeats_required')
 a.output.mkdir(exist_ok=False)
 rows=[]
 for name in a.maps:
  source=a.source/name/a.run_label/'frames.json';frames=json.loads(source.read_text());matches=[f for f in frames if f['ego_state']['control_step']==a.source_step and f.get('plan')is not None]
  if len(matches)!=1:raise ValueError('missing_or_ambiguous_plan_source')
  frame=matches[0];plan=frame['plan'];state=frame['ego_state']
  track=TrackData(ROOT/f'maps/frenet/{name}/geometry',ROOT/f'maps/{name}.yaml')
  if plan['geometry_id']!=track.geometry.geometry_id or (plan['source_control_step'],plan['source_sim_time_s'],plan['source_pose'])!=(state['control_step'],state['sim_time_s'],state['pose']):raise ValueError('plan_source_or_geometry_mismatch')
  for mode in ('full_research','plan_ready'):
   for repeat in range(a.repeats):
    timers=defaultdict(float);calls=defaultdict(int);depth=[0]
    integral=m._integral;positions=m._positions;verify=m._verify_v2_in_memory;edges=m._integration_edges;bs=m.BSpline
    def measure(label,func,*args,**kw):
     t=time.perf_counter()
     try:return func(*args,**kw)
     finally:timers[label]+=time.perf_counter()-t;calls[label]+=1
    def wi(*args,**kw):
     depth[0]+=1
     try:return measure('integral_16_32',integral,*args,**kw)
     finally:depth[0]-=1
    def wp(*args,**kw):return measure('positions_inside_integral'if depth[0]else'positions_xy_diagnostic'if len(args[3])>2 else'positions_endpoints',positions,*args,**kw)
    t=time.perf_counter()
    with patch.object(m,'_integral',wi),patch.object(m,'_positions',wp),patch.object(m,'_verify_v2_in_memory',lambda *v,**k:measure('plan_binding',verify,*v,**k)),patch.object(m,'_integration_edges',lambda *v,**k:measure('integration_domain',edges,*v,**k)),patch.object(m,'BSpline',lambda *v,**k:measure('spline_build',bs,*v,**k)):
     result=m.evaluate_path_length_features(plan,track.geometry)if mode=='full_research'else prepare_plan_lengths_v2(plan,track.geometry,revision=track.provenance['manifest_sha256'])['length_result']
    elapsed=time.perf_counter()-t
    rows.append(dict(map=name,mode=mode,repeat=repeat,wall_s=elapsed,timers_s=dict(timers),calls=dict(calls),lengths={r['candidate_id']:r['frenet_integral_length_m']for r in result['paths']},source=str(source)))
  profiler=cProfile.Profile();profiler.runcall(m.evaluate_path_length_features,plan,track.geometry);profiler.dump_stats(str(a.output/(name+'.prof')))
  with(a.output/(name+'_cprofile.txt')).open('x')as f:pstats.Stats(profiler,stream=f).sort_stats('cumtime').print_stats(30)
 for name in a.maps:
  subset=[r for r in rows if r['map']==name];expected=subset[0]['lengths']
  assert all(all((x is None and r['lengths'][k]is None)or abs(x-r['lengths'][k])<=1e-9 for k,x in expected.items())for r in subset)
 with(a.output/'profile.json').open('x')as f:json.dump(dict(results=rows,overlapping_positions_inside_integral=True,source_files_read_only=True),f,indent=2)
 print([(r['map'],r['mode'],round(r['wall_s'],3))for r in rows])
if __name__=='__main__':main()

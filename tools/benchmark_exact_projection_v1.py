"""Portable synthetic or explicit saved-ESP exact projection paired replay.

No generator, native rollout, Model/Producer harness, or control calls.
"""
import argparse
from copy import deepcopy
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import platform
import sys
from time import perf_counter
import tracemalloc
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'tests'/'research')]
from f1tenth_benchmarks.research.core.geometry import load_geometry
from f1tenth_benchmarks.research.core.geometry.tracker import TrackingOptions
from f1tenth_benchmarks.research.overtaking.offline_rollout_frenet_v1 import project_rollout_record
from f1tenth_benchmarks.research.overtaking.realtime_cost_inputs_v1 import RuntimeCostContext,prepare_runtime_length_cache
from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import prepare_projection_bundle,evaluate_runtime_cost_core,tree
from f1tenth_benchmarks.research.overtaking.exact_projection_accelerator_v1 import ExactGeometryView,prepare_exact_projection,exact_compiled_ray
from tools.check_runtime_cost_archive_v1 import source_frame
from tools.check_offline_frenet_archive_v1 import compare


def write(path,value):
    with path.open('x') as f:json.dump(value,f,indent=2,allow_nan=False)


def stats(values):
    a=np.asarray(values)*1000
    return dict(n=len(a),median_ms=float(np.median(a)),p95_ms=float(np.percentile(a,95)),
                p99_ms=float(np.percentile(a,99)),max_ms=float(a.max()),samples_ms=a.tolist())


def synthetic_cases(options,groups,samples):
    # Shipped test support, not a duplicate dynamics/projection implementation.
    from runtime_cost_test_support_v1 import case,POLICY,PROJECTION
    from test_offline_rollout_frenet_v1 import data
    _,context=case();geometry=context.geometry;cases=[]
    for step in range(3):
        record,context=case(geometry);src=record['source'];src.update(source_control_step=step,source_sim_time_s=10.+step*.1)
        _,ego=data(geometry,[.5+step*.05]);_,lead=data(geometry,[1.5+step*.025])
        for actor in (ego,lead):actor.update(control_step=step,sim_time_s=src['source_sim_time_s'],valid=True)
        src.update(ego_state=ego,lead_state=lead)
        plan=record['plan_snapshot'];plan.update(source_control_step=step,source_sim_time_s=src['source_sim_time_s'],source_pose=ego['pose'],plan_id=step)
        template=deepcopy(plan['paths'][0]);template['points']=[dict(x=float(geometry.reference(s)['xy'][0]),y=float(geometry.reference(s)['xy'][1])) for s in (.5+step*.05,3.5+step*.05)];plan['paths']=[]
        for cid in range(1,6):plan['paths'].append(dict(deepcopy(template),candidate_id=cid,sampled_valid=True,path_type='reference_centerline' if cid==3 else 'state_matched_trajectory'))
        record['lead_predictions']=[];grids={}
        for group in range(groups):
            times=[k*(.05 if group%2==0 else .04) for k in range(samples)];poses,_=data(geometry,[1.5+step*.025+(.4+.1*group)*t for t in times],times)
            grids[group]=(times,poses);record['lead_predictions'].append(dict(prediction_group_id='g'+str(group),requested_sample_times_s=times,poses=[s['pose'] for s in poses]))
        template=deepcopy(record['options'][0]);record['options']=[]
        for index in range(options):
            group=index%groups;times,lead_samples=grids[group];speed=.7+.1*(index%5)+.05*(index//5);cid=1+index%5
            poses,_=data(geometry,[.5+step*.05+speed*t for t in times],times)
            option=dict(deepcopy(template),candidate_id=cid,evaluation_id='e'+str(index),prediction_group_id='g'+str(group),target_speed_mps=speed,
                source_path_type=plan['paths'][cid-1]['path_type'],reference_only=cid==3,requested_sample_times_s=times,
                requested_horizon_s=times[-1],last_integrated_t_s=times[-1],evaluation_complete=True,
                samples=[dict(t_s=t,ego_pose=e['pose'],lead_pose=l['pose'],signed_min_pair_clearance_m=.26-.005*k) for k,(t,e,l) in enumerate(zip(times,poses,lead_samples))])
            record['options'].append(option)
        lengths=prepare_runtime_length_cache(plan,geometry.geometry_id,{i:3. for i in range(1,6)},method='cached_xy_polyline')
        cases.append(dict(name='synthetic',step=step,record=record,context=context,lengths=lengths,golden=None,offline=None))
    return geometry,cases,'synthetic-straight-v1',{}


def archive_cases(root,geometry_dir,map_yaml):
    geometry=load_geometry(str(geometry_dir),str(map_yaml),inspect=True);cases=[]
    protected={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in root.rglob('*') if p.is_file()}
    for path in [*geometry_dir.rglob('*'),map_yaml]:
        if path.is_file():protected[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
    for name in ('smoke','follow','slow','close'):
        folder=root/name;read=lambda name:json.loads((folder/name).read_text())
        records=[json.loads(line) for line in (folder/'rollout_diagnostics.jsonl').read_text().splitlines() if line.strip()]
        groups=read('group_audit.json');offline=read('frenet_projection.json');frames=read('frames.json');goldens=read('summary.json')
        if not len(records)==len(groups)==len(offline):raise ValueError('source_count_mismatch')
        for record,group,old in zip(records,groups,offline):
            source_frame(record,frames)
            context=RuntimeCostContext(geometry,risk_policy=group['options'][0]['cost_components']['policy'],tracking_options=TrackingOptions(**old['tracking_options']))
            lengths=None
            if record['plan_snapshot'] is not None:
                values={p['candidate_id']:p['frenet_integral_length_m'] for p in group['path_length_results'][0]['result']['paths'] if p['frenet_integral_length_m'] is not None}
                lengths=prepare_runtime_length_cache(record['plan_snapshot'],geometry.geometry_id,values,method='cached_frenet_integral')
            src=record['source'];gold=[g for g in goldens if (g['source_control_step'],g['source_sim_time_s'])==(src['source_control_step'],src['source_sim_time_s'])]
            cases.append(dict(name=name,step=src['source_control_step'],record=record,context=context,lengths=lengths,golden=gold,offline=old))
    revision='manifest-sha256:'+hashlib.sha256((geometry_dir/'manifest.json').read_bytes()).hexdigest()
    return geometry,cases,revision,protected


def measure(fn,repeats,warmup):
    for _ in range(warmup):fn()
    times=[]
    for _ in range(repeats):
        start=perf_counter();fn();times.append(perf_counter()-start)
    tracemalloc.start();fn();retained,peak=tracemalloc.get_traced_memory();tracemalloc.stop()
    return dict(stats(times),python_peak_bytes=peak,python_retained_bytes=retained)


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--archive-root',type=Path);p.add_argument('--geometry-dir',type=Path);p.add_argument('--map-yaml',type=Path)
    p.add_argument('--options',type=int,default=5);p.add_argument('--groups',type=int,default=2);p.add_argument('--samples',type=int,default=11)
    p.add_argument('--repeats',type=int,default=10);p.add_argument('--warmup',type=int,default=1);a=p.parse_args()
    if a.repeats<2 or a.warmup<0 or not 1<=a.groups<=min(5,a.options) or a.options>20 or not 2<=a.samples<=33:raise ValueError('invalid_benchmark_counts')
    if a.archive_root and (a.geometry_dir is None or a.map_yaml is None):raise ValueError('explicit_geometry_paths_required')
    a.output.mkdir(parents=True,exist_ok=False)
    start=perf_counter()
    geometry,cases,revision,protected=archive_cases(a.archive_root,a.geometry_dir,a.map_yaml) if a.archive_root else synthetic_cases(a.options,a.groups,a.samples)
    setup=perf_counter()-start;start=perf_counter();view=ExactGeometryView(geometry,revision=revision);view_init=perf_counter()-start
    first=cases[0]['record']['source']['ego_state']['frenet']['s_wrapped'];ref=geometry.reference(first)
    start=perf_counter();exact_compiled_ray(view.raster,ref['xy'],[1.,0.],view.corridor);first_ray=perf_counter()-start
    measured=[];verified=[];total=0
    def project(b,accelerated):
        return prepare_exact_projection(b['record'],b['context'],view=view,geometry_revision=revision) if accelerated else prepare_projection_bundle(b['record'],b['context'])
    def full(b,accelerated):
        return evaluate_runtime_cost_core(b['record'],b['context'],length_cache=b['lengths'],projection_bundle=project(b,accelerated))
    for b in cases:
        before=deepcopy(b['record']);view.clear();native=project(b,False);fast=project(b,True)
        assert tree(native.entries)==tree(fast.entries),('projection_mismatch',b['name'],b['step'])
        old=full(b,False);new=full(b,True);assert old['options']==new['options']
        if b['offline'] is not None:
            compare(b['offline'],project_rollout_record(b['record'],geometry,tracking_options=b['context'].tracking_options,anchor_tolerance_m=b['offline']['anchor_tolerance_m']))
            assert len(new['options'])==len(b['golden'])
            for row,gold in zip(new['options'],b['golden']):
                for k in ('candidate_id','evaluation_id','prediction_group_id','target_speed_mps','native_safe','native_reason','source_control_step','source_sim_time_s'):assert row[k]==gold[k],k
                for k,gk in [('length_m','J_length_m'),('risk_m2_s','J_risk_m2_s'),('progress_m_s','J_progress_m_s'),('partial_risk_m2_s','partial_risk_m2_s'),('partial_progress_m_s','partial_progress_m_s')]:
                    x,y=row[k],gold[gk];assert (x is None)==(y is None),k
                    if x is not None:assert np.isfinite(x) and np.isfinite(y) and abs(x-y)<1e-9,(k,x,y)
        assert b['record']==before
        total+=len(new['options']);verified.append(dict(case=b['name'],step=b['step'],result=new))
        for name,accelerated,cold,with_cost in [('native_projection',False,False,False),('exact_cold_projection',True,True,False),('exact_warm_projection',True,False,False),('native_full',False,False,True),('exact_cold_full',True,True,True),('exact_warm_full',True,False,True)]:
            def fn():
                if cold:view.clear()
                return full(b,accelerated) if with_cost else project(b,accelerated)
            result=measure(fn,a.repeats,a.warmup)
            measured.append(dict(case=b['name'],step=b['step'],mode=name,options=len(b['record']['options']),groups=len(b['record']['lead_predictions']),
                samples=sum(len(o['samples']) for o in b['record']['options']),grid_sizes=sorted({len(o['requested_sample_times_s']) for o in b['record']['options']}),
                horizons_s=sorted({o['requested_horizon_s'] for o in b['record']['options']}),cache=view.cache_stats() if accelerated else None,**result))
            print(b['name'],b['step'],name,round(result['p95_ms'],3),flush=True)
    sequential=[]
    for accelerated in (False,True):
        for cycle in range(a.repeats):
            previous=None
            for b in cases:
                if previous!=b['name']:view.clear();previous=b['name']
                start=perf_counter();full(b,accelerated);elapsed=perf_counter()-start
                sequential.append(dict(mode='exact_sequential_full' if accelerated else 'native_sequential_full',cycle=cycle,case=b['name'],step=b['step'],elapsed_s=elapsed,cache=view.cache_stats() if accelerated else None))
    modes=[]
    for mode in sorted({r['mode'] for r in measured}):
        rows=[r for r in measured if r['mode']==mode];modes.append(dict(mode=mode,max_case_p95_ms=max(r['p95_ms'] for r in rows),**stats([t/1000 for r in rows for t in r['samples_ms']])))
    for mode in ('native_sequential_full','exact_sequential_full'):
        modes.append(dict(mode=mode,**stats([r['elapsed_s'] for r in sequential if r['mode']==mode])))
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in protected.items())
    write(a.output/'measurements.json',measured);write(a.output/'sequential.json',sequential);write(a.output/'summary.json',modes)
    write(a.output/'parity.json',dict(options=total,records=len(cases),exact_runtime_value_parity=True,saved_golden_tolerance=1e-9,rows=verified))
    write(a.output/'manifest.json',dict(source_classification='supplied_saved_archive_offline_replay_not_authentication' if a.archive_root else 'synthetic_pose_math_not_native_rollout',
        geometry_id=geometry.geometry_id,
        source_sha256=protected,geometry_revision=revision,python=sys.version,platform=platform.platform(),numpy=np.__version__,
        source_setup_s=setup,view_init_s=view_init,first_ray_including_JIT_or_disk_cache_s=first_ray,repeats=a.repeats,warmup=a.warmup,
        module_sha256=hashlib.sha256((ROOT/'f1tenth_benchmarks/research/overtaking/exact_projection_accelerator_v1.py').read_bytes()).hexdigest(),
        scope='Measured functions include projection, optionally adapter/cost; exclude source loading, native generation/rollout, ROS and IO. Lengths precomputed. Query-cold is not JIT/OS-cold. Warm identical replay is not new-source evidence.',
        inspection_only=True,planning_allowed=False,formal_comparison_qualified=False))
    print('Verified',total,'options; no source changes',flush=True)

if __name__=='__main__':main()

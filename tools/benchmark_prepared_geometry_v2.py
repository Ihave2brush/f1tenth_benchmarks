"""Portable startup/query benchmark and opt-in native Pipeline V2 A/B probe.

Uses unchanged Pipeline workers. The experimental child startup factory changes
only geometry loading; no math or worker orchestration is copied. Not a public
Pipeline loader API, and not a production controller integration.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import platform
import resource
import sys
from time import perf_counter
import tracemalloc
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from f1tenth_benchmarks.research.overtaking import prepared_geometry_v2 as archive
from f1tenth_benchmarks.research.overtaking.track_data import TrackData


def write(path, value):
    with path.open('x') as f: json.dump(value, f, indent=2, allow_nan=False)


def stats(values):
    x=np.asarray(values)*1000
    return dict(n=len(x), median_ms=float(np.median(x)), p95_ms=float(np.percentile(x,95)),
                p99_ms=float(np.percentile(x,99)), max_ms=float(max(x)))


def measure(fn, repeats):
    times=[]
    for _ in range(repeats):
        t=perf_counter(); fn(); times.append(perf_counter()-t)
    tracemalloc.start();fn();current,peak=tracemalloc.get_traced_memory();tracemalloc.stop()
    return dict(**stats(times), python_peak_bytes=peak, python_retained_bytes=current)


def load_policy(info, source, map_yaml):
    return dict(directory=info['path'], expected_archive_pin=info['archive_pin'],
                expected_geometry_id=info['geometry_id'], expected_source_pin=info['source_pin'],
                expected_map_id=info['map_id'], expected_code_pin=info['code_pin'],
                source_directory=str(source), map_yaml=str(map_yaml))


def load(policy):
    return archive.load_prepared_geometry(**policy)


def _prepared_worker(kind, specs, stop, config):
    # A spawn-local test seam: parent/native Planner TrackData remains untouched.
    from f1tenth_benchmarks.research.overtaking import staged_cost_process_v2 as module
    original=module._open_context
    def opened(cfg):
        policy=cfg['prepared_geometry_test_policy']
        if cfg['revision']!=policy['expected_source_pin'] or Path(cfg['map_yaml']).resolve()!=Path(policy['map_yaml']).resolve() or Path(cfg['geometry_dir']).resolve()!=Path(policy['source_directory']).resolve():
            raise ValueError('worker_archive_policy_mismatch')
        geometry,info=load(policy)
        manifest=json.loads((Path(cfg['geometry_dir'])/'manifest.json').read_text())
        return SimpleNamespace(geometry=geometry,manifest=manifest,
                               provenance=dict(manifest_sha256=info['source_pin']))
    module._open_context=opened
    try:
        (module._length_worker if kind=='length' else module._rollout_worker)(specs,stop,config)
    finally: module._open_context=original


def prepared_process_class(policy):
    from f1tenth_benchmarks.research.overtaking.staged_cost_process_v2 import StagedCostProcessV2
    class PreparedTestProcess(StagedCostProcessV2):
        def __init__(self, config, **kw):
            super().__init__(dict(config,prepared_geometry_test_policy=policy),**kw)
        def start(self):
            if self.processes: raise RuntimeError('already_started')
            for kind,names in [('length',('plans','length','updates')),
                               ('rollout',('rollouts','updates','risk','progress','full'))]:
                self.processes[kind]=self.ctx.Process(target=_prepared_worker,
                    args=(kind,tuple(self.slots[n].spec for n in names),self.stop,self.config),daemon=True)
            for process in self.processes.values():process.start()
    return PreparedTestProcess


def native_probe(folder, track, policy, name, steps, esp_domain):
    from tools import run_staged_cost_pipeline_v2 as pipeline
    from tools.run_live_cost_shadow_v1 import load_or_build_domain, run_mode, parity
    domain,_=load_or_build_domain(track,name,folder,esp_domain)
    fresh=pipeline.run_v2(folder/'fresh_native',track,domain,name,steps)
    plans=[frame['plan'] for frame in fresh['frames'][:-1]]
    disabled=run_mode(folder/'paired_disabled',track,domain,name,len(plans),'disabled',plans=plans)
    native=pipeline.run_v2(folder/'paired_native',track,domain,name,len(plans),plans=plans)
    original=pipeline.StagedCostProcessV2
    try:
        pipeline.StagedCostProcessV2=prepared_process_class(policy)
        prepared=pipeline.run_v2(folder/'paired_prepared',track,domain,name,len(plans),plans=plans)
    finally: pipeline.StagedCostProcessV2=original
    if not all(parity(fresh,run) for run in (disabled,native,prepared)):
        raise ValueError('native_control_or_physics_changed')
    if not fresh['records']==native['records']==prepared['records']:
        raise ValueError('native_sidecar_changed')
    g,_=load(policy); summaries={}; rows={}
    for label,run,geometry in [('native',native,track.geometry),('prepared',prepared,g)]:
        verified=pipeline.verify_v2(run,geometry)
        if verified['maximum_error']>1e-9: raise ValueError('cost_parity_failed')
        if any(e.get('status')=='invalid_input' for e in run['events']):
            raise ValueError('unexpected_worker_input_failure')
        summaries[label]=dict(summary=pipeline.summarize_v2(run),maximum_cost_error=verified['maximum_error'],
                              option_rows_checked=len(verified['rows']))
        rows[label]=verified['rows']
    write(folder/'component_results.json',rows)
    result=dict(native_controls_actions_physics_buffers_ticks_equal=True,sidecar_equal=True,
                fresh_steps=len(plans),paired=summaries,**archive.FLAGS)
    write(folder/'validation_report.json',result)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--maps',nargs='+',choices=['esp','new','my_map'],default=['new'])
    parser.add_argument('--repeats',type=int,default=3)
    parser.add_argument('--steps',type=int,default=0,help='0 disables fresh native A/B; maximum 6')
    parser.add_argument('--esp-domain',type=Path)
    parser.add_argument('--saved-esp-root',type=Path,help='Optional explicit smoke/follow/slow/close archive')
    args=parser.parse_args()
    if not 1<=args.repeats<=100 or not 0<=args.steps<=6 or len(set(args.maps))!=len(args.maps):
        parser.error('bounded repeats, unique maps and short experiments required')
    args.output.mkdir(parents=True,exist_ok=False)
    root=Path(__file__).resolve().parents[1]; results={}
    for name in args.maps:
        folder=args.output/name;folder.mkdir()
        source=root/f'maps/frenet/{name}/geometry';map_yaml=root/f'maps/{name}.yaml'
        pin=archive.sha(source/'manifest.json')
        info,track=archive.prepare_geometry(source,map_yaml,folder/'archive',expected_source_manifest_sha256=pin)
        write(folder/'receipt.json',info);policy=load_policy(info,source,map_yaml)
        g,loaded=load(policy)
        positions=np.linspace(0,track.geometry.curve.L,17,endpoint=False)
        def query(geometry):
            return [(geometry.reference(float(s)), geometry.boundaries(float(s)),
                     geometry.to_frenet(geometry.reference(float(s))['xy'],geometry.reference(float(s))['psi']))
                    for s in positions]
        if query(g)!=query(track.geometry):raise ValueError('native_query_parity_failed')
        result=dict(offline_archive_preparation_s=info['preparation_s'],archive_bytes=sum(p.stat().st_size for p in (folder/'archive').iterdir()),
                    native_track_data_startup=measure(lambda:TrackData(source,map_yaml),args.repeats),
                    prepared_startup=measure(lambda:load(policy),args.repeats),
                    native_queries=measure(lambda:query(track.geometry),args.repeats),
                    prepared_queries=measure(lambda:query(g),args.repeats),query_count=17,
                    query_parity=True,loaded=loaded)
        if args.steps:
            result['native_probe']=native_probe(folder,track,policy,name,args.steps,args.esp_domain)
        write(folder/'results.json',result);results[name]=result
        print(name,'startup native/prepared p95 ms',result['native_track_data_startup']['p95_ms'],result['prepared_startup']['p95_ms'],flush=True)
    if args.saved_esp_root:
        if 'esp' not in results: parser.error('--saved-esp-root requires --maps esp')
        from tools.benchmark_exact_projection_v1 import archive_cases
        from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import prepare_projection_bundle,evaluate_runtime_cost_core,tree
        from f1tenth_benchmarks.research.overtaking.realtime_cost_inputs_v1 import RuntimeCostContext
        from f1tenth_benchmarks.research.overtaking.exact_projection_accelerator_v1 import ExactGeometryView,prepare_exact_projection
        source=root/'maps/frenet/esp/geometry';map_yaml=root/'maps/esp.yaml'
        old,cases,revision,protected=archive_cases(args.saved_esp_root,source,map_yaml)
        receipt=json.loads((args.output/'esp/receipt.json').read_text());prepared,_=load(load_policy(receipt,source,map_yaml))
        checked=0;all_samples=0; timings={'native_offline':[],'prepared_offline':[],'native_exact':[],'prepared_exact':[]};first={}
        for c in cases:
            record=c['record'];ctx=c['context'];other=RuntimeCostContext(prepared,risk_policy=dict(schema_version=1,policy_id="archive_parity",experimental=True,components=dict(risk=dict(ctx.risk_spec))),tracking_options=ctx.tracking_options)
            projections=[]
            for label,geometry,context in [('native',old,ctx),('prepared',prepared,other)]:
                start=perf_counter();bundle=prepare_projection_bundle(record,context);timings[label+'_offline'].append(perf_counter()-start)
                projections.append(bundle)
                start=perf_counter();view=ExactGeometryView(geometry,revision=revision);b=prepare_exact_projection(record,context,view=view,geometry_revision=revision)
                elapsed=perf_counter()-start;timings[label+'_exact'].append(elapsed)
                if label not in first:first[label]=elapsed
                if tree(bundle.entries)!=tree(b.entries):
                    raise ValueError('exact_accelerator_projection_changed')
            if tree(projections[0].entries)!=tree(projections[1].entries):raise ValueError('prepared_offline_projection_changed')
            a=evaluate_runtime_cost_core(record,ctx,length_cache=c['lengths'],projection_bundle=projections[0])
            b=evaluate_runtime_cost_core(record,other,length_cache=c['lengths'],projection_bundle=projections[1])
            if a['options']!=b['options']:raise ValueError('saved_three_costs_changed')
            checked+=len(record['options']);all_samples+=sum(len(o['samples'])for o in record['options'])
        if any(archive.sha(p)!=h for p,h in protected.items()):raise ValueError('saved_source_changed')
        results['saved_esp']=dict(source_steps=len(cases),options=checked,option_samples=all_samples,exact_cost_error=0.,
                                 sequential_new_sources={k:stats(v)for k,v in timings.items()},
                                 first_call_including_jit_s=first,ordering='native then prepared; JIT cache shared, not symmetric cold-start',sources_unchanged=True)
    write(args.output/'summary.json',dict(results=results,environment=dict(python=platform.python_version(),platform=platform.platform(),cpu_count=os.cpu_count(),
        peakrss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss),**archive.FLAGS))


if __name__=='__main__':main()

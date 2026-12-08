"""Run two-car overtaking with no LiDAR, a centreline lead, and a candidate-controlled ego car."""

import argparse
import csv
import io
from time import perf_counter
from collections import Counter
from dataclasses import asdict
from functools import partial
import json
import math
from pathlib import Path

import numpy as np

from f1tenth_benchmarks.utils.BasePlanner import load_parameter_file
from .continuous_logging import _json_safe
from .overtaking.millimetre_domain import MillimetreDomain
from .overtaking.track_data import TrackData
from .overtaking.two_car_env import (
    TwoCarOvertakingEnv,
    frozen_startup_gc,
    sample_candidate_xy,
    select_candidate_default,
    warmup_two_car_runtime,
)
from .run_two_car import plot


def _load_domain(track, map_name, domain_dir, output, margin):
    step = .005 if map_name == 'new' else .001
    if domain_dir is not None:
        directory = Path(domain_dir)
        domain = MillimetreDomain.load(directory, track.geometry, expected_margin=margin)
        if map_name == 'new' and not math.isclose(domain.step, step, rel_tol=0., abs_tol=1e-12):
            raise ValueError('new requires a 5 mm domain')
        return domain, directory
    if map_name == 'new':
        return MillimetreDomain.build(track.geometry, step=step, margin=margin), output / 'domain'
    historical = {'my_map': 'mm_domain_width27_length51_20261030_001',
                  'esp': 'esp_mm_20ms_20261030_001'}
    directory = Path('Data/research/overtaking') / historical[map_name] / 'domain'
    try:
        return MillimetreDomain.load(directory, track.geometry, expected_margin=margin), directory
    except (FileNotFoundError, ValueError) as exc:
        print(f'Building a 1 mm domain for {map_name}: {exc}', flush=True)
    return MillimetreDomain.build(track.geometry, margin=margin), output / 'domain'


def _timing_ms(seconds):
    if not seconds:
        return None
    ms = np.asarray(seconds) * 1000
    p50, p95 = np.percentile(ms, [50, 95])
    return dict(p50=float(p50), p95=float(p95), max=float(ms.max()))


def _preview(env, frames, output):
    plot_frames = [dict(frame, states=[frame[key]['physical_state'] for key in ('ego_state', 'lead_state')])
                   for frame in frames]
    plan_frame = next((frame for frame in reversed(plot_frames) if frame.get('plan')), None)
    if plan_frame is not None:
        candidates = []
        for path in plan_frame['plan']['paths']:
            try:
                xy = sample_candidate_xy(env.geometry, path, env.config.lookahead_m)
            except ValueError:
                if path['sampled_valid']:
                    raise
                continue
            candidates.append(dict(id=path['candidate_id'], valid=path['sampled_valid'], xy=xy))
        plan_frame['candidates'] = candidates
    plot(env.sim, plot_frames, env.track.control_path, output, candidate_frame=plan_frame)



def _weighted_policy(mode, phase, weights, scales, clearance, switch_margin=None):
    values=tuple(weights)+tuple(scales)+(clearance,)
    if mode=='native':
        if any(value is not None for value in values+(switch_margin,)):
            raise ValueError('cost settings require --cost-selector weighted-fast')
        return None
    if mode!='weighted-fast' or phase!=2:
        raise ValueError('weighted-fast requires Phase 2')
    if any(value is None for value in values):
        raise ValueError('weighted-fast requires explicit weights, scales and clearance reference')
    from .overtaking.fast_cost_selector_v1 import WeightedFastCostPolicyV1
    return WeightedFastCostPolicyV1(tuple(weights),tuple(scales),clearance,
        switch_margin=0. if switch_margin is None else switch_margin)


def _cost_stats(values):
    if not values:return None
    ms=np.asarray(values)*1000
    return dict(n=len(values),median_ms=float(np.median(ms)),p95_ms=float(np.percentile(ms,95)),
                p99_ms=float(np.percentile(ms,99)),max_ms=float(ms.max()))


def _weighted_csv(sources):
    fields=['source_control_step','source_sim_time_s','plan_id','geometry_id','geometry_revision','frame_id',
        'run_id','source_epoch','pool_id','evaluation_id','prediction_group_id','requested_time_grid_id',
        'option_index','candidate_id','target_speed_mps','native_safe','native_reason',
        'requested_horizon_s','checked_horizon_s','checked_start_s','evaluation_complete','reference_only',
        'fast_length_m','fast_min_clearance_shortfall_m','fast_native_progress_cost_m',
        'normalized_length','normalized_risk','normalized_progress','weighted_length','weighted_risk','weighted_progress',
        'weight_length','weight_risk','weight_progress','scale_length_m','scale_risk_m','scale_progress_m',
        'clearance_ref_m','total_cost','rank','native_pool_candidate','weighted_pool_candidate','pool_returned_candidate',
        'executed_candidate_id','executed_target_speed','executed_mode','outer_guard_override','outer_guard_reason',
        'cost_fallback','cost_fallback_reason','cost_selection_invoked','row_kind','missing_feature_mask',
        'cost_total_s','result_ready_s','experimental_policy','real_vehicle_authorized']
    from .overtaking.fast_cost_selector_v1 import HYSTERESIS_FIELDS
    fields += list(HYSTERESIS_FIELDS)
    stream=io.StringIO();writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
    keys=('fast_length_m','fast_min_clearance_shortfall_m','fast_native_progress_cost_m')
    for source in sources:
        common={k:source.get('source',{}).get(k)for k in fields if k in source.get('source',{})}
        common.update({k:source.get(k)for k in ('executed_candidate_id','executed_target_speed','executed_mode',
            'outer_guard_override','outer_guard_reason','cost_fallback','cost_fallback_reason','cost_selection_invoked',
            'experimental_policy','real_vehicle_authorized')})
        metadata=source.get('policy')or{}
        for i,name in enumerate(('length','risk','progress')):
            common['weight_'+name]=metadata.get('weights',[None]*3)[i]
            common['scale_'+name+'_m']=metadata.get('scales_m',[None]*3)[i]
        common.update({k:source.get(k) for k in HYSTERESIS_FIELDS})
        for k in ('raw_cost_winner','final_cost_recommendation'):
            common[k]=(source.get(k) or {}).get('candidate_id')
        common['clearance_ref_m']=metadata.get('clearance_ref_m')
        common['result_ready_s']=source.get('timing',{}).get('source_to_selection_ready_s')
        if not source.get('pools'):
            writer.writerow(dict(common,row_kind='source_without_side_pool'))
        for pool in source.get('pools',[]):
            features={o['evaluation_id']:o for o in pool.get('feature_rows',[])}
            ranked={o['evaluation_id']:o for o in pool['ranking']}
            for option in pool.get('native_options',[]):
                row=dict(common,row_kind='native_pool_option',pool_id=pool['pool_id'])
                row.update({k:option.get(k)for k in ('evaluation_id','option_index','candidate_id','target_speed_mps')})
                row.update(native_safe=option.get('safe'),native_reason=option.get('reason'),
                    cost_fallback=pool['cost_fallback'],cost_fallback_reason=pool['cost_fallback_reason'],
                    outer_guard_override=pool['outer_guard_override'],outer_guard_reason=pool['outer_guard_reason'],
                    cost_total_s=pool.get('timing',{}).get('cost_total_s'))
                row.update({k:pool.get(k) for k in HYSTERESIS_FIELDS})
                for k in ('raw_cost_winner','final_cost_recommendation'):
                    row[k]=(pool.get(k) or {}).get('candidate_id')
                f=features.get(option.get('evaluation_id'),{});rank=ranked.get(option.get('evaluation_id'),{})
                row.update({k:f.get(k)for k in ('prediction_group_id','requested_time_grid_id','requested_horizon_s',
                    'checked_horizon_s','checked_start_s','evaluation_complete','reference_only')+keys})
                row['missing_feature_mask']='|'.join(f.get('missing_feature_mask',[])) if f else 'features_unavailable'
                for i,name in enumerate(('length','risk','progress')):
                    row['normalized_'+name]=rank.get('normalized',{}).get(keys[i])
                    row['weighted_'+name]=rank.get('weighted',{}).get(keys[i])
                row.update(total_cost=rank.get('total_cost'),rank=rank.get('rank'),
                    native_pool_candidate=(pool['native_pool_choice']or{}).get('candidate_id'),
                    weighted_pool_candidate=(pool['cost_pool_recommendation']or{}).get('candidate_id'),
                    pool_returned_candidate=(pool['pool_returned_option']or{}).get('candidate_id'))
                writer.writerow(row)
    return stream.getvalue()


def _write_weighted_outputs(out, sources, policy):
    """All serialization and disk IO is deliberately after the simulation loop."""
    import platform
    started=perf_counter()
    payload=dict(schema='weighted_fast_cost_run_v1',version=1,policy=policy.metadata(),sources=sources,
        experimental_policy=True,real_vehicle_authorized=False,selection_scope='simulator_side_pool')
    json_text=json.dumps(_json_safe(payload),allow_nan=False,indent=2)+'\n'
    csv_text=_weighted_csv(_json_safe(sources))
    serialization_s=perf_counter()-started
    write_started=perf_counter()
    with (out/'cost_selection.json').open('x')as stream:stream.write(json_text)
    with (out/'cost_selection.csv').open('x')as stream:stream.write(csv_text)
    disk_s=perf_counter()-write_started
    keys=('plan_generation_s','selector_total_s','native_rollout_s','guard_view_s','fast_features_s',
          'ranking_s','cost_total_s','full_cycle_s','source_to_selection_ready_s')
    stats={k:_cost_stats([s['timing'][k]for s in sources if s.get('timing',{}).get(k)is not None])for k in keys}
    timing=dict(schema='weighted_fast_cost_timing_v1',version=1,stages=stats,
        post_loop_serialization=_cost_stats([serialization_s]),post_loop_disk_write=_cost_stats([disk_s]),
        python=platform.python_version(),platform=platform.platform(),numpy=np.__version__,
        scope='in-process simulation; nested timing spans overlap; no real-time guarantee',
        real_vehicle_authorized=False)
    with (out/'cost_timing.json').open('x')as stream:json.dump(_json_safe(timing),stream,allow_nan=False,indent=2)
    return timing

def run(output, map_name='my_map', domain_dir=None, seconds=12., gap=2., ego_speed=1.2,
        lead_speed=.9, budget_ms=40., preferred_candidate=3, wall_clearance=.05,
        pair_clearance=.05, ego_start_s=0., phase=1, original_esp_control=False, path_lookahead_m=3.,
        rolling_start=False, laps=None, curve_speed_control=False, measured_bend_caps=False,
        raceline_path=None, raceline_speed=None, skip_raceline_candidates=False,
        cost_selector='native', cost_weight_length=None, cost_weight_risk=None, cost_weight_progress=None,
        cost_scale_length_m=None, cost_scale_risk_m=None, cost_scale_progress_m=None, cost_clearance_ref_m=None, cost_switch_margin=None,
        warmup_steps=3):
    cost_policy=_weighted_policy(cost_selector,phase,
        (cost_weight_length,cost_weight_risk,cost_weight_progress),
        (cost_scale_length_m,cost_scale_risk_m,cost_scale_progress_m),cost_clearance_ref_m,cost_switch_margin)
    if map_name not in ('my_map', 'esp', 'new') or preferred_candidate not in range(1, 6):
        raise ValueError('invalid map or preferred candidate')
    if not math.isfinite(seconds) or seconds <= 0 or not math.isfinite(wall_clearance) or wall_clearance < 0:
        raise ValueError('invalid duration or wall clearance')
    if laps is not None and (type(laps) is not int or laps < 1):
        raise ValueError('laps must be a positive integer')
    if type(warmup_steps) is not int or warmup_steps < 0:
        raise ValueError('warmup_steps must be a non-negative integer')
    out = Path(output)
    if out.exists():
        raise FileExistsError('choose a new output directory')
    track = TrackData(f'maps/frenet/{map_name}/geometry', f'maps/{map_name}.yaml')
    physics = load_parameter_file('simulator_params')
    margin = physics.vehicle_width / 2 + wall_clearance
    domain, directory = _load_domain(track, map_name, domain_dir, out, margin)
    order = (preferred_candidate,) + tuple(i for i in (3, 2, 4, 1, 5) if i != preferred_candidate)
    def _make_env():
        return TwoCarOvertakingEnv(
            track, domain, ego_speed, lead_speed, gap, ego_start_s, budget_ms/1000,
            wall_clearance, pair_clearance,
            selector=partial(select_candidate_default, preferred_order=order), phase=phase,
            original_esp_control=original_esp_control, path_lookahead_m=path_lookahead_m,
            rolling_start=rolling_start, curve_speed_control=curve_speed_control,
            measured_bend_caps=((151., 166., 3.9), (184., 202., 3.8)) if measured_bend_caps else (),
            raceline_path=raceline_path, raceline_speed=raceline_speed,
            raceline_candidates=not skip_raceline_candidates,
            **(dict(cost_policy=cost_policy) if cost_policy is not None else {}),
        )
    if warmup_steps:
        # Default pre-run JIT warmup: compiles all Numba hot-path kernels
        # (dynamics, 3-disc occupancy, fast rollout, B-spline repair) on a
        # throwaway env before `frozen_startup_gc()` freezes startup survivors,
        # preventing cold JIT latency and compiler garbage from leaking into
        # the timed control loop. Pass `warmup_steps=0` to opt out.
        warmup_two_car_runtime(_make_env, steps=warmup_steps)
    env = _make_env()
    frames = [env.reset()]
    cars = ('ego_state', 'lead_state')
    origins = {car: frames[0][car]['frenet'].get('s_unwrapped') for car in cars}
    laps_at = {car: [] for car in cars}
    pass_times = []
    selected, valid = Counter(), Counter()
    plan_times, cycle_times = [], []
    cost_sources=[] if cost_policy is not None else None
    # Reclaim startup/Numba JIT cyclic garbage and freeze static startup objects
    # for the duration of the control loop so CPython Gen-2 GC does not stall a
    # step for ~83 ms while re-scanning ~210k static module/Numba objects.
    with frozen_startup_gc():
        for _ in range(math.ceil(seconds/env.config.control_dt_s)):
            if frames[-1]['terminal_reason'] is not None:
                break
            outer_started=perf_counter() if cost_policy is not None else None
            transition, frame = env.step()
            plan = transition['plan']
            if cost_policy is not None:
                diagnostic=env.last_cost_selection
                if diagnostic is None:
                    raise RuntimeError('weighted Env did not deliver source diagnostics')
                diagnostic['timing'].update(
                    plan_generation_s=plan.get('wall_time_s')if plan else None,
                    selector_total_s=transition.get('decision',{}).get('wall_time_s'))
                for metric in ('guard_view_s','fast_features_s','ranking_s','cost_total_s'):
                    values=[p.get('timing',{}).get(metric)for p in diagnostic['pools']]
                    diagnostic['timing'][metric]=sum(values) if values and all(v is not None for v in values) else None
                cost_sources.append(diagnostic)
                diagnostic['timing']['full_cycle_s']=perf_counter()-outer_started
            cycle_times.append(transition['cycle_wall_time_s'])
            if plan is not None:
                plan_times.append(plan['wall_time_s'])
                valid[plan['sampled_valid_count']] += 1
                if transition['selection_reason'] != 'raceline':
                    selected[transition['selected_candidate_id']] += 1
            frames[-1] = dict(frames[-1], **transition)
            frames.append(frame)
            if laps is not None:
                for car in cars:
                    progress = frame[car]['frenet'].get('s_unwrapped')
                    if progress is None:
                        continue
                    times = laps_at[car]
                    while len(times) < laps and progress-origins[car] >= (len(times)+1)*env.length:
                        times.append(frame['time_s'])
                        print(f"{car}: lap {len(times)}/{laps} at {frame['time_s']:.2f} s", flush=True)
                if phase == 2 and transition['decision']['completed_passes'] > len(pass_times):
                    pass_times.append(frames[-2]['time_s'])
                    print(f'Pass {len(pass_times)} completed at {pass_times[-1]:.2f} s', flush=True)
                if len(cycle_times) % 300 == 0:
                    print(f"Progress: {frame['time_s']:.1f} s · {len(pass_times)} completed passes", flush=True)
                if all(len(times) == laps for times in laps_at.values()) and not frame['terminal_reason']:
                    frame['terminal_reason'] = 'lap_target_reached'
                    break
    end = frames[-1]
    report = dict(map=map_name, lidar='disabled', candidate_control_enabled=True,
                  domain_dir=str(directory.resolve()), domain_fingerprint=domain.metadata['source_fingerprint'],
                  config=asdict(env.config), target_speeds_mps=[ego_speed, lead_speed], ego_start_s=ego_start_s,
                  spawn_gap_m=gap, preferred_order=order, budget_ms=budget_ms, pair_clearance_m=pair_clearance,
                  duration_requested_s=seconds, duration_s=end['time_s'], steps=len(cycle_times),
                  physics_integration_step_s=env.sim.params.timestep / env.sim.cars[0].integration_substeps,
                  terminal_reason=end['terminal_reason'] or 'duration_reached', events=end['events'],
                  plan_ms=_timing_ms(plan_times), cycle_ms=_timing_ms(cycle_times),
                  selected_counts={str(i): selected[i] for i in range(1, 6)},
                  no_selection_steps=selected[None], valid_count_histogram=dict(valid),
                  fallback_steps=sum(f['ego_control']['fallback_used'] for f in frames[:-1]))
    if rolling_start:
        report['initial_speeds_mps'] = list(env.initial_speeds)
    if original_esp_control:
        report['steering_dt_s'] = env.steer_ticks * env.sim.params.timestep
        report['lookahead_policy'] = 'original_esp_speed_linked'
    if phase == 2:
        report['phase'] = phase
        report['completed_passes'] = env.selector.completed_passes
        report['lateral_target_inset_m'] = env.generator.lateral_inset_m
        report['decision_counts'] = dict(Counter(f['decision']['mode'] for f in frames[:-1]))
        report['decision_ms'] = _timing_ms([f['decision']['wall_time_s'] for f in frames[:-1]])
    if curve_speed_control:
        report['curve_speed_control'] = dict(
            lateral_accel_mps2=env.selector.speed_limit.lateral_accel_mps2,
            braking_mps2=env.selector.speed_limit.braking_mps2,
            preview_m=env.selector.speed_limit.preview_m,
            measured_bend_caps=env.selector.speed_limit.measured_bend_caps)
    if env.raceline is not None:
        report['raceline'] = dict(source=str(env.raceline.source), max_speed_mps=env.raceline.max_speed,
                                  candidate_generation_continuous=len(plan_times) == len(cycle_times),
                                  pass_wait_zone_m=list(env.race_pass_wait_zone),
                                  encounter_m=env.raceline.encounter_m,
                                  encounter_times_s=[f['time_s'] for f in frames[:-1]
                                                     if f['decision'].get('encounter_started')])
    if laps is not None:
        report['laps_requested_per_car'] = laps
        report['lap_completion_times_s'] = laps_at
        report['pass_completion_times_s'] = pass_times
    if cost_policy is not None:
        report['weighted_cost']=dict(policy=cost_policy.metadata(),source_count=len(cost_sources),
            experimental_policy=True,real_vehicle_authorized=False)
    out.mkdir(parents=True, exist_ok=False)
    if directory == out / 'domain':
        domain.save(directory)
    for name, data in [('frames.json', frames), ('report.json', report)]:
        with (out / name).open('x') as stream:
            json.dump(_json_safe(data), stream, allow_nan=False)
            stream.write('\n')
    _preview(env, frames, out / 'preview.png')
    if cost_policy is not None:
        _write_weighted_outputs(out,cost_sources,cost_policy)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--phase', type=int, choices=(1, 2), default=1)
    parser.add_argument('--map', choices=('my_map', 'esp', 'new'), default='my_map')
    parser.add_argument('--domain-dir')
    parser.add_argument('--original-esp-control', action='store_true')
    parser.add_argument('--rolling-start', action='store_true')
    parser.add_argument('--curve-speed-control', action='store_true')
    parser.add_argument('--measured-bend-caps', action='store_true')
    parser.add_argument('--raceline-path', help='ESP optimized raceline CSV to track between passes')
    parser.add_argument('--raceline-speed', type=float, help='speed ceiling on the optimized line')
    parser.add_argument('--skip-raceline-candidates', action='store_true',
                        help='skip unused candidate generation on the optimized line for diagnostics')
    parser.add_argument('--path-lookahead-m', type=float, default=3.)
    parser.add_argument('--seconds', type=float, default=12.)
    parser.add_argument('--laps', type=int, help='laps per car measured from their spawn positions; --seconds caps the run')
    parser.add_argument('--gap', type=float, default=2.)
    parser.add_argument('--ego-start-s', type=float, default=0.)
    parser.add_argument('--ego-speed', type=float, default=1.2)
    parser.add_argument('--lead-speed', type=float, default=.9)
    parser.add_argument('--budget-ms', type=float, default=40.)
    parser.add_argument('--preferred-candidate', type=int, choices=range(1, 6), default=3,
                        help='candidate preference for Phase 1')
    parser.add_argument('--wall-clearance', type=float, default=.05)
    parser.add_argument('--pair-clearance', type=float, default=.05)
    parser.add_argument('--cost-selector',choices=('native','weighted-fast'),default='native')
    for name in ('length','risk','progress'):
        parser.add_argument('--cost-weight-'+name,type=float)
        parser.add_argument('--cost-scale-'+name+'-m',type=float)
    parser.add_argument('--cost-clearance-ref-m',type=float)
    parser.add_argument('--cost-switch-margin',type=float)
    parser.add_argument('--warmup-steps', type=int, default=3,
                        help='throwaway JIT warmup steps + post-warmup GC cleanup before timed loop (0 to disable)')
    args = vars(parser.parse_args())
    if args['warmup_steps'] < 0:
        parser.error('warmup_steps must be a non-negative integer')
    try:
        _weighted_policy(args['cost_selector'],args['phase'],
            tuple(args['cost_weight_'+name]for name in ('length','risk','progress')),
            tuple(args['cost_scale_'+name+'_m']for name in ('length','risk','progress')),
            args['cost_clearance_ref_m'],args['cost_switch_margin'])
    except (ValueError,TypeError) as error:
        parser.error(str(error))
    args['map_name'] = args.pop('map')
    print(json.dumps(_json_safe(run(**args)), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()

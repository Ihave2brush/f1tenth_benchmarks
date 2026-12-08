"""Synchronous, LiDAR-free two-car candidate tracking and overtaking."""

from contextlib import contextmanager
import gc
import math
from time import perf_counter

import numpy as np

from .native_option_summary_v1 import guard_option_summary, NativeOptionSummaryV1
from scipy.interpolate import BSpline

from ..collision.discs import OccupancyMap
from ..collision.multi_car import MultiCarSim
from ..core.centreline_control import CentrelinePurePursuit
from ..core.frenet_lap_tracking import CoreLapTracker
from ..core.geometry.tracker import TrackingOptions
from ..run_recorded_candidate_pp import OpenCandidatePP
from f1tenth_benchmarks.utils.BasePlanner import load_parameter_file
from .mm_bspline_repair import BudgetedDomainGenerator
from .raceline_cruise import RacelineCruise, local_track_gap
from .reference_lookup import get_reference_lookup
from .session import SessionConfig, make_plan
from .two_car_decision import OvertakingSelector


def reclaim_startup_gc_garbage(*, freeze_survivors=False):
    """Run a full CPython GC pass right after startup/Numba JIT warmup.

    Why this is needed before entering a real-time control loop (2-part root cause):
      1. Numba JIT cyclic leftovers (`gc.collect()`):
         First-call Numba `@njit` compilation (vehicle dynamics, 3-disc occupancy,
         fast rollout, DDA raycast, and B-spline PPoly kernels) leaves ~83,000+
         cyclic compiler/IR temporary objects in CPython's GC heap. Reclaiming
         them upfront avoids a mid-run ~85 ms collection.
      2. Static startup heap traversal (`gc.freeze()` via `freeze_survivors=True`):
         Even after `gc.collect()`, ~210,000 static module/Numba/SciPy/domain
         objects remain tracked in Generation 2. Whenever long-lived buffers
         grow (e.g., retaining 738 frames in a 3-lap replay) and cross CPython's
         Gen-2 threshold (`long_lived_pending > long_lived_total / 4`), Gen-2
         walks all ~210,000 static startup objects (~83 ms pause!) even to free
         < 400 objects — observed at STEP 389 / 429 on `new` 3-lap and STEP 47
         on `my_map` (where the pause also triggered a false 40 ms B-spline
         repair timeout).
      - Calling `gc.freeze()` moves surviving startup objects into CPython's
        permanent generation so Gen-2 skips scanning them (cutting the 3-lap
        recording worst pause from ~83 ms to ~13.7 ms with 0 steps > 40 ms,
        and keeping online real-time loops at <= 0.1 ms GC overhead).
      - Prefer `frozen_startup_gc()` when entering a scoped simulation loop so
        `gc.unfreeze()` automatically restores normal GC tracking on exit.
    """
    started = perf_counter()
    collected = gc.collect()
    frozen_count = 0
    if freeze_survivors and hasattr(gc, 'freeze'):
        gc.freeze()
        frozen_count = gc.get_freeze_count() if hasattr(gc, 'get_freeze_count') else 0
    return dict(
        collected=int(collected),
        elapsed_ms=float((perf_counter() - started) * 1000.0),
        frozen=bool(freeze_survivors and hasattr(gc, 'freeze')),
        frozen_count=int(frozen_count),
    )


@contextmanager
def frozen_startup_gc():
    """Reclaim startup GC garbage and freeze static survivors for a timed loop.

    On entry: runs `gc.collect()`, and if no process-global GC freeze is
    already active (`gc.get_freeze_count() == 0`), calls `gc.freeze()` so
    CPython Gen-2 GC does not spend ~83 ms re-scanning ~210k static
    Numba/SciPy/domain startup objects during real-time control or multi-lap
    replay recording.
    On exit: calls `gc.unfreeze()` ONLY when this scope established the freeze,
    preserving any pre-existing caller or outer nested GC freeze policy.
    """
    prior_frozen = gc.get_freeze_count() if hasattr(gc, 'get_freeze_count') else 0
    established_freeze = (prior_frozen == 0)
    stats = reclaim_startup_gc_garbage(freeze_survivors=established_freeze)
    if not established_freeze:
        stats['frozen'] = True
        stats['frozen_count'] = int(prior_frozen)
    stats['preserved_existing_freeze'] = not established_freeze
    try:
        yield stats
    finally:
        if established_freeze and stats['frozen'] and hasattr(gc, 'unfreeze'):
            gc.unfreeze()


def warmup_two_car_runtime(env_factory, *, steps=25, freeze_survivors=False):
    """Compile all Numba hot-path kernels on a throwaway env, then reclaim JIT garbage.

    Parameters
    ----------
    env_factory:
        Zero-argument callable returning a fresh `TwoCarOvertakingEnv` instance.
    steps:
        Number of throwaway warmup steps to execute so dynamics, 3-disc wall
        checks, rollout evaluation, and B-spline repair paths are JIT-compiled
        before timed control begins.
    freeze_survivors:
        If True, call `gc.freeze()` after `gc.collect()` so static startup
        objects are excluded from future Gen-2 GC traversals.
    """
    started = perf_counter()
    executed = 0
    if steps > 0:
        warm_env = env_factory()
        frame = warm_env.reset()
        for _ in range(int(steps)):
            if frame['terminal_reason'] is not None:
                break
            _, frame = warm_env.step()
            executed += 1
        # Drop all references to the throwaway warmup environment before
        # running full GC so both warmup frames and Numba compiler cycles are
        # reclaimed during startup instead of stalling a real-time control step.
        del frame, warm_env
    gc_stats = reclaim_startup_gc_garbage(freeze_survivors=freeze_survivors)
    return dict(
        warmup_steps=executed,
        warmup_ms=float((perf_counter() - started) * 1000.0),
        gc_collected=gc_stats['collected'],
        gc_ms=gc_stats['elapsed_ms'],
        gc_frozen=gc_stats['frozen'],
    )


def sample_candidate_xy(geometry, path, length_m, step_m=.02, *, reference_lookup=None, reference_cache=None):
    """Sample an analytic candidate, or use its recorded polyline."""
    if not np.isfinite([length_m, step_m]).all() or min(length_m, step_m) <= 0:
        raise ValueError('invalid candidate sampling settings')
    spec = path.get('spline')
    if spec is not None:
        spline = BSpline(spec['knots'], spec['coefficients'], spec['degree'], extrapolate=False)
        origin = float(spec.get('source_s_origin', path.get('reference_s_origin', math.nan)))
        if not math.isfinite(origin) or spline.t[spline.k] > 0 or spline.t[-spline.k-1] < length_m:
            raise ValueError('invalid candidate spline domain')
        cache_key = (origin, float(length_m), float(step_m)) if reference_cache is not None else None
        cached = reference_cache.get(cache_key) if cache_key is not None else None
        if cached is not None:
            distance, xy, normal = cached
        else:
            distance = np.linspace(0., length_m, max(2, math.ceil(length_m / step_m)) + 1)
            lookup = reference_lookup if reference_lookup is not None else get_reference_lookup(geometry)
            sample_fn = lookup.sample if lookup is not None else geometry.curve.sample
            xy, tangent, _, _ = sample_fn(origin + distance)
            normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
            if cache_key is not None:
                reference_cache[cache_key] = (distance, xy, normal)
        points = xy + spline(distance)[:, None] * normal
    else:
        points = np.array([[p['x'], p['y']] for p in path.get('points', [])], dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.isfinite(points).all():
        raise ValueError('candidate requires at least three finite XY points')
    return points


def select_candidate_default(plan_event, ego_state, lead_state, preferred_order=(3, 2, 4, 1, 5)):
    """Pick the first candidate that passes the planning and footprint gates."""
    valid = {p['candidate_id']: p for p in plan_event['paths']
             if p['sampled_valid'] and p.get('footprint_sampled_valid')}
    path = next((valid[i] for i in preferred_order if i in valid), None)
    return dict(selected_candidate_id=path['candidate_id'] if path else None,
                selected_path=path, selection_reason='preferred_valid' if path else 'no_valid_candidate',
                costs={})


class EgoCandidateController:
    _supports_reference_cache = True

    def __init__(self, geometry, config, vehicle, speed_linked_pp=None, reference_lookup=None):
        self.geometry = geometry
        self.config = config
        self.vehicle = vehicle
        self.speed_linked_pp = speed_linked_pp
        self.reference_lookup = reference_lookup

    def lookahead(self, speed):
        if self.speed_linked_pp is None:
            return self.config.pp_lookahead_m
        pp = self.speed_linked_pp
        return pp.tal_constant_lookahead + max(0., speed) * pp.tal_variable_lookahead / self.vehicle.max_speed

    def pursuit(self, path, *, reference_cache=None):
        xy = sample_candidate_xy(self.geometry, path, self.config.lookahead_m,
                                 reference_lookup=self.reference_lookup,
                                 reference_cache=reference_cache)
        return OpenCandidatePP(xy, self.config.speed_mps, self.config.pp_lookahead_m,
                               self.vehicle.wheelbase, self.vehicle.max_steer)

    def plan(self, pose, path, target_speed=None, *, pursuit=None):
        if path is None and pursuit is None:
            return [0., 0.], dict(fallback_used=True, reason='no_selected_candidate')
        try:
            controller = pursuit if pursuit is not None else self.pursuit(path)
            action, diagnostic = controller.plan(np.asarray(pose, dtype=float))
        except ValueError as exc:
            return [0., 0.], dict(fallback_used=True, reason=str(exc))
        if target_speed is not None:
            action[1] = target_speed
        return action.tolist(), dict(diagnostic, fallback_used=False)


class TwoCarOvertakingEnv:
    """Plan from one shared snapshot, then advance both cars together."""
    # Reserve space for the return before the tight ESP bend at s=184–202 m.
    race_pass_wait_zone = (170., 202.)

    def __init__(self, track, domain, ego_speed=1.2, lead_speed=.9, gap=2., ego_start_s=0.,
                 budget_s=.04, wall_clearance=.05, pair_clearance=.05,
                 selector=select_candidate_default, phase=1, original_esp_control=False, path_lookahead_m=3.,
                 rolling_start=False, curve_speed_control=False, measured_bend_caps=(),
                 raceline_path=None, raceline_speed=None, raceline_candidates=True, option_summary=None,
                 cost_policy=None, cost_domain_context=None, cost_run_id=None):
        if cost_policy is not None:
            from .fast_cost_selector_v1 import WeightedFastCostPolicyV1
            if phase != 2 or not isinstance(cost_policy, WeightedFastCostPolicyV1):
                raise ValueError('weighted cost requires Phase 2 and an explicit valid policy')
            cost_policy.validate()
        self.cost_policy = cost_policy
        self.last_cost_selection = None
        self.track = track
        self.geometry = track.geometry
        self.length = self.geometry.curve.L
        self.vehicle = load_parameter_file('vehicle_params')
        if (not np.isfinite([ego_speed, lead_speed, gap, ego_start_s, budget_s]).all()
                or min(ego_speed, lead_speed) <= 0 or max(ego_speed, lead_speed) > self.vehicle.max_speed
                or not self.geometry.curve.closed or not 0 < gap < self.length or budget_s < 0):
            raise ValueError('invalid two-car settings')
        self.map_id = track.manifest['map_id']
        if original_esp_control and (self.map_id != 'esp' or phase != 2):
            raise ValueError('original control comparison requires ESP Phase 2')
        if curve_speed_control and not original_esp_control:
            raise ValueError('curve speed control requires original ESP control')
        if measured_bend_caps and not curve_speed_control:
            raise ValueError('measured bend caps require curve speed control')
        self.original_esp_control = original_esp_control
        # Near 0.5 m/s the dynamic bicycle equations are stiff. Subdivide only
        # integration, keeping actuator updates and collision sweeps at 10 ms.
        physics = {'dynamics_substeps': 10} if self.map_id == 'new' else None
        self.sim = MultiCarSim(self.map_id, wall_clearance=wall_clearance, pair_clearance=pair_clearance,
                               enable_lidar=False, occupancy_map=OccupancyMap.from_raster(self.geometry.raster),
                               extra_params=physics)
        body = self.sim.bodies[0]
        self.config = SessionConfig(speed_mps=ego_speed, lookahead_m=path_lookahead_m, generation_mode='direct_only',
                                    safety_margin_m=body.width / 2 + wall_clearance,
                                    footprint_check_enabled=True,
                                    footprint_length_m=body.length, footprint_width_m=body.width,
                                    footprint_clearance_m=wall_clearance).for_map(self.map_id)
        if (not math.isclose(domain.metadata['margin_m'], self.config.safety_margin_m, abs_tol=1e-12)
                or self.config.lookahead_m >= self.length):
            raise ValueError('incompatible planning margin or track length')
        self.reference_lookup = get_reference_lookup(self.geometry, domain=domain)
        self.lead = CentrelinePurePursuit(track.control_path, lead_speed, self.config.pp_lookahead_m,
                                        self.vehicle.wheelbase, self.vehicle.max_steer)
        pp_settings = load_parameter_file('GlobalPurePursuit') if original_esp_control else None
        self.steer_ticks = self.sim.params.n_sim_steps if original_esp_control else self.sim.substeps
        self.ego = EgoCandidateController(self.geometry, self.config, self.vehicle, pp_settings,
                                          reference_lookup=self.reference_lookup)
        self.raceline = None
        self.raceline_candidates = raceline_candidates
        if raceline_path is not None:
            if not original_esp_control or not curve_speed_control:
                raise ValueError('raceline switching requires ESP Phase 2 curve speed control')
            self.raceline = RacelineCruise(raceline_path, self.ego,
                                          ego_speed if raceline_speed is None else raceline_speed)
        elif raceline_speed is not None:
            raise ValueError('raceline speed requires a raceline file')
        if self.ego.lookahead(ego_speed) + .15 >= path_lookahead_m:
            raise ValueError('candidate path is too short for PP lookahead')
        self.start_s = (ego_start_s, ego_start_s + gap)
        self.initial_speeds = (ego_speed, lead_speed) if rolling_start else None
        if phase not in (1, 2):
            raise ValueError('invalid overtaking phase')
        self.domain, self.budget_s, self.phase = domain, budget_s, phase
        cost_context = None
        cost_source_context = None
        if cost_policy is not None:
            from .fast_cost_v1 import FastDomainContext
            if option_summary is None:
                from uuid import uuid4
                option_summary = NativeOptionSummaryV1(cost_run_id or ('weighted-' + uuid4().hex))
            cost_context = cost_domain_context if cost_domain_context is not None else FastDomainContext.from_domain(
                domain, geometry_id=self.geometry.geometry_id,
                geometry_revision=track.provenance['manifest_sha256'])
        self.option_summary = option_summary = guard_option_summary(option_summary)
        if cost_policy is not None:
            cost_source_context = dict(run_id=option_summary.observer.run_id, map_id=self.map_id,
                geometry_id=self.geometry.geometry_id, geometry_revision=track.provenance['manifest_sha256'],
                frame_id=track.manifest['frame_id'])
        if option_summary is not None:
            if phase != 2:
                raise ValueError('option summary requires Phase 2')
            option_summary.bind_context(map_id=self.map_id, geometry_id=self.geometry.geometry_id,
                geometry_revision=track.provenance['manifest_sha256'], frame_id=track.manifest['frame_id'])
        self.selector = (OvertakingSelector(self.geometry, self.sim, self.ego, ego_speed, self.steer_ticks,
                                            confirm_pass=original_esp_control, curve_speed_control=curve_speed_control,
                                            measured_bend_caps=measured_bend_caps, option_summary=option_summary,
                                            cost_policy=cost_policy, cost_domain=cost_context,
                                            cost_source_context=cost_source_context,
                                            reference_lookup=self.reference_lookup)
                         if phase == 2 else selector)
        self.frame = None
        if option_summary is not None:
            self.step = option_summary.wrap_step(self.step)

    def reset(self):
        self.last_cost_selection = None
        if getattr(self, 'cost_policy', None) is not None:
            self.selector.record_cost_execution(None)
        if self.option_summary is not None:
            self.option_summary.invalidate('env_reset')
        options = TrackingOptions(max_speed_mps=self.vehicle.max_speed)
        self.trackers = [CoreLapTracker(self.geometry, self.track.control_path, frenet_options=options)
                         for _ in self.start_s]
        self.generator = BudgetedDomainGenerator(self.domain, budget_s=self.budget_s,
                                                 repair_candidates=(1, 2, 4, 5),
                                                 lateral_inset_m=.12 if self.phase == 2 else 0.)
        refs = [self.geometry.reference(s % self.length) for s in self.start_s]
        poses = [[*r['xy'], r['psi']] for r in refs]
        observations, _ = (self.sim.reset(poses) if self.initial_speeds is None
                           else self.sim.reset(poses, speeds=self.initial_speeds))
        if self.phase == 2:
            self.selector.reset()
        self.held_actions = np.zeros((2, 2))
        self.control_step = 0
        self.offsets = None
        self.encounter_active = self.raceline is not None
        return self._observe(observations)

    def _observe(self, observations):
        ego_obs = observations[0]
        states = []
        for tracker, sample in zip(self.trackers, (ego_obs, ego_obs['opponent'])):
            pose = sample['pose']
            speed = sample['vehicle_speed']
            result = tracker.update(pose, ego_obs['simulation_time'], speed)
            states.append(dict(car_id=sample['car_id'], pose=pose.tolist(), speed_mps=speed,
                               physical_state=sample['vehicle_state'].tolist(), valid=result.valid,
                               reason=result.reason, control_step=self.control_step,
                               sim_time_s=ego_obs['simulation_time'],
                               frenet=tracker.frenet if result.valid else dict(valid=False, reason=result.reason),
                               completed_full_laps=tracker.completed_full_laps))
        ego, lead = states
        lead.update(delta_s_wrapped_m=None, delta_s_unwrapped_m=None,
                    euclidean_distance_m=math.dist(ego['pose'][:2], lead['pose'][:2]))
        valid = ego['valid'] and lead['valid']
        if valid:
            raw = [state['frenet']['s_unwrapped'] for state in states]
            if self.offsets is None:
                self.offsets = [round((start - s) / self.length) * self.length
                                for start, s in zip(self.start_s, raw)]
            lead['delta_s_wrapped_m'] = (lead['frenet']['s_wrapped'] - ego['frenet']['s_wrapped']) % self.length
            lead['delta_s_unwrapped_m'] = raw[1] + self.offsets[1] - raw[0] - self.offsets[0]
            if self.raceline is not None:
                lead['delta_s_local_m'] = local_track_gap(lead['delta_s_unwrapped_m'], self.length)
        reason = ('envelope_event' if self.sim.done else None if valid else 'tracking_error')
        self.frame = dict(time_s=ego_obs['simulation_time'], ego_state=ego, lead_state=lead,
                          events=ego_obs['events'], terminal_reason=reason)
        return self.frame

    def _step_with_steering_updates(self, path, target_speed, pursuit=None):
        actions = self.held_actions.copy()
        actions[:, 1] = [target_speed, self.lead.speed]
        pp = pursuit if pursuit is not None else (self.ego.pursuit(path) if path is not None else None)
        if pp is None:
            actions[0] = [0., 0.]
        diagnostic = dict(fallback_used=pp is None)
        updates = []

        def update(tick, current):
            recompute = tick % self.steer_ticks == 0
            if recompute:
                rear, front = self.sim.cars
                if pp is not None:
                    try:
                        command, info = pp.plan(rear.state[[0, 1, 4]], self.ego.lookahead(rear.state[3]))
                        current[0, 0] = command[0]
                        if not updates:
                            diagnostic.update(info)
                    except ValueError as exc:
                        current[0] = [0., 0.]
                        diagnostic.update(fallback_used=True, reason=str(exc))
                current[1] = self.lead.plan(dict(pose=front.state[[0, 1, 4]]), self.ego.lookahead(front.state[3]))
            if not updates or recompute:
                updates.append(dict(physics_tick=tick, time_s=self.sim.time,
                                    steering_recomputed=recompute, actions=current.tolist()))
            return current

        observations, _ = self.sim.step(actions, update_actions=update)
        self.held_actions = actions
        self.selector.held_steering = float(actions[0, 0])
        return observations, updates[0]['actions'], diagnostic, updates

    def _make_plan(self, ego, lead):
        if self.phase == 2:
            policy = self.selector.plan_policy(lead, ego)
            if policy != self.generator.target_policy:
                self.generator.previous.clear()
                self.generator.target_policy = policy
        return make_plan(self.geometry, ego, self.config, self.control_step, generator=self.generator,
                         occupancy_map=self.sim.map, reference_lookup=self.reference_lookup,
                         source_frenet=ego.get('frenet'))

    def _finalize_cost_step(self, selection, started, selection_ready_s, *, control_valid=True):
        """Identical seconds-based boundaries for candidate and raceline steps."""
        selection['timing'].update(source_to_selection_ready_s=selection_ready_s,
                                  full_step_s=perf_counter()-started)
        self.selector.record_cost_execution(selection if control_valid else None)

    def step(self):
        if self.frame is None or self.frame['terminal_reason'] is not None:
            raise RuntimeError('reset a nonterminal session before stepping')
        started = perf_counter()
        self.last_cost_selection = None
        ego, lead = self.frame['ego_state'], self.frame['lead_state']
        if self.option_summary is not None:
            self.option_summary.begin_source(ego, lead)
        race_options = []
        if self.raceline is not None:
            lead = dict(lead, delta_s_unwrapped_m=lead['delta_s_local_m'])
            gap = lead['delta_s_unwrapped_m']
            encounter_started = not self.encounter_active and 0. <= gap <= self.raceline.encounter_m
            self.encounter_active |= encounter_started
            if not self.encounter_active:
                pp, speed, race_options, decision = self.selector.try_raceline(self.raceline, ego, lead)
                if pp is not None:
                    plan = self._make_plan(ego, lead) if self.raceline_candidates else None
                    selection_ready_s = perf_counter()-started
                    if self.option_summary is not None:
                        self.option_summary.attach_plan(plan)
                        self.option_summary.finish_source()
                    observations, actions, diagnostic, updates = self._step_with_steering_updates(None, speed, pp)
                    self.control_step += 1
                    frame = self._observe(observations)
                    if self.cost_policy is not None:
                        from .fast_cost_selector_v1 import finalize_selection_v1
                        source=dict(self.selector.cost_source_context,source_control_step=ego['control_step'],
                            source_sim_time_s=ego['sim_time_s'],source_pose=list(ego['pose']),
                            plan_id=plan.get('plan_id') if plan else None)
                        self.last_cost_selection=finalize_selection_v1([],source,self.cost_policy,None,speed,'raceline',
                            result_ready_s=selection_ready_s)
                        self._finalize_cost_step(self.last_cost_selection, started, selection_ready_s,
                            control_valid=not diagnostic.get('fallback_used', False))
                    return dict(plan=plan, selected_candidate_id=None, selection_reason='raceline',
                                costs=dict(options=race_options), actions=actions, ego_control=diagnostic,
                                steering_updates=updates, decision=decision, raceline_xy=pp.path.tolist(),
                                cycle_wall_time_s=perf_counter()-started), frame
        plan = self._make_plan(ego, lead)
        if self.option_summary is not None:
            self.option_summary.attach_plan(plan)
        passes_before = self.selector.completed_passes if self.raceline is not None else None
        if self.raceline is not None:
            start, end = self.race_pass_wait_zone
            pass_start_allowed = not start <= ego['frenet']['s_wrapped'] < end
            choice = (self.selector(plan, ego, lead, pass_start_allowed=pass_start_allowed,
                                   native_option_prefix=race_options) if self.cost_policy is not None else
                      self.selector(plan, ego, lead, pass_start_allowed=pass_start_allowed))
        else:
            choice = self.selector(plan, ego, lead)
        if self.raceline is not None:
            if self.selector.completed_passes > passes_before:
                self.encounter_active = False
            choice['decision'].update(local_track_gap_m=gap,
                                      encounter_started=encounter_started,
                                      pass_start_allowed=pass_start_allowed,
                                      raceline_rejected=bool(race_options))
            choice['costs']['options'][:0] = race_options
        if self.cost_policy is not None:
            choice['cost_selection']['timing']['source_to_selection_ready_s'] = perf_counter()-started
        if self.option_summary is not None:
            self.option_summary.finish_source()
        selected_id = choice['selected_candidate_id']
        path = next((p for p in plan['paths'] if p['candidate_id'] == selected_id
                     and p['sampled_valid'] and p.get('footprint_sampled_valid')), None)
        if selected_id is not None and path is None:
            raise ValueError('selector must return a valid candidate ID or None')
        target_speed = choice.get('target_speed_mps')
        if target_speed is not None and not 0. <= target_speed <= self.config.speed_mps:
            raise ValueError('selector returned an invalid speed')
        reused_pp = None
        if self.phase == 2 and path is not None:
            cached_pp = getattr(self.selector, '_last_selected_pp', None)
            if cached_pp is not None and cached_pp[0] == plan.get('plan_id') and cached_pp[1] == selected_id:
                reused_pp = cached_pp[2]
        if self.original_esp_control:
            observations, actions, diagnostic, updates = self._step_with_steering_updates(
                path, target_speed, pursuit=reused_pp)
        else:
            ego_action, diagnostic = self.ego.plan(ego['pose'], path, target_speed, pursuit=reused_pp)
            actions = [ego_action, self.lead.plan(lead).tolist()]
            observations, _ = self.sim.step(actions)
        self.control_step += 1
        frame = self._observe(observations)
        transition = dict(plan=plan, selected_candidate_id=selected_id, selection_reason=choice['selection_reason'],
                          costs=choice['costs'], actions=actions, ego_control=diagnostic,
                          cycle_wall_time_s=perf_counter() - started)
        if self.original_esp_control:
            transition['steering_updates'] = updates
        if self.phase == 2:
            transition['decision'] = choice['decision']
        if self.cost_policy is not None:
            self.last_cost_selection = choice['cost_selection']
            self._finalize_cost_step(self.last_cost_selection, started,
                self.last_cost_selection['timing']['source_to_selection_ready_s'],
                control_valid=not diagnostic.get('fallback_used', False))
        return transition, frame

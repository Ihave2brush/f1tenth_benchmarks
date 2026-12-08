"""Tests for unified reference-curve lookup, offline u_sites, Numba occupancy, and PP reuse."""
import math
import numpy as np
import pytest

from test_robust_adaptive_paths import make_straight
from f1tenth_benchmarks.research.collision import discs as discs_mod
from f1tenth_benchmarks.research.collision.discs import OccupancyMap, ThreeDiscBody
from f1tenth_benchmarks.research.core.geometry import load_geometry
from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain
from f1tenth_benchmarks.research.overtaking.reference_lookup import (
    ReferenceLookupTable,
    get_reference_lookup,
)
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv


@pytest.mark.parametrize('map_name', ['my_map', 'new', 'esp'])
@pytest.mark.parametrize('mode,pos_tol,ang_tol,kap_tol', [
    ('su_interp', 1e-8, 1e-8, 1e-8),
    ('exact', 1e-10, 1e-10, 1e-10),
])
def test_closed_track_lookup_matches_exact_curve(map_name, mode, pos_tol, ang_tol, kap_tol):
    geometry = load_geometry(f'maps/frenet/{map_name}/geometry', f'maps/{map_name}.yaml', inspect=True)
    table = ReferenceLookupTable(geometry, mode=mode)
    assert table.source != 'fallback'
    curve = geometry.curve
    rng = np.random.default_rng(123)
    knots = (curve.s_nodes - curve.start_s) % curve.L
    s = np.r_[
        rng.uniform(-curve.L, 2.0 * curve.L, 120),
        knots[:8],
        [-1e-9, 0.0, 1e-9, curve.L - 1e-9, curve.L, 2.0 * curve.L],
    ]
    expected = curve.sample(s)
    actual = table.sample(s)
    assert np.max(np.linalg.norm(actual[0] - expected[0], axis=1)) < pos_tol
    assert np.max(np.linalg.norm(actual[1] - expected[1], axis=1)) < ang_tol
    psi_err = np.abs((actual[2] - expected[2] + np.pi) % (2.0 * np.pi) - np.pi)
    assert np.max(psi_err) < ang_tol
    assert np.max(np.abs(actual[3] - expected[3])) < kap_tol

    # Single-point reference dict schema and accuracy
    ref_ex = geometry.reference(1.234)
    ref_lu = table.reference(1.234)
    assert ref_lu['geometry_id'] == ref_ex['geometry_id']
    assert ref_lu['frame_id'] == 'map'
    assert math.isclose(ref_lu['s_wrapped'], ref_ex['s_wrapped'], abs_tol=1e-12)
    assert math.hypot(ref_lu['xy'][0] - ref_ex['xy'][0], ref_lu['xy'][1] - ref_ex['xy'][1]) < pos_tol
    assert abs(ref_lu['psi'] - ref_ex['psi']) < ang_tol
    assert abs(ref_lu['kappa'] - ref_ex['kappa']) < kap_tol


def test_open_curve_lookup_endpoints_and_validation():
    geometry = make_straight()
    table = ReferenceLookupTable(geometry, mode='su_interp')
    assert table.source == 'startup_su_table'
    s = np.r_[0.0, np.linspace(0.01, geometry.curve.L - 0.01, 40), geometry.curve.L]
    expected = geometry.curve.sample(s)
    actual = table.sample(s)
    for a, b in zip(actual, expected):
        np.testing.assert_allclose(a, b, rtol=0.0, atol=1e-10)
    assert len(table.u_at_many([])) == 0
    for bad in ([-0.01], [geometry.curve.L + 0.01], [float('nan')]):
        with pytest.raises(ValueError):
            table.u_at_many(bad)


def test_offline_domain_u_sites_roundtrip_and_legacy_fallback(tmp_path):
    geometry = load_geometry('maps/frenet/new/geometry', 'maps/new.yaml', inspect=True)
    domain = MillimetreDomain.build(geometry, step=0.005, margin=0.185)
    assert 'u_sites' in domain.arrays
    assert domain.arrays['u_sites'].shape == domain.arrays['sites'].shape
    target = tmp_path / 'new_5mm'
    domain.save(target)
    loaded = MillimetreDomain.load(target, geometry, expected_margin=0.185)
    assert 'u_sites' in loaded.arrays
    table = ReferenceLookupTable(geometry, domain=loaded)
    assert table.source == 'domain_offline_u_sites'
    s = np.linspace(0.0, geometry.curve.L, 100)
    expected = geometry.curve.sample(s)
    actual = table.sample(s)
    assert np.max(np.linalg.norm(actual[0] - expected[0], axis=1)) < 1e-8

    # Legacy domain without u_sites stays supported via startup fallback.
    legacy = MillimetreDomain({k: v for k, v in loaded.arrays.items() if k != 'u_sites'}, loaded.metadata)
    legacy_table = ReferenceLookupTable(geometry, domain=legacy)
    assert legacy_table.source == 'startup_su_table'


def test_cache_invalidation_and_monkeypatch_safety():
    geometry = make_straight()
    t1 = get_reference_lookup(geometry)
    t2 = get_reference_lookup(geometry)
    assert t1 is t2
    geometry.geometry_id += '-changed'
    t3 = get_reference_lookup(geometry)
    assert t3 is not t1

    # Monkeypatched curve.sample or geometry.reference disables lookup cache safely.
    g2 = make_straight()
    orig_ref = g2.reference
    g2.reference = lambda s: orig_ref(s)
    assert get_reference_lookup(g2) is None


def test_occupancy_numba_matches_pure_python_exactly(monkeypatch):
    rng = np.random.default_rng(99)
    occupied = rng.random((40, 50)) < 0.15
    occupied[15:25, 20:30] = False
    body = ThreeDiscBody()
    radius = body.radius + 0.05
    for origin in ([0.0, 0.0, 0.0], [-1.3, 0.7, 0.42], [2.0, -3.0, -math.pi / 2]):
        occ = OccupancyMap(occupied, 0.05, origin)
        poses = np.column_stack([
            rng.uniform(-0.5, 3.0, 120),
            rng.uniform(-0.5, 2.5, 120),
            rng.uniform(-math.pi, math.pi, 120),
        ])
        centres = np.array([body.centres(p) for p in poses])
        fast_single = [occ.intersects(c, radius) for c in centres]
        fast_first = occ.first_intersecting_pose(centres, radius)

        monkeypatch.setattr(discs_mod, '_points_intersect_occupied_numba', None)
        monkeypatch.setattr(discs_mod, '_first_intersecting_batch_numba', None)
        py_single = [occ.intersects(c, radius) for c in centres]
        py_first = occ.first_intersecting_pose(centres, radius)
        monkeypatch.undo()

        assert fast_single == py_single
        assert fast_first == py_first


def test_two_car_env_reuses_selector_pp_during_control(monkeypatch):
    track = TrackData('maps/frenet/new/geometry', 'maps/new.yaml')
    domain = MillimetreDomain.build(track.geometry, step=0.005, margin=0.185)
    env = TwoCarOvertakingEnv(track, domain, ego_speed=1.2, lead_speed=0.75, gap=1.2,
                              phase=2, rolling_start=True)
    env.reset()
    calls = []
    orig_pursuit = env.ego.pursuit

    def counting_pursuit(path, **kw):
        calls.append(path['candidate_id'])
        return orig_pursuit(path, **kw)

    monkeypatch.setattr(env.ego, 'pursuit', counting_pursuit)
    transition, frame = env.step()
    assert frame['terminal_reason'] is None
    cid = transition['selected_candidate_id']
    assert cid is not None
    # Selected candidate PP should only be built once inside Selector, not rebuilt in control.
    assert calls.count(cid) == 1


def test_numba_ray_boundary_matches_python_reference():
    from f1tenth_benchmarks.research.core.geometry.extraction import (
        _ray_boundary_python, ray_boundary, ray_boundary_batch,
    )
    geometry = load_geometry('maps/frenet/new/geometry', 'maps/new.yaml', inspect=True)
    sites = np.linspace(0., geometry.curve.L, 120, endpoint=False)
    xy, tangent, _, _ = geometry.curve.sample(sites)
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    dists_l, bad_l = ray_boundary_batch(geometry.raster, xy, normal, geometry.corridor)
    dists_r, bad_r = ray_boundary_batch(geometry.raster, xy, -normal, geometry.corridor)
    assert bad_l is None and bad_r is None
    for i in range(len(sites)):
        p_n, d_n, k_n, e_n = ray_boundary(geometry.raster, xy[i], normal[i], geometry.corridor)
        p_p, d_p, k_p, e_p = _ray_boundary_python(geometry.raster, xy[i], normal[i], geometry.corridor)
        assert e_n == e_p is None and k_n == k_p
        assert abs(d_n - d_p) < 1e-13 and abs(dists_l[i] - d_p) < 1e-13
        assert np.allclose(p_n, p_p, atol=1e-13)
        _, d_rp, _, e_rp = _ray_boundary_python(geometry.raster, xy[i], -normal[i], geometry.corridor)
        assert e_rp is None and abs(dists_r[i] - d_rp) < 1e-13
    # Non-free start and outside-map corner cases must match error reason strings.
    assert ray_boundary(geometry.raster, [-999., -999.], [1., 0.])[3] == 'center_not_free'
    with pytest.raises(ValueError):
        ray_boundary(geometry.raster, xy[0], [0., 0.])


def test_numba_rollout_and_nearest_match_python_fallback():
    from f1tenth_benchmarks.classic_racing.GlobalPurePursuit import nearest_point_on_trajectory_py2
    from f1tenth_benchmarks.research.overtaking import two_car_decision as tcd
    from f1tenth_benchmarks.research.overtaking.fast_rollout import nearest_on_path_numba
    from f1tenth_benchmarks.research.overtaking.track_data import TrackData
    from f1tenth_benchmarks.research.overtaking.two_car_env import TwoCarOvertakingEnv

    track = TrackData('maps/frenet/new/geometry', 'maps/new.yaml')
    domain = MillimetreDomain.build(track.geometry, step=0.005, margin=0.185)
    env_numba = TwoCarOvertakingEnv(track, domain, 0.85, 0.5, 1.3, 0., 0.04, 0.05, 0.05,
                                    phase=2, path_lookahead_m=1.6)
    env_numba.reset()
    n_sel, n_poses = [], []
    for _ in range(15):
        tr, fr = env_numba.step()
        n_sel.append(tr['selected_candidate_id'])
        n_poses.append(fr['ego_state']['pose'])

    orig_kernel = tcd.rollout_kernel_numba
    tcd.rollout_kernel_numba = None
    try:
        env_py = TwoCarOvertakingEnv(track, domain, 0.85, 0.5, 1.3, 0., 0.04, 0.05, 0.05,
                                     phase=2, path_lookahead_m=1.6)
        env_py.reset()
        p_sel, p_poses = [], []
        for _ in range(15):
            tr, fr = env_py.step()
            p_sel.append(tr['selected_candidate_id'])
            p_poses.append(fr['ego_state']['pose'])
    finally:
        tcd.rollout_kernel_numba = orig_kernel

    assert n_sel == p_sel
    assert max(np.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(n_poses, p_poses)) < 1e-11
    if nearest_on_path_numba is not None:
        pts = np.ascontiguousarray(domain.arrays['xy'][:80], dtype=np.float64)
        diffs = np.ascontiguousarray(np.diff(pts, axis=0), dtype=np.float64)
        l2s = np.ascontiguousarray(np.sum(diffs**2, axis=1), dtype=np.float64)
        q = pts[23] + np.array([0.07, -0.04])
        bx, by, d_n, t_n, i_n = nearest_on_path_numba(float(q[0]), float(q[1]), pts, diffs, l2s)
        p_p, d_p, t_p, i_p = nearest_point_on_trajectory_py2(q, pts, l2s, diffs)
        assert i_n == i_p and abs(d_n - d_p) < 1e-14 and abs(t_n - t_p) < 1e-14
        assert np.allclose([bx, by], p_p, atol=1e-14)


def test_mm_bspline_numba_ppoly_and_slsqp_parity():
    from scipy.interpolate import BSpline, PPoly
    from f1tenth_benchmarks.research.overtaking.constrained_adaptive_paths import evaluate_path_smoothness
    from f1tenth_benchmarks.research.overtaking.mm_bspline_repair import (
        _eval_ppoly_012_numba, _eval_ppoly_val_numba,
        _slsqp_constraints_numba, _slsqp_curv_jac_numba,
    )
    from f1tenth_benchmarks.research.overtaking.robust_adaptive_paths import _basis, curvature_jacobian

    if _eval_ppoly_012_numba is None:
        pytest.skip('Numba unavailable')
    basis = _basis(1.6, 8)
    rng = np.random.default_rng(7)
    coef = rng.uniform(-0.25, 0.25, size=8)
    spline = BSpline(basis.t, coef, basis.k)
    pp = PPoly.from_spline(spline)
    nz = np.diff(pp.x) > 0.0
    pp_c = np.ascontiguousarray(pp.c[:, nz], dtype=np.float64)
    pp_x = np.ascontiguousarray(np.r_[pp.x[:-1][nz], pp.x[-1]], dtype=np.float64)
    pts = np.linspace(0., 1.6, 501)
    d_n, p_n, q_n = _eval_ppoly_012_numba(pp_c, pp_x, pts)
    v_n = _eval_ppoly_val_numba(pp_c, pp_x, pts)
    assert np.max(np.abs(d_n - spline(pts, nu=0))) < 1e-13
    assert np.max(np.abs(v_n - spline(pts, nu=0))) < 1e-13
    assert np.max(np.abs(p_n - spline(pts, nu=1))) < 1e-13
    assert np.max(np.abs(q_n - spline(pts, nu=2))) < 1e-12

    sites = np.linspace(0., 1.6, 33)
    B, D1, D2 = [np.ascontiguousarray(basis(sites, nu=i), dtype=np.float64) for i in range(3)]
    k = rng.uniform(-0.6, 0.6, size=len(sites))
    kp = rng.uniform(-0.4, 0.4, size=len(sites))
    lo = rng.uniform(-0.4, -0.1, size=len(sites))
    hi = rng.uniform(0.1, 0.4, size=len(sites))
    out_n = _slsqp_constraints_numba(B, D1, D2, coef, k, kp, lo, hi, 1.0, 1.7, np.empty(7 * len(sites)))
    d, p, q = B @ coef, D1 @ coef, D2 @ coef
    J, curv = evaluate_path_smoothness(d, p, q, k, kp)
    out_p = np.r_[d - lo, hi - d, 1.0 - p, 1.0 + p, J - 0.2, 1.7 - curv, 1.7 + curv]
    assert np.max(np.abs(out_n - out_p)) < 1e-13

    n = len(sites)
    jac_buf = np.empty((7 * n, 8))
    jac_buf[0:n] = B; jac_buf[n:2*n] = -B; jac_buf[2*n:3*n] = -D1
    jac_buf[3*n:4*n] = D1; jac_buf[4*n:5*n] = -k[:, None] * B
    jac_n = _slsqp_curv_jac_numba(B, D1, D2, coef, k, kp, jac_buf)
    cj_p = curvature_jacobian(B, D1, D2, coef, k, kp)
    jac_p = np.vstack([B, -B, -D1, D1, -k[:, None] * B, -cj_p, cj_p])
    assert np.max(np.abs(jac_n - jac_p)) < 1e-13


def test_reclaim_startup_gc_garbage_and_warmup_runtime():
    """Verify post-warmup GC reclamation, freeze/unfreeze scoping, and warmup helper."""
    import gc
    from f1tenth_benchmarks.research.overtaking.two_car_env import (
        frozen_startup_gc,
        reclaim_startup_gc_garbage,
        warmup_two_car_runtime,
    )

    # Create a cyclic reference island mimicking Numba compiler temporaries.
    a, b = [], []
    a.append(b)
    b.append(a)
    del a, b

    stats = reclaim_startup_gc_garbage(freeze_survivors=False)
    assert stats['collected'] >= 2
    assert stats['elapsed_ms'] >= 0.0
    assert stats['frozen'] is False

    # Verify frozen_startup_gc freezes static objects on enter and unfreezes on exit,
    # while preserving any pre-existing or outer nested process-global GC freeze.
    assert gc.get_freeze_count() == 0
    with frozen_startup_gc() as outer:
        assert outer['frozen'] is True
        assert outer['preserved_existing_freeze'] is False
        assert outer['frozen_count'] > 0
        outer_count = gc.get_freeze_count()
        assert outer_count > 0
        with frozen_startup_gc() as inner:
            assert inner['frozen'] is True
            assert inner['preserved_existing_freeze'] is True
            assert inner['frozen_count'] == outer_count
        # Exiting nested scope must NOT unfreeze outer's freeze.
        assert gc.get_freeze_count() == outer_count
    assert gc.get_freeze_count() == 0

    # Verify a caller's pre-existing gc.freeze() survives frozen_startup_gc() intact.
    gc.freeze()
    try:
        pre_count = gc.get_freeze_count()
        assert pre_count > 0
        with frozen_startup_gc() as nested:
            assert nested['preserved_existing_freeze'] is True
            assert nested['frozen_count'] == pre_count
        assert gc.get_freeze_count() == pre_count
    finally:
        gc.unfreeze()
    assert gc.get_freeze_count() == 0

    # Verify warmup_two_car_runtime executes requested steps and stops on terminal_reason.
    calls = {'reset': 0, 'step': 0}

    class DummyWarmEnv:
        def __init__(self):
            self.frame = {'terminal_reason': None}

        def reset(self):
            calls['reset'] += 1
            return self.frame

        def step(self):
            calls['step'] += 1
            if calls['step'] >= 3:
                self.frame = {'terminal_reason': 'done'}
            return {}, self.frame

    warm = warmup_two_car_runtime(DummyWarmEnv, steps=10, freeze_survivors=False)
    assert calls == {'reset': 1, 'step': 3}
    assert warm['warmup_steps'] == 3
    assert warm['warmup_ms'] >= 0.0
    assert warm['gc_ms'] >= 0.0
    assert warm['gc_frozen'] is False


def test_tracker_static_projection_reuse_and_crossing_guard():
    """Verify FrenetTracker emits static_projection_matches and reuse skips to_frenet."""
    import math
    from f1tenth_benchmarks.research.core.geometry.tracker import FrenetTracker, TrackingOptions
    from f1tenth_benchmarks.research.overtaking.reference_path import _matching_static_frenet
    from f1tenth_benchmarks.research.overtaking.track_data import TrackData

    track = TrackData('maps/frenet/my_map/geometry', 'maps/my_map.yaml')
    geom = track.geometry
    tracker = FrenetTracker(geom, TrackingOptions(max_speed_mps=3.0))

    ref0 = geom.reference(0.5)
    pose0 = [float(ref0['xy'][0]), float(ref0['xy'][1]), float(ref0['psi'])]
    f0 = tracker.update(pose0[:2], pose0[2], timestamp=0.0, geometry_id=geom.geometry_id)
    assert f0['valid'] is True
    assert f0['selection_mode'] == 'global_initialization'
    assert f0['static_projection_matches'] is True
    assert _matching_static_frenet(geom, f0, pose0) is f0

    ref1 = geom.reference(0.6)
    pose1 = [float(ref1['xy'][0]), float(ref1['xy'][1]), float(ref1['psi'])]
    f1 = tracker.update(pose1[:2], pose1[2], timestamp=0.1, geometry_id=geom.geometry_id)
    assert f1['valid'] is True
    assert f1['selection_mode'] == 'continuity'
    assert f1['static_projection_matches'] is True
    assert _matching_static_frenet(geom, f1, pose1) is f1

    # Wrapped yaw equivalent (+2*pi) must still match; heading shift must NOT.
    assert _matching_static_frenet(geom, f1, [pose1[0], pose1[1], pose1[2] + 2.0 * math.pi]) is f1
    assert _matching_static_frenet(geom, f1, [pose1[0], pose1[1], pose1[2] + 1e-4]) is None

    # Continuity projection at a statically ambiguous crossing point must NOT be reused.
    crossing_frenet = dict(f1, static_projection_matches=False)
    assert _matching_static_frenet(geom, crossing_frenet, pose1) is None

    # Pose mismatch must NOT be reused.
    assert _matching_static_frenet(geom, f1, [pose1[0] + 1e-4, pose1[1], pose1[2]]) is None


def test_runner_defaults_nonzero_warmup_steps_and_validates(monkeypatch, tmp_path, capsys):
    """Verify CLI defaults to nonzero warmup_steps so JIT compiles before frozen_startup_gc."""
    import sys
    import pytest
    from f1tenth_benchmarks.research import run_two_car_candidates as runner

    with pytest.raises(ValueError, match='warmup_steps'):
        runner.run(tmp_path / 'bad', map_name='new', warmup_steps=-1)

    monkeypatch.setattr(sys, 'argv', ['runner', '--output', 'unused', '--warmup-steps', '-1'])
    with pytest.raises(SystemExit) as err:
        runner.main()
    assert err.value.code == 2
    capsys.readouterr()

    captured = {}
    monkeypatch.setattr(runner, 'run', lambda **kw: captured.update(kw) or {})
    monkeypatch.setattr(sys, 'argv', ['runner', '--output', 'unused', '--map', 'new'])
    runner.main()
    capsys.readouterr()
    assert captured['warmup_steps'] == 3


def test_mm_bspline_repair_warms_numba_outside_budget(monkeypatch):
    """Verify _warmup_numba_kernels runs idempotently and fallback stays safe if partially disabled."""
    from scipy.interpolate import BSpline
    from f1tenth_benchmarks.research.overtaking import mm_bspline_repair as repair
    from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain

    repair._warmup_numba_kernels()
    if repair._njit is not None:
        assert repair._NUMBA_WARMED_UP is True

    # Verify RequestValidator.check does not crash with UnboundLocalError if only one kernel is disabled.
    edges = np.linspace(0.0, 10.0, 101)
    sites = (edges[:-1] + edges[1:]) * 0.5
    domain = MillimetreDomain(
        dict(sites=sites, kappa=np.zeros_like(sites), lower=np.full_like(sites, -0.5), upper=np.full_like(sites, 0.5)),
        dict(step_m=0.1, length_m=10.0),
    )
    # Dynamically attaching 'edges' later must work via segment_grid refresh.
    domain.arrays['edges'] = edges
    validator = repair.RequestValidator(domain, dict(s=0.5, d=0.0, d_prime=0.0), 3.0, 1.0, 1.5, lambda: None)
    basis = repair._basis(3.0, 8)
    spline = BSpline(basis.t, np.zeros(8), basis.k)
    monkeypatch.setattr(repair, '_eval_ppoly_012_numba', None)
    checked = validator.check(spline, 0.0, lambda: None)
    assert checked['valid'] is True


def test_numba_rollout_guards_invalid_steer_buffer():
    """Verify _can_use_numba_rollout falls back when steer_buffer exceeds steer_buffer_size."""
    from types import SimpleNamespace as NS
    from f1tenth_benchmarks.research.collision.discs import OccupancyMap, ThreeDiscBody
    from f1tenth_benchmarks.research.overtaking.two_car_decision import OvertakingSelector
    from f1tenth_benchmarks.research.run_recorded_candidate_pp import OpenCandidatePP

    sel = object.__new__(OvertakingSelector)
    sel.body = ThreeDiscBody(0.51, 0.27)
    sel.steer_ticks = 1
    sel.controller = NS(speed_linked_pp=None, config=NS(pp_lookahead_m=0.3))
    occ = OccupancyMap(np.zeros((10, 10), dtype=bool), 0.1, [0.0, 0.0, 0.0])
    pp = OpenCandidatePP(np.array([[0.0, 0.0], [0.5, 0.0], [1.0, 0.0]]), 1.0, 0.3, 0.33, 0.4)
    car = NS(params={}, steer_buffer_size=2, steer_buffer=np.zeros(3), integration_substeps=1)
    sel.sim = NS(map=occ, cars=[car])
    assert sel._can_use_numba_rollout(pp) is False
    car.steer_buffer = np.zeros(2)
    assert sel._can_use_numba_rollout(pp) is True
    car.steer_buffer_size = 0
    assert sel._can_use_numba_rollout(pp) is False

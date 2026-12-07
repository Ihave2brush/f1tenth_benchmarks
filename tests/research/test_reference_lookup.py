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

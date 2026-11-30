"""Exact ray/candidate/tracker parity and cache ownership, including failure gates."""
from copy import deepcopy
import json
import math
from pathlib import Path
import numpy as np
import pytest

from test_robust_adaptive_paths import make_straight
from test_frenet_tracking import circle
from test_offline_rollout_frenet_v1 import data,Ambiguous
from test_realtime_cost_core_v1 import ready
from f1tenth_benchmarks.research.core.geometry.map_raster import MapRaster
from f1tenth_benchmarks.research.core.geometry.extraction import ray_boundary
from f1tenth_benchmarks.research.overtaking.offline_rollout_frenet_v1 import project_pose_series
from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import (
    RuntimeCostContext,prepare_projection_bundle,evaluate_runtime_cost_core,tree)
from f1tenth_benchmarks.research.overtaking.exact_projection_accelerator_v1 import (
    ExactGeometryView,exact_compiled_ray,prepare_exact_projection)
from runtime_cost_test_support_v1 import POLICY,PROJECTION


@pytest.mark.parametrize('theta',[0.,.37,-.8])
def test_exact_rays_random_and_grid_corners(theta):
    rng=np.random.default_rng(42);gray=np.full((25,30),255,np.uint8)
    gray[0,:]=gray[-1,:]=gray[:,0]=gray[:,-1]=0
    gray[5:8,10:14]=128;gray[14:18,18:22]=0
    raster=MapRaster(gray,dict(resolution=.1,origin=[-.7,.2,theta],negate=0,free_thresh=.2,occupied_thresh=.65))
    corridor=raster.occupancy==0;corridor[20,12]=False
    for i in range(180):
        local=rng.uniform([.1,.1],[2.9,2.4]) if i>8 else np.array([1.5,1.5])
        point=raster.local_to_map(local)
        direction=(np.array([1.,1.]) if i%9==0 else np.array([0.,1.]) if i%9==1 else rng.normal(size=2)) @ raster.rotation.T
        a=ray_boundary(raster,point,direction,corridor);b=exact_compiled_ray(raster,point,direction,corridor)
        assert a[2:]==b[2:]
        if a[0] is None:assert b[0] is None and b[1] is None
        else:
            np.testing.assert_allclose(a[0],b[0],rtol=0,atol=1e-12)
            assert b[1]==pytest.approx(a[1],abs=1e-12)


@pytest.mark.parametrize('compiled',[False,True])
def test_straight_stateless_exact_parity(compiled):
    g=make_straight();v=ExactGeometryView(g,revision='r1',compiled_grid=compiled)
    for point in [[1.1,3.],[1.5,3.2],[3.,2.5],[0.,0.],[20.,3.]]:
        assert tree(v.to_frenet(point,.01))==tree(g.to_frenet(point,.01))
        assert tree(v.projection_candidates(point,.01))==tree(g.projection_candidates(point,.01))


@pytest.mark.parametrize('positions',[[.2,.25,.3],[.1,.05,0.,-.05],[-.1,-.05,0.,.05]])
def test_seam_reverse_and_private_tracker(circle,positions):
    positions=[circle.curve.L+x for x in positions];samples,state=data(circle,positions)
    v=ExactGeometryView(circle,revision='circle');kwargs=dict(geometry_id=circle.geometry_id,frame_id='map',tracking_options=PROJECTION)
    a=project_pose_series(samples,state,circle,**kwargs);b=project_pose_series(samples,state,v,**kwargs)
    assert a==b and a['projection_valid']
    # Repeating does not reuse tracker state; it only reuses stateless geometry.
    assert b==project_pose_series(samples,state,v,**kwargs)


@pytest.mark.parametrize('field',['s_wrapped','s_unwrapped','geometry_id','frame_id'])
def test_missing_anchor_or_context_preserves_rejection(field):
    g=make_straight();samples,source=data(g,[1.,1.05,1.1]);source['frenet'].pop(field)
    v=ExactGeometryView(g,revision='r1');kw=dict(geometry_id=g.geometry_id,frame_id='map',tracking_options=PROJECTION)
    with pytest.raises(ValueError) as a:project_pose_series(samples,source,g,**kw)
    with pytest.raises(ValueError) as b:project_pose_series(samples,source,v,**kw)
    assert str(a.value)==str(b.value)


@pytest.mark.parametrize('change',['heading','jump','time','gap','nan','anchor'])
def test_rejected_history_not_recovered(change):
    g=make_straight();samples,source=data(g,[1.,1.05,1.1])
    if change=='heading':samples[1]['pose'][2]+=2
    elif change=='jump':samples[1]['pose'][0]+=3
    elif change=='time':samples[1]['t_s']=0
    elif change=='gap':samples[1]['t_s']=1
    elif change=='nan':samples[1]['pose'][0]=float('nan')
    else:source['frenet']['s_unwrapped']+=1;source['frenet']['s_wrapped']+=1
    v=ExactGeometryView(g,revision='r');kw=dict(geometry_id=g.geometry_id,frame_id='map',tracking_options=PROJECTION)
    a=project_pose_series(samples,source,g,**kw);b=project_pose_series(samples,source,v,**kw)
    assert a==b and not b['projection_valid']


def test_multiple_groups_speeds_partial_reference_no_mutation():
    r,c,l,_=ready();before=deepcopy(r)
    p=deepcopy(r['options'][0]);p.update(evaluation_id='e1',target_speed_mps=.9,prediction_group_id='g1',evaluation_complete=False,last_integrated_t_s=.05)
    p['samples']=p['samples'][:2];r['options'].append(p)
    group=deepcopy(r['lead_predictions'][0]);group['prediction_group_id']='g1';r['lead_predictions'].append(group)
    r['plan_snapshot']['paths'][0]['path_type']='reference_centerline'
    for o in r['options']:o.update(source_path_type='reference_centerline',reference_only=True)
    saved=deepcopy(r);v=ExactGeometryView(c.geometry,revision='r')
    a=prepare_projection_bundle(r,c);b=prepare_exact_projection(r,c,view=v,geometry_revision='r')
    assert tree(a.entries)==tree(b.entries) and r==saved
    old=evaluate_runtime_cost_core(r,c,length_cache=l,projection_bundle=a)
    new=evaluate_runtime_cost_core(r,c,length_cache=l,projection_bundle=b)
    assert old['options']==new['options'];assert all(o['status']=='reference_only' for o in new['options'])
    assert new['options'][1]['progress_m_s'] is None


def test_bounded_cache_readonly_and_revision():
    g=make_straight();before=deepcopy(g.raster.occupancy);v=ExactGeometryView(g,revision='r1',capacity=2)
    for x in [1.1,1.2,1.3,1.4]:v.to_frenet([x,3.],0)
    assert all(n<=2 for n in v.cache_stats()['entries'].values())
    assert v.cache_stats()['counts']['static_eviction']>0
    with pytest.raises(TypeError):v.reference(1.)['xy'][0]=9
    assert np.array_equal(before,g.raster.occupancy)
    r,c,l,p=ready();vv=ExactGeometryView(c.geometry,revision='r1')
    with pytest.raises(ValueError,match='revision'):prepare_exact_projection(r,c,view=vv,geometry_revision='r2')


def test_geometry_replacement_fails_closed():
    r,c,l,p=ready();v=ExactGeometryView(c.geometry,revision='r')
    c.geometry.geometry_id='changed'
    with pytest.raises(ValueError,match='revision'):prepare_exact_projection(r,c,view=v,geometry_revision='r')


def test_source_s_change_cannot_reuse_accepted_tracker():
    r,c,l,p=ready();v=ExactGeometryView(c.geometry,revision='r')
    a=prepare_exact_projection(r,c,view=v,geometry_revision='r');r['source']['ego_state']['frenet']['s_unwrapped']+=1
    b=prepare_exact_projection(r,c,view=v,geometry_revision='r')
    assert a.key!=b.key and b.entries['e0']['reason']


def test_no_native_calls_io_or_cost_formula_change(monkeypatch):
    r,c,l,p=ready();v=ExactGeometryView(c.geometry,revision='r')
    from f1tenth_benchmarks.research.overtaking.two_car_decision import OvertakingSelector
    def fail(*args,**kwargs):raise AssertionError('native operation invoked')
    monkeypatch.setattr(OvertakingSelector,'__call__',fail);monkeypatch.setattr(OvertakingSelector,'_rollout',fail)
    # JIT initialization may read its compiled cache, so warm it before IO guard.
    prepare_exact_projection(r,c,view=v,geometry_revision='r');v.clear()
    monkeypatch.setattr('builtins.open',fail)
    b=prepare_exact_projection(r,c,view=v,geometry_revision='r')
    assert b.entries['e0']['reason'] is None


def test_ambiguous_projection_is_not_resolved_by_cache():
    # Two competitive parallel sections, both genuinely in a single corridor.
    from scipy.interpolate import splprep
    from f1tenth_benchmarks.research.core.geometry.extraction import ReferenceCurve
    from f1tenth_benchmarks.research.core.geometry.frenet import TrackGeometry
    raster=MapRaster(np.full((80,80),255,np.uint8),dict(resolution=.1,origin=[0,0,0],negate=0,free_thresh=.2,occupied_thresh=.65))
    # Open U with a competitive midpoint; no forced mock acceptance.
    xy=np.array([[1,2],[3,2],[5,2],[6,3],[5,4],[3,4],[1,4]])
    tck,_=splprep(xy.T,s=0,k=3);g=TrackGeometry(ReferenceCurve(tck,closed=False),raster,'u',[1,2])
    v=ExactGeometryView(g,revision='u');a=g.to_frenet([3,3],0);b=v.to_frenet([3,3],0)
    assert tree(a)==tree(b) and a['reason']=='ambiguous_projection'


def test_cached_geometry_does_not_fix_unwrapped_lap_anchor(circle):
    samples,state=data(circle,[.2,.25,.3]);v=ExactGeometryView(circle,revision='circle')
    kw=dict(geometry_id=circle.geometry_id,frame_id='map',tracking_options=PROJECTION)
    first=project_pose_series(samples,state,v,**kw)
    state['frenet']['s_unwrapped']+=3*circle.curve.L
    a=project_pose_series(samples,state,circle,**kw);b=project_pose_series(samples,state,v,**kw)
    assert a==b and b['projection_valid']
    assert b['samples'][0]['s_unwrapped']-first['samples'][0]['s_unwrapped']==pytest.approx(3*circle.curve.L)


def test_explicit_noninteger_origin_shift_preserved():
    g=make_straight();samples,state=data(g,[1.,1.05,1.1]);fr=state['frenet']
    fr.update(origin_shift=.25,native_s_unwrapped=1.,s_unwrapped=1.25)
    v=ExactGeometryView(g,revision='r');kw=dict(geometry_id=g.geometry_id,frame_id='map',tracking_options=PROJECTION)
    a=project_pose_series(samples,state,g,**kw);b=project_pose_series(samples,state,v,**kw)
    assert a==b and b['samples'][0]['s_unwrapped']==pytest.approx(1.25)


def test_prediction_groups_have_independent_time_grids():
    r,c,l,p=ready();other=deepcopy(r['options'][0]);other.update(evaluation_id='e1',prediction_group_id='g1',
        target_speed_mps=.9,requested_horizon_s=.08,last_integrated_t_s=.08,requested_sample_times_s=[0.,.04,.08])
    for s,t in zip(other['samples'],[0.,.04,.08]):s['t_s']=t
    group=deepcopy(r['lead_predictions'][0]);group.update(prediction_group_id='g1',requested_sample_times_s=[0.,.04,.08])
    r['options'].append(other);r['lead_predictions'].append(group)
    v=ExactGeometryView(c.geometry,revision='r');a=prepare_projection_bundle(r,c)
    b=prepare_exact_projection(r,c,view=v,geometry_revision='r')
    assert tree(a.entries)==tree(b.entries)
    assert [s['t_s'] for s in b.entries['e1']['ego']['samples']]==[0.,.04,.08]
    assert b.entries['e0']['ego']['samples'][1]['t_s']==.05


@pytest.mark.parametrize('capacity',[0,-1,True,1.5,None])
def test_invalid_cache_capacity_rejected(capacity):
    with pytest.raises(ValueError,match='capacity'):ExactGeometryView(make_straight(),revision='r',capacity=capacity)


@pytest.mark.parametrize('revision',['',None,1])
def test_explicit_revision_required(revision):
    with pytest.raises(ValueError,match='revision'):ExactGeometryView(make_straight(),revision=revision)


def test_cache_geometry_arrays_do_not_mutate_source():
    g=make_straight();saved=deepcopy((g.coefficients,g.raster.occupancy,g.curve.u_nodes))
    view=ExactGeometryView(g,revision='owned')
    with pytest.raises(ValueError):view.coefficients[0,0,0]=99
    for a,b in zip(saved,(g.coefficients,g.raster.occupancy,g.curve.u_nodes)):assert np.array_equal(a,b)


def test_new_geometry_object_requires_new_view():
    r,c,l,p=ready();view=ExactGeometryView(c.geometry,revision='r')
    c.geometry.curve=deepcopy(c.geometry.curve)
    with pytest.raises(ValueError,match='revision'):prepare_exact_projection(r,c,view=view,geometry_revision='r')

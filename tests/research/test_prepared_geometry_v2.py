"""Portable archive/core checks: no Git, external archive, worker or controller."""
from copy import deepcopy
import json
import shutil

import numpy as np
import pytest

from test_robust_adaptive_paths import make_straight
from test_frenet_tracking import circle
from test_offline_rollout_frenet_v1 import data
from runtime_cost_test_support_v1 import case, POLICY, PROJECTION
from f1tenth_benchmarks.research.overtaking import prepared_geometry_v2 as m
from f1tenth_benchmarks.research.overtaking.offline_rollout_frenet_v1 import project_pose_series
from f1tenth_benchmarks.research.overtaking.realtime_cost_core_v1 import prepare_projection_bundle, evaluate_runtime_cost_core, tree
from f1tenth_benchmarks.research.overtaking.realtime_cost_inputs_v1 import RuntimeCostContext


@pytest.fixture
def archive(tmp_path):
    g = make_straight()
    folder = tmp_path/'archive'
    info = m.save_synthetic_geometry(g, folder, map_id='synthetic', source_pin='a'*64)
    return folder, info, g


def kwargs(info):
    return dict(expected_archive_pin=info['archive_pin'], expected_geometry_id=info['geometry_id'],
                expected_source_pin=info['source_pin'], expected_map_id=info['map_id'],
                expected_code_pin=info['code_pin'], allow_synthetic=True)


def load(archive):
    p, i, _ = archive
    return m.load_prepared_geometry(p, **kwargs(i))[0]


def repin(folder, info, mutate):
    manifest = json.loads((folder/'manifest.json').read_text())
    mutate(manifest)
    (folder/'manifest.json').write_text(json.dumps(manifest))
    info['archive_pin'] = m.sha(folder/'manifest.json')


def test_roundtrip_native_backend(archive):
    g = load(archive); old = archive[2]
    assert type(g.curve) is type(old.curve)
    for s in np.linspace(0, old.curve.L, 15):
        assert g.reference(s) == old.reference(s)
        assert g.boundaries(s) == old.boundaries(s)
        ref = old.reference(s)
        assert g.to_frenet(ref['xy'], ref['psi']) == old.to_frenet(ref['xy'], ref['psi'])
    assert not g.planning_allowed
    with pytest.raises(ValueError):
        g.coefficients.flags.writeable = True


@pytest.mark.parametrize('field', ['archive', 'geometry', 'source', 'map', 'code'])
def test_wrong_expected_pin(archive, field):
    p, i, _ = archive; k = kwargs(i)
    k[{'archive':'expected_archive_pin','geometry':'expected_geometry_id','source':'expected_source_pin',
       'map':'expected_map_id','code':'expected_code_pin'}[field]] = 'b'*64
    with pytest.raises(ValueError): m.load_prepared_geometry(p, **k)


def test_synthetic_requires_opt_in(archive):
    p, i, _ = archive; k = kwargs(i); k['allow_synthetic'] = False
    with pytest.raises(ValueError, match='classification'): m.load_prepared_geometry(p, **k)


def test_exclusive_creation(archive):
    p, i, g = archive
    with pytest.raises(FileExistsError): m.save_synthetic_geometry(g, p, map_id='s', source_pin='a'*64)


def test_corrupt_and_missing(archive):
    p, i, _ = archive
    with (p/'arrays.npz').open('ab') as f: f.write(b'corrupt')
    with pytest.raises(ValueError, match='arrays_mismatch'): m.load_prepared_geometry(p, **kwargs(i))
    (p/'manifest.json').unlink()
    with pytest.raises(FileNotFoundError): m.load_prepared_geometry(p, **kwargs(i))


@pytest.mark.parametrize('field,value', [
    ('contract_revision', 0), ('numeric_backend', 'approximate'), ('code_scope', {}),
    ('libraries', {}), ('frame_id', 'odom'), ('planning_allowed', True),
    ('classification', 'native_track_data_audit')])
def test_manifest_faults_even_after_repin(archive, field, value):
    p, i, _ = archive; repin(p, i, lambda x: x.update({field:value}))
    with pytest.raises(ValueError): m.load_prepared_geometry(p, **kwargs(i))


@pytest.mark.parametrize('key,change', [
    ('widths', lambda a: a*0), ('coefficients', lambda a: a+.01),
    ('lower', lambda a: a+1), ('corridor', lambda a: ~a),
    ('origin', lambda a: a+1), ('rotation', lambda a: a*0),
    ('s_nodes', lambda a: a+1), ('knots', lambda a: a[::-1]),
    ('occupancy', lambda a: np.full_like(a, 7)),
    ('spline_coefficients', lambda a: a[:, :-1]),
    ('u_nodes', lambda a: np.full_like(a, np.nan)),
    ('gray', lambda a: a.astype(float))])
def test_arrays_revalidated_independently_of_self_reported_spec(archive, key, change):
    p, i, _ = archive
    with np.load(p/'arrays.npz', allow_pickle=False) as f: a = {k: f[k] for k in f.files}
    a[key] = change(a[key]); np.savez(p/'arrays.npz', **a)
    def mutate(x):
        x['arrays_sha256'] = m.sha(p/'arrays.npz')
        x['array_spec'] = {k:dict(shape=list(v.shape), dtype=str(v.dtype)) for k,v in a.items()}
    repin(p, i, mutate)
    with pytest.raises(ValueError): m.load_prepared_geometry(p, **kwargs(i))


@pytest.mark.parametrize('reverse', [False, True])
def test_seam_and_reverse(circle, tmp_path, reverse):
    info=m.save_synthetic_geometry(circle,tmp_path/'circle',map_id='circle',source_pin='c'*64)
    g=m.load_prepared_geometry(tmp_path/'circle',**kwargs(info))[0]
    offsets=[-.1,-.05,0,.05] if not reverse else [.1,.05,0,-.05]
    samples,source=data(circle,[circle.curve.L+x for x in offsets])
    kw=dict(geometry_id=circle.geometry_id,frame_id='map',tracking_options=PROJECTION)
    assert project_pose_series(samples,source,g,**kw)==project_pose_series(samples,source,circle,**kw)


@pytest.mark.parametrize('change', ['none','anchor','jump','heading','frame','geometry','partial','unsafe','reference','unknown'])
def test_full_cost_and_states(archive, change):
    g=load(archive); r,c=case(archive[2])
    if change=='anchor': r['source']['ego_state']['frenet']['s_unwrapped']+=1
    elif change=='jump': r['options'][0]['samples'][1]['ego_pose'][0]+=3
    elif change=='heading': r['options'][0]['samples'][1]['ego_pose'][2]+=2
    elif change=='frame': r['metadata']['frame_id']='odom'
    elif change=='geometry': r['metadata']['geometry_id']='other'
    elif change=='partial': r['options'][0]['evaluation_complete']=False
    elif change=='unsafe': r['options'][0]['native_safe']=False
    elif change=='unknown': r['options'][0]['native_safe']=None
    elif change=='reference':
        r['options'][0].update(source_path_type='reference_centerline',reference_only=True)
        r['plan_snapshot']['paths'][0]['path_type']='reference_centerline'
    before=deepcopy(r); prepared=RuntimeCostContext(g,risk_policy=POLICY,tracking_options=PROJECTION)
    a=prepare_projection_bundle(r,c); b=prepare_projection_bundle(r,prepared)
    assert tree(a.entries)==tree(b.entries)
    left=evaluate_runtime_cost_core(r,c,projection_bundle=a)
    right=evaluate_runtime_cost_core(r,prepared,projection_bundle=b)
    for result in (left,right):
        del result['preparation_s']; del result['calculation_s']
    assert left==right
    assert r==before


def test_scope_includes_native_helpers():
    scope=m.code_scope()
    for name in ('frenet','extraction','tracker','map_raster','domain'):
        assert any(k.endswith('/'+name+'.py') for k in scope)
    assert all(not k.startswith('/') for k in scope)


@pytest.fixture(scope='module')
def native_archive(tmp_path_factory):
    from pathlib import Path
    base=Path(__file__).resolve().parents[2]
    out=tmp_path_factory.mktemp('native-prepared')
    source=base/'maps/frenet/new/geometry'; yaml=base/'maps/new.yaml'
    info,track=m.prepare_geometry(source,yaml,out/'archive',expected_source_manifest_sha256=m.sha(source/'manifest.json'))
    return out/'archive',info,source,yaml,track


def test_native_audit_and_source_identity(native_archive):
    folder,info,source,yaml,track=native_archive
    k=kwargs(info);k.pop('allow_synthetic'); k.update(source_directory=source,map_yaml=yaml)
    g,result=m.load_prepared_geometry(folder,**k)
    assert result['historical_authentication_verified'] is False
    for s in np.linspace(0,g.curve.L,9):
        assert g.reference(float(s))==track.geometry.reference(float(s))
        assert g.boundaries(float(s))==track.geometry.boundaries(float(s))


@pytest.mark.parametrize('change',['manifest','artifact','map_image','map_yaml','curve_repin','map_name','missing_source'])
def test_native_source_faults(native_archive,tmp_path,change):
    folder,info,source,yaml,track=native_archive
    source_copy=tmp_path/'geometry';shutil.copytree(source,source_copy)
    local_yaml=tmp_path/yaml.name;shutil.copyfile(yaml,local_yaml)
    import yaml as yaml_module
    image=yaml.parent/yaml_module.safe_load(yaml.read_text())['image']
    local_image=tmp_path/image.name;shutil.copyfile(image,local_image)
    k=kwargs(info);k.pop('allow_synthetic');k.update(source_directory=source_copy,map_yaml=local_yaml)
    if change=='manifest': (source_copy/'manifest.json').write_text('{}')
    elif change=='artifact':
        with (source_copy/'boundaries.csv').open('a') as f:f.write('\n')
    elif change=='map_image':
        with local_image.open('ab') as f:f.write(b'changed')
    elif change=='map_yaml':
        with local_yaml.open('a') as f:f.write('\n# changed')
    elif change=='map_name':
        k['map_yaml']=tmp_path/'esp.yaml';shutil.copyfile(local_yaml,k['map_yaml'])
    elif change=='missing_source': k['source_directory']=None
    else:
        # A re-pinned archive cannot attach different spline geometry to the same source inventory.
        target=tmp_path/'badarchive';shutil.copytree(folder,target);folder=target;info=deepcopy(info)
        with np.load(target/'arrays.npz',allow_pickle=False) as f:a={name:f[name]for name in f.files}
        a['spline_coefficients'][0,0]+=.1;np.savez(target/'arrays.npz',**a)
        repin(target,info,lambda x:x.update(arrays_sha256=m.sha(target/'arrays.npz')))
        k['expected_archive_pin']=info['archive_pin']
    with pytest.raises((ValueError,KeyError,FileNotFoundError)):m.load_prepared_geometry(folder,**k)


def test_multi_groups_private_trackers(archive):
    g=load(archive);record,context=case(archive[2]);second=deepcopy(record['options'][0])
    second.update(evaluation_id='e1',prediction_group_id='g1',target_speed_mps=.9,
                  requested_sample_times_s=[0.,.04,.08],requested_horizon_s=.08,last_integrated_t_s=.04,evaluation_complete=False)
    second['samples']=second['samples'][:2]
    for s,t in zip(second['samples'],[0.,.04]):s['t_s']=t
    group=deepcopy(record['lead_predictions'][0]);group.update(prediction_group_id='g1',requested_sample_times_s=[0.,.04,.08])
    record['lead_predictions'].append(group);record['options'].append(second)
    prepared=RuntimeCostContext(g,risk_policy=POLICY,tracking_options=PROJECTION)
    assert tree(prepare_projection_bundle(record,context).entries)==tree(prepare_projection_bundle(record,prepared).entries)


def test_parallel_u_ambiguity_preserved(tmp_path):
    from scipy.interpolate import splprep
    from f1tenth_benchmarks.research.core.geometry.extraction import ReferenceCurve
    from f1tenth_benchmarks.research.core.geometry.frenet import TrackGeometry
    from f1tenth_benchmarks.research.core.geometry.map_raster import MapRaster
    xy=np.array([[1,2],[3,2],[5,2],[6,3],[5,4],[3,4],[1,4]])
    raster=MapRaster(np.full((80,80),255,np.uint8),dict(resolution=.1,origin=[0,0,0],negate=0,free_thresh=.2,occupied_thresh=.65))
    tck,_=splprep(xy.T,s=0,k=3);native=TrackGeometry(ReferenceCurve(tck,closed=False),raster,'u',[1,2])
    folder=tmp_path/'u';info=m.save_synthetic_geometry(native,folder,map_id='u',source_pin='a'*64)
    g=m.load_prepared_geometry(folder,**kwargs(info))[0]
    assert native.to_frenet([3,3],0)==g.to_frenet([3,3],0)
    assert g.to_frenet([3,3],0)['reason']=='ambiguous_projection'

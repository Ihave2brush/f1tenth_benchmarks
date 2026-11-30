"""Pinned fixed-map archive, reconstructed with the unchanged native backend.

Adapted from the Geometry/Worker V2 research serializer. Contract revision 1
intentionally excludes its compiled integral and candidate-search adapters.
All IO, hashes and structural revalidation happen during initialization only.
"""
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import scipy

from ..core.geometry.extraction import ReferenceCurve
from ..core.geometry.frenet import TrackGeometry
from ..core.geometry.map_raster import MapRaster, load_map
from .track_data import TrackData

SCHEMA = 'prepared_geometry_v2'
CONTRACT_REVISION = 1
BACKEND = 'native_reference_curve_gauss16_brentq'
FLAGS = dict(inspection_only=True, planning_allowed=False,
             formal_comparison_qualified=False, historical_authentication_verified=False)
ARRAYS = ('starts', 'widths', 'coefficients', 'lower', 'upper', '_seed_xy', 'corridor')
EXTRA = ('knots', 'spline_coefficients', 'u_nodes', 's_nodes', 'occupancy', 'gray', 'origin', 'rotation')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _json(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def code_scope():
    """File-level finite helper scope; works in a source archive without Git."""
    root = Path(__file__).resolve().parents[2]
    paths = sorted((root/'research/core/geometry').glob('*.py'))
    paths += [Path(__file__).resolve(), Path(__file__).with_name('track_data.py')]
    return {str(p.relative_to(root)): sha(p) for p in paths}


def code_pin():
    return hashlib.sha256(_json(code_scope()).encode()).hexdigest()


def _pin(value):
    return isinstance(value, str) and len(value) == 64 and all(c in '0123456789abcdef' for c in value)


def _relative(root, name):
    p = Path(name)
    if p.is_absolute() or '..' in p.parts or not p.parts:
        raise ValueError('invalid_source_member')
    q = (root/p).resolve()
    if root.resolve() not in q.parents:
        raise ValueError('source_member_outside_root')
    return q


def source_inventory(source_directory, map_yaml):
    """Recheck artifacts and map bytes; no CSV/boundary audit is repeated."""
    root = Path(source_directory)
    manifest = json.loads((root/'manifest.json').read_text())
    raster = load_map(map_yaml)
    files = manifest['file_hashes']
    if not isinstance(files, dict) or not files:
        raise ValueError('missing_source_file_hashes')
    actual = {name: sha(_relative(root, name)) for name in files}
    if actual != files or any(not _pin(v) for v in actual.values()):
        raise ValueError('source_artifact_hash_mismatch')
    for key in ('yaml', 'image'):
        if raster.source_hashes[key] != manifest['source_hashes'][key]:
            raise ValueError('source_map_hash_mismatch')
    if manifest['map_id'] != Path(map_yaml).stem or manifest['frame_id'] != 'map':
        raise ValueError('source_map_identity_mismatch')
    return dict(manifest_sha256=sha(root/'manifest.json'), artifacts=actual,
                map_hashes=raster.source_hashes), raster, manifest


def _arrays(g):
    result = {k: np.asarray(getattr(g, k)) for k in ARRAYS}
    result.update(knots=np.asarray(g.curve.tck[0]), spline_coefficients=np.asarray(g.curve.tck[1]),
                  u_nodes=g.curve.u_nodes, s_nodes=g.curve.s_nodes)
    result.update({k: np.asarray(getattr(g.raster, k)) for k in ('occupancy', 'gray', 'origin', 'rotation')})
    return result


def _write(g, output, *, map_id, source_pin, classification, inventory):
    if not _pin(source_pin) or not isinstance(map_id, str) or not map_id:
        raise ValueError('explicit_source_and_map_required')
    if g.curve.tck[2] != 3:
        raise ValueError('cubic_geometry_required')
    arrays = _arrays(g)
    if any(not np.isfinite(a).all() for a in arrays.values()):
        raise ValueError('nonfinite_geometry')
    m = dict(schema=SCHEMA, version=2, contract_revision=CONTRACT_REVISION,
             numeric_backend=BACKEND, geometry_id=g.geometry_id, map_id=map_id, frame_id='map',
             source_manifest_sha256=source_pin, classification=classification,
             source_inventory=inventory, code_scope=code_scope(), code_pin=code_pin(),
             libraries=dict(numpy=np.__version__, scipy=scipy.__version__),
             curve=dict(degree=3, closed=g.curve.closed, start_u=g.curve.start_u,
                        start_s=g.curve.start_s, L=g.curve.L),
             raster=dict(config=g.raster.config),
             array_spec={k: dict(shape=list(v.shape), dtype=str(v.dtype)) for k, v in arrays.items()},
             verification_scope='fixed_geometry_content_only_not_model_or_history', **FLAGS)
    _json(m)
    out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    np.savez(out/'arrays.npz', **arrays)
    m['arrays_sha256'] = sha(out/'arrays.npz')
    with (out/'manifest.json').open('x') as f:
        f.write(_json(m))
    return dict(path=str(out), archive_pin=sha(out/'manifest.json'), source_pin=source_pin,
                geometry_id=g.geometry_id, map_id=map_id, code_pin=m['code_pin'], **FLAGS)


def save_synthetic_geometry(geometry, output, *, map_id, source_pin):
    """Test-only snapshot. Loading requires explicit allow_synthetic=True."""
    return _write(geometry, output, map_id=map_id, source_pin=source_pin,
                  classification='synthetic', inventory=None)


def prepare_geometry(source_directory, map_yaml, output, *, expected_source_manifest_sha256):
    """Full native audit once, then exclusive creation of a portable archive."""
    started = perf_counter()
    before, _, m = source_inventory(source_directory, map_yaml)
    if before['manifest_sha256'] != expected_source_manifest_sha256:
        raise ValueError('source_manifest_mismatch')
    track = TrackData(source_directory, map_yaml)
    after, _, _ = source_inventory(source_directory, map_yaml)
    if before != after:
        raise ValueError('source_changed_during_preparation')
    info = _write(track.geometry, output, map_id=m['map_id'], source_pin=expected_source_manifest_sha256,
                  classification='native_track_data_audit', inventory=before)
    info['preparation_s'] = perf_counter()-started
    return info, track


def _readonly(a):
    # Immutable bytes backing prevents callers resetting the writable flag.
    return np.frombuffer(a.tobytes(), dtype=a.dtype).reshape(a.shape)


def load_prepared_geometry(directory, *, expected_archive_pin, expected_geometry_id,
                           expected_source_pin, expected_map_id, expected_code_pin,
                           source_directory=None, map_yaml=None, allow_synthetic=False):
    """Startup revalidation; never falls back silently or grants model trust.

    Native curve/span/corridor construction is retained as an independent domain
    check. This archive skips the full repeated CSV/boundary audit, not native
    exact math. Source files remain required for native archives.
    """
    started = perf_counter()
    root = Path(directory)
    if not all(_pin(v) for v in (expected_archive_pin, expected_source_pin, expected_code_pin)):
        raise ValueError('independent_expected_pins_required')
    if sha(root/'manifest.json') != expected_archive_pin:
        raise ValueError('archive_manifest_mismatch')
    m = json.loads((root/'manifest.json').read_text())
    if (m.get('schema'), m.get('version'), m.get('contract_revision'), m.get('numeric_backend')) != (SCHEMA, 2, CONTRACT_REVISION, BACKEND):
        raise ValueError('archive_schema_mismatch_rebuild_required')
    if m.get('code_pin') != expected_code_pin or expected_code_pin != code_pin() or m.get('code_scope') != code_scope():
        raise ValueError('code_scope_mismatch_rebuild_required')
    if m.get('libraries') != dict(numpy=np.__version__, scipy=scipy.__version__):
        raise ValueError('numeric_library_mismatch_rebuild_required')
    if (m.get('geometry_id'), m.get('map_id'), m.get('frame_id'), m.get('source_manifest_sha256')) != (expected_geometry_id, expected_map_id, 'map', expected_source_pin):
        raise ValueError('geometry_map_revision_mismatch')
    if any(m.get(k) is not v for k, v in FLAGS.items()):
        raise ValueError('archive_permission_flags')
    if m.get('classification') == 'native_track_data_audit':
        if source_directory is None or map_yaml is None:
            raise ValueError('native_source_files_required')
        inventory, raster, source = source_inventory(source_directory, map_yaml)
        if inventory != m['source_inventory'] or inventory['manifest_sha256'] != expected_source_pin:
            raise ValueError('source_inventory_mismatch')
        if source['geometry_id'] != expected_geometry_id or source['map_id'] != expected_map_id:
            raise ValueError('source_identity_mismatch')
    elif m.get('classification') == 'synthetic' and allow_synthetic:
        raster = None
    else:
        raise ValueError('source_classification_not_accepted')
    if sha(root/'arrays.npz') != m.get('arrays_sha256'):
        raise ValueError('archive_arrays_mismatch')
    with np.load(root/'arrays.npz', allow_pickle=False) as f:
        if set(f.files) != set(ARRAYS+EXTRA):
            raise ValueError('archive_array_fields')
        a = {k: np.array(f[k], copy=True) for k in f.files}
    if set(m['array_spec']) != set(a):
        raise ValueError('archive_array_spec_fields')
    for k, v in a.items():
        if v.dtype.kind not in 'bfiu' or not np.isfinite(v).all() or m['array_spec'][k] != dict(shape=list(v.shape), dtype=str(v.dtype)):
            raise ValueError('archive_array_invalid:'+k)
    c = m['curve']
    if (c['degree'] != 3 or type(c['closed']) is not bool or not np.isfinite([c['start_u'], c['start_s'], c['L']]).all()
            or not 0 <= c['start_u'] < 1 or c['L'] <= 0
            or a['knots'].ndim != 1 or len(a['knots']) < 8 or np.any(np.diff(a['knots']) < 0)
            or a['spline_coefficients'].shape != (2, len(a['knots'])-4)
            or a['gray'].dtype != np.uint8 or a['occupancy'].dtype != np.int8 or a['corridor'].dtype != np.bool_):
        raise ValueError('archive_curve_or_raster_domain')
    if m['classification'] == 'native_track_data_audit':
        raw = json.loads((Path(source_directory)/'reference_curve.json').read_text())
        if (not np.array_equal(a['knots'], raw['knots'])
                or not np.array_equal(a['spline_coefficients'], raw['coefficients'])
                or c['degree'] != raw['degree'] or c['start_u'] != raw['start_u']
                or c['closed'] != raw.get('periodic', True)):
            raise ValueError('archive_source_curve_mismatch')
    curve = ReferenceCurve((a['knots'], a['spline_coefficients'], 3), start_u=c['start_u'], closed=c['closed'])
    if curve.L != c['L'] or curve.start_s != c['start_s']:
        raise ValueError('archive_arc_inconsistent')
    if raster is None:
        raster = MapRaster(a['gray'], m['raster']['config'])
    if raster.config != m['raster']['config']:
        raise ValueError('archive_raster_config_mismatch')
    anchor = source['anchor']['projected_xy'] if m['classification'] == 'native_track_data_audit' else curve.evaluate(curve.start_u)
    geometry = TrackGeometry(curve, raster, expected_geometry_id, anchor)
    native = _arrays(geometry)
    for k in a:
        if native[k].dtype != a[k].dtype or not np.array_equal(native[k], a[k]):
            raise ValueError('archive_static_inconsistent:'+k)
    # Persist the validated static data, preserving the native classes/methods.
    for k in ARRAYS:
        setattr(geometry, k, _readonly(a[k]))
    curve.u_nodes = _readonly(a['u_nodes']); curve.s_nodes = _readonly(a['s_nodes'])
    curve.tck = (_readonly(a['knots']), _readonly(a['spline_coefficients']), 3)
    for k in ('gray', 'occupancy', 'origin', 'rotation'):
        setattr(raster, k, _readonly(a[k]))
    return geometry, dict(load_s=perf_counter()-started, archive_pin=expected_archive_pin,
                          source_pin=expected_source_pin, map_id=expected_map_id,
                          geometry_id=expected_geometry_id, numeric_backend=BACKEND,
                          array_bytes=sum(v.nbytes for v in a.values()),
                          verification='fixed_content_against_explicit_pins_not_model_or_history', **FLAGS)

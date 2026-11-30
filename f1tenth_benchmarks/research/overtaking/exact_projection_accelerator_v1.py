"""Research-only exact geometry acceleration; original tracker and gates unchanged."""
from collections import Counter, OrderedDict
from copy import copy
import math
from types import MappingProxyType
from time import perf_counter

import numpy as np
from numba import njit

from ..core.geometry.frenet import TrackGeometry
from ..core.geometry.extraction import ray_boundary
from ..core.geometry.map_raster import FREE
from .realtime_cost_core_v1 import prepare_projection_bundle


@njit(cache=True, fastmath=False)
def _walk_grid(q, direction, occupancy, corridor):
    """Same incident-cell order, 1e-10 corner test and loop bound as ray_boundary."""
    height, width = occupancy.shape
    cx, cy = int(math.floor(q[0])), int(math.floor(q[1]))
    sx = 1 if direction[0] > 0 else -1 if direction[0] < 0 else 0
    sy = 1 if direction[1] > 0 else -1 if direction[1] < 0 else 0
    dx = 1/abs(direction[0]) if sx else math.inf
    dy = 1/abs(direction[1]) if sy else math.inf
    tx = (cx+(1 if sx > 0 else 0)-q[0])/direction[0] if sx else math.inf
    ty = (cy+(1 if sy > 0 else 0)-q[1])/direction[1] if sy else math.inf
    for _ in range(width+height+4):
        distance = min(tx, ty)
        ax, ay = abs(tx-distance) <= 1e-10, abs(ty-distance) <= 1e-10
        # x incident, y incident, following cell, as in the original method.
        for k in range(3):
            if k == 0:
                if not ax: continue
                col, row = cx+sx, cy
            elif k == 1:
                if not ay: continue
                col, row = cx, cy+sy
            else:
                col, row = cx+(sx if ax else 0), cy+(sy if ay else 0)
            if not (0 <= col < width and 0 <= row < height): return distance, 3
            v = height-1-row
            value = int(occupancy[v, col])
            if value != 0: return distance, 1 if value == 1 else 2
            if not corridor[v, col]: return distance, 4
        if ax: cx += sx; tx += dx
        if ay: cy += sy; ty += dy
    return 0., 5


def exact_compiled_ray(raster, point, direction, corridor):
    """Python coordinate transforms unchanged; only the integer grid loop is JIT."""
    q = raster.map_to_local(point)/raster.resolution
    world = np.asarray(direction, float)
    if world.shape != (2,) or not np.isfinite(world).all() or np.linalg.norm(world) == 0:
        raise ValueError('invalid ray direction')
    world = world/np.linalg.norm(world)
    direction = world @ raster.rotation/raster.resolution
    if raster.classify(point) != 'free': return None, None, 'missing', 'center_not_free'
    distance, status = _walk_grid(q, direction, raster.occupancy, corridor)
    if status == 1: return np.asarray(point)+distance*world, distance, 'occupied', None
    if status == 2: return np.asarray(point)+distance*world, distance, 'unknown', None
    return None, None, 'missing', {3:'outside_map',4:'wrong_corridor',5:'no_boundary'}[status]


def _frozen(value):
    if isinstance(value, dict): return MappingProxyType({k:_frozen(v) for k,v in value.items()})
    if isinstance(value, (list,tuple,np.ndarray)): return tuple(_frozen(v) for v in value)
    return value


class ExactGeometryView(TrackGeometry):
    """Private view with bounded exact-key caches, no approximate spatial search.

    Geometry arrays are private copies. The same curve evaluator/quadrature,
    polynomial roots, candidate ambiguity checks and Tracker are reused.
    Caller supplies a verified immutable geometry revision and replaces the
    view when geometry changes. No cached tracker state or signed progress.
    """
    def __init__(self, geometry, *, revision, capacity=2048, compiled_grid=True):
        if type(capacity) is not int or capacity < 1: raise ValueError('invalid_cache_capacity')
        if not isinstance(revision,str) or not revision: raise ValueError('geometry_revision_required')
        self.__dict__.update(geometry.__dict__)
        self.raster = copy(geometry.raster)
        self.curve = copy(geometry.curve)
        for obj, name in [(self.raster,'occupancy'),(self.raster,'origin'),(self.raster,'rotation'),
                          (self,'corridor'),(self,'starts'),(self,'widths'),(self,'coefficients'),
                          (self,'lower'),(self,'upper'),(self,'_seed_xy'),
                          (self.curve,'u_nodes'),(self.curve,'s_nodes')]:
            v=np.array(getattr(obj,name),copy=True);v.flags.writeable=False;setattr(obj,name,v)
        self.curve.tck=tuple(np.array(v,copy=True) if i < 2 else v for i,v in enumerate(geometry.curve.tck))
        for v in self.curve.tck[:2]:v.flags.writeable=False
        self.source=geometry;self.source_curve=geometry.curve;self.source_raster=geometry.raster
        self.revision=revision;self.capacity=capacity;self.compiled_grid=compiled_grid
        self._memo={name:OrderedDict() for name in ('reference','boundary','candidates','static','diagnostics')}
        self.counts=Counter()

    def _guard(self):
        if self.source.geometry_id != self.geometry_id or self.source.curve is not self.source_curve or self.source.raster is not self.source_raster:
            raise ValueError('geometry_revision_changed_rebuild_view')

    def clear(self):
        for cache in self._memo.values():cache.clear()
        self.counts.clear()

    def cache_stats(self):
        return dict(counts=dict(self.counts),entries={k:len(v) for k,v in self._memo.items()},capacity_per_cache=self.capacity,
                    revision=self.revision,geometry_id=self.geometry_id)

    def _cached(self,kind,key,fn):
        self._guard();cache=self._memo[kind]
        if key in cache:
            self.counts[kind+'_hit']+=1;cache.move_to_end(key);return cache[key]
        self.counts[kind+'_miss']+=1;value=_frozen(fn());cache[key]=value
        if len(cache)>self.capacity:cache.popitem(last=False);self.counts[kind+'_eviction']+=1
        return value

    def reference(self,s):
        if not np.isscalar(s) or not np.isfinite(s):return TrackGeometry.reference(self,s)
        return self._cached('reference',float(s),lambda:TrackGeometry.reference(self,s))

    def boundaries(self,s):
        def build():
            if not self.compiled_grid:return TrackGeometry.boundaries(self,s)
            ref=self.reference(s);t=np.array(ref['tangent']);n=np.array([-t[1],t[0]])
            left,dl,lk,lr=exact_compiled_ray(self.raster,ref['xy'],n,self.corridor)
            right,dr,rk,rr=exact_compiled_ray(self.raster,ref['xy'],-n,self.corridor)
            return dict(s_wrapped=ref['s_wrapped'],left_xy=None if left is None else left.tolist(),
                right_xy=None if right is None else right.tolist(),d_left=dl,d_right=None if dr is None else -dr,
                left_kind=lk,right_kind=rk,valid=lr is None and rr is None,reason=lr or rr,
                method='exact_grid_ray',interpolation_verified=False)
        return self._cached('boundary',float(s),build)

    def _candidates(self,xy):
        return self._cached('candidates',tuple(float(v) for v in xy),lambda:TrackGeometry._candidates(self,xy))

    def projection_candidates(self,xy,yaw=None):
        a=np.asarray(xy,float)
        if a.shape!=(2,) or not np.isfinite(a).all() or (yaw is not None and not np.isfinite(yaw)):
            return TrackGeometry.projection_candidates(self,xy,yaw)
        return self._cached('diagnostics',(float(a[0]),float(a[1]),None if yaw is None else float(yaw)),
                            lambda:TrackGeometry.projection_candidates(self,xy,yaw))

    def to_frenet(self,xy,yaw=None,s_hint=None,search_window_m=None):
        a=np.asarray(xy,float)
        if a.shape!=(2,) or not np.isfinite(a).all() or s_hint is not None or search_window_m is not None or (yaw is not None and not np.isfinite(yaw)):
            return TrackGeometry.to_frenet(self,xy,yaw,s_hint,search_window_m)
        return self._cached('static',(float(a[0]),float(a[1]),None if yaw is None else float(yaw)),
                            lambda:TrackGeometry.to_frenet(self,xy,yaw))


def prepare_exact_projection(record, context, *, view, geometry_revision):
    """Same original bundle builder and exact V1 project_pose_series function."""
    view._guard()
    if geometry_revision != view.revision:raise ValueError('geometry_revision_mismatch')
    if view.geometry_id!=context.geometry_id:raise ValueError('geometry_context_mismatch')
    local=copy(context);local.geometry=view
    return prepare_projection_bundle(record,local)

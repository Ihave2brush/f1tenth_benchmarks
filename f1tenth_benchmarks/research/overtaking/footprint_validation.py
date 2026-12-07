"""Final three-disc gate on analytic candidate poses, including repaired paths.

This verifies sampled poses, not the continuous curve or tracking error tube.
The original trinary planning map is authoritative; unknown cells are blocked.
"""
import math
from time import perf_counter

import numpy as np
from scipy.interpolate import BSpline

from ..collision.discs import ThreeDiscBody, OccupancyMap
from .reference_lookup import get_reference_lookup


def check_candidate_footprints(geometry, result, source_pose, config, *,
                               occupancy_map=None, reference_lookup=None):
    started = perf_counter()
    body = ThreeDiscBody(config.footprint_length_m, config.footprint_width_m)
    settings = dict(model='three_discs', length_m=body.length, width_m=body.width,
                    radius_m=body.radius, longitudinal_offsets_m=[-body.length/3, 0., body.length/3],
                    clearance_m=config.footprint_clearance_m, sample_step_s_m=config.footprint_step_m,
                    reference_point='geometric_body_centre', unknown_is_obstacle=True,
                    scope='sampled_analytic_curve_poses', continuous_verified=False)
    occupancy = occupancy_map if occupancy_map is not None else OccupancyMap.from_raster(geometry.raster)
    lookup = reference_lookup if reference_lookup is not None else get_reference_lookup(geometry)
    sample_fn = lookup.sample if lookup is not None else geometry.curve.sample
    radius = body.radius+config.footprint_clearance_m
    source_safe = not occupancy.intersects(body.centres(source_pose), radius)
    length = config.lookahead_m
    count = int(math.ceil(length/config.footprint_step_m))+1
    if count > 100001:
        raise ValueError('footprint sampling exceeds 100001 poses')
    distance = np.linspace(0., length, count)
    offsets = np.array([-body.length/3, 0., body.length/3])
    reference_samples = {}
    for path in result['paths']:
        path['footprint_sampled_valid'] = False
        path['footprint_verified'] = False
        if not path['sampled_valid']:
            path['footprint_check'] = dict(checked=False, reason='prior_gate_rejected')
            continue
        check = dict(checked=True, valid=False, source_pose_valid=source_safe, sample_count=0,
                     first_invalid_sample=None, reason=None)
        if not source_safe:
            check['reason'] = 'source_three_disc_clearance'
        else:
            try:
                spec = path['spline']
                spline = BSpline(spec['knots'], spec['coefficients'], spec['degree'], extrapolate=False)
                if spline.t[spline.k] > 0 or spline.t[-spline.k-1] < length:
                    raise ValueError('incomplete spline domain')
                origin = float(spec.get('source_s_origin', path.get('reference_s_origin',
                               result.get('start', {}).get('s', float('nan')))))
                if origin not in reference_samples:
                    reference_samples[origin] = sample_fn(origin+distance)
                xy, tangent, heading, curvature = reference_samples[origin]
                lateral, slope = spline(distance), spline(distance, nu=1)
                jacobian = 1-curvature*lateral
                positions = xy+lateral[:, None]*np.column_stack([-tangent[:, 1], tangent[:, 0]])
                yaw = heading+np.arctan2(slope, jacobian)
                poses = np.column_stack([positions, yaw])
                if not np.isfinite(poses).all() or np.any(jacobian <= 0):
                    raise ValueError('invalid curve pose')
                headings = np.column_stack([np.cos(yaw), np.sin(yaw)])
                centres = positions[:, None, :] + offsets[None, :, None] * headings[:, None, :]
                hit = occupancy.first_intersecting_pose(centres, radius)
                if hit >= 0:
                    check['sample_count'] = hit + 1
                    check.update(reason='three_disc_clearance', first_invalid_sample=dict(
                        index=int(hit), distance_s_m=float(distance[hit]), pose=poses[hit].tolist()))
                else:
                    check['sample_count'] = len(poses)
                    check['valid'] = True
            except (KeyError, TypeError, ValueError, IndexError) as exc:
                check.update(reason='footprint_curve_unavailable', detail=str(exc))
        path['footprint_check'] = check
        path['footprint_sampled_valid'] = check['valid']
        if not check['valid']:
            path.update(sampled_valid=False, status='rejected', reason=check['reason'])
            if 'experimental_valid' in path:
                path['experimental_valid'] = False
    return dict(settings=settings, source_pose_valid=source_safe,
                sampled_valid_count=sum(p['footprint_sampled_valid'] for p in result['paths']),
                wall_gate_time_s=perf_counter() - started)

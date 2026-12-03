"""Offline finite-grid C2 chains constrained to route-leg capsules.

No dispatcher imports this prototype. Certificates cover frozen observed XY
geometry with specified boundary states, not controller tracking or live safety.
"""
import math
from collections import Counter

from planners.state_matched_trajectory import (
    _vector, _chord_distance, build_quintic, motion_bounds, validate_model,
)


def compact_route(route):
    """Remove only duplicates and forward collinear vertices; never cut a corner."""
    if not 2 <= len(route) <= 512:
        raise ValueError('invalid_route_size')
    clean = []
    for point in map(_vector, route):
        if clean and math.dist(clean[-1], point) < 1e-8:
            continue
        while len(clean) >= 2:
            a, b = clean[-2:]
            u = (b[0]-a[0], b[1]-a[1])
            v = (point[0]-b[0], point[1]-b[1])
            if (abs(u[0]*v[1]-u[1]*v[0]) > 1e-10 * math.hypot(*u)*math.hypot(*v)
                    or u[0]*v[0]+u[1]*v[1] <= 0):
                break
            clean.pop()
        clean.append(point)
    if not 2 <= len(clean) <= 9:
        raise ValueError('route_leg_budget')
    lengths = [math.dist(a,b) for a,b in zip(clean,clean[1:])]
    if min(lengths) < .1 or not .5 <= sum(lengths) <= 8.+1e-8:
        raise ValueError('route_length_budget')
    return clean


def _propose_chain(route, velocity, grid, field, *, corridor_half_width_m=.4,
                           acceleration=(0.,0.), **limits):
    """Compare five boundary-speed choices, <=200 bounded segment checks; intermediate p/v/a match by construction.

    Each leg's control hull lies in its convex route-segment capsule. Full
    geometry and braking checks still apply; the capsule is not assumed free.
    """
    points = compact_route(route)
    velocity, acceleration = map(_vector, (velocity, acceleration))
    if not math.isfinite(corridor_half_width_m) or not 0 < corridor_half_width_m <= 1.:
        raise ValueError('invalid_corridor_width')
    max_speed = limits.get('max_speed',1.)
    braking = limits.get('braking_accel',.35)
    radius = limits.get('field_radius_m',10.)
    hard = limits.get('hard_clearance',.9)
    lateral = limits.get('lateral_accel',.4)
    if not all(math.isfinite(x) and x > 0 for x in (max_speed,braking,radius,hard,lateral)):
        raise ValueError('invalid_model_limits')
    result = dict(online_permission=False,execution_changed=False,trials=[],selected=None,
                  initial_acceleration=acceleration,
                  limitation='Frozen XY model; finite grid, no time optimality or tracking guarantee')
    if math.hypot(*velocity) > max_speed+1e-9:
        result['reason'] = 'initial_speed_requires_separate_braking_component'
        return result
    if math.hypot(*acceleration) > min(braking,lateral)+1e-9:
        result['reason'] = 'initial_acceleration_exceeds_model_bound'
        return result
    lengths = [math.dist(a,b) for a,b in zip(points,points[1:])]
    seen_boundaries = set()
    for join_speed in (min(.8,.8*max_speed),min(.5,.5*max_speed),min(.3,.3*max_speed),min(.1,.1*max_speed),0.):
        velocities = [velocity]
        for a,b,c in zip(points,points[1:],points[2:]):
            u = tuple((b[j]-a[j])/math.dist(a,b) for j in range(2))
            v = tuple((c[j]-b[j])/math.dist(b,c) for j in range(2))
            tangent = tuple(u[j]+v[j] for j in range(2))
            norm = math.hypot(*tangent)
            velocities.append(tuple(join_speed*x/norm for x in tangent) if norm > 1e-8 else (0.,0.))
        velocities.append((0.,0.))
        signature = tuple(velocities)
        if signature in seen_boundaries:
            continue
        seen_boundaries.add(signature)
        trial = dict(join_speed_mps=join_speed,segments=[],passed=False)
        result['trials'].append(trial)
        for i,(a,b,length) in enumerate(zip(points,points[1:],lengths)):
            attempts = []
            segment = None
            for scale in (.75,1.,1.5,2.,3.):
                duration = max(2.,2.*length/max_speed,math.hypot(*velocities[i])/braking)*scale
                if duration > 30.:
                    attempts.append(dict(reason='duration_budget',duration_s=duration))
                    break
                controls = build_quintic(a,velocities[i],b,duration,
                    acceleration if i == 0 else (0.,0.),terminal_velocity=velocities[i+1])
                if max(_chord_distance(p,a,b) for p in controls) > corridor_half_width_m+1e-12:
                    attempts.append(dict(reason='outside_route_leg_capsule',duration_s=duration))
                    continue
                bounds = motion_bounds(controls,duration,refinement_depth=4)
                # Coverage always uses the ORIGINAL snapshot center.
                reserve = hard+bounds['speed_mps']**2/(2*braking)
                if max(math.dist(points[0],p) for p in controls)+reserve > radius:
                    attempts.append(dict(reason='outside_original_distance_field_coverage',duration_s=duration))
                    continue
                report = validate_model(controls,duration,grid,field,**limits)
                attempts.append(dict(reason=report['reason'],duration_s=duration))
                if report['model_certificate_passed']:
                    segment = dict(controls=controls,**report,attempts=attempts)
                    break
            if segment is None:
                trial.update(reason=attempts[-1]['reason'],failed_segment=i,failed_attempts=attempts)
                break
            trial['segments'].append(segment)
        else:
            trial.update(passed=True,reason='bounded_frozen_chain',
                         duration_s=sum(s['duration_s'] for s in trial['segments']))
    passing = [i for i,t in enumerate(result['trials']) if t['passed']]
    if passing:
        result['selected'] = min(passing,key=lambda i:result['trials'][i]['duration_s'])
    result['reason'] = 'candidate_found' if passing else 'no_certified_chain'
    return result


def shallow_prefix_variant(route):
    """Optional removal of one tiny initial kink, never a genuine street corner.

    This geometric proposal is NOT a free-space assertion; every full curve
    must pass the same occupancy, braking and continuous-clearance checks.
    """
    points = compact_route(route)
    if len(points) < 3:
        return None
    a,b,c = points[:3]
    u,v = (b[0]-a[0],b[1]-a[1]),(c[0]-b[0],c[1]-b[1])
    angle = abs(math.atan2(u[0]*v[1]-u[1]*v[0],u[0]*v[0]+u[1]*v[1]))
    if angle > math.radians(10.) or _chord_distance(b,a,c) > .15:
        return None
    return [a]+points[2:]


def propose_corridor_chain(route, velocity, grid, field, **limits):
    """Compare original route and at most one revalidated shallow-prefix proposal.

    <=400 segment checks; no wall-clock online budget is claimed.
    """
    points = compact_route(route)
    variants = [('original',points)]
    shallow = shallow_prefix_variant(points)
    if shallow is not None:
        variants.append(('shallow_prefix',shallow))
    result = dict(online_permission=False,execution_changed=False,trials=[],selected=None,
                  routes=dict(variants),
                  limitation='Frozen XY model; finite grid, no time optimality or tracking guarantee')
    for name,variant in variants:
        report = _propose_chain(variant,velocity,grid,field,**limits)
        if not report['trials']:
            result['reason'] = report['reason']
            return result
        result['trials'].extend(dict(t,route_variant=name) for t in report['trials'])
    passing = [i for i,t in enumerate(result['trials']) if t['passed']]
    if passing:
        result['selected'] = min(passing,key=lambda i:result['trials'][i]['duration_s'])
    counts = Counter()
    for trial in result['trials']:
        for attempt in trial.get('failed_attempts',[]):
            counts[attempt['reason']] += 1
        for segment in trial['segments']:
            for attempt in segment['attempts']:
                counts[attempt['reason']] += 1
    result['check_reason_counts'] = dict(counts)
    result['reason'] = 'candidate_found' if passing else 'no_certified_chain'
    return result

"""Offline state-matched quintics with sufficient bounds in a frozen 2D model.

No flight dispatcher imports this module. A successful model certificate is
not permission to fly: acceleration is assumed, observations are frozen, and
attitude, thrust, jerk limits and actual controller tracking remain unproved.
"""
import math

from mapping.occupancy_grid import FREE


def _vector(value):
    value = tuple(float(v) for v in value)
    if len(value) != 2 or not all(math.isfinite(v) for v in value):
        raise ValueError('invalid_vector')
    return value


def build_quintic(position, velocity, target, duration_s, acceleration=(0.,0.),
                  terminal_velocity=(0.,0.),terminal_acceleration=(0.,0.)):
    """Match supplied p/v/a boundaries; terminal defaults are rest conditions."""
    p,v,q,a,end_v,end_a = map(_vector,(position,velocity,target,acceleration,
                                       terminal_velocity,terminal_acceleration))
    if not math.isfinite(duration_s) or not .1 <= duration_s <= 60:
        raise ValueError('invalid_duration')
    t = duration_s
    return [p,tuple(p[j]+v[j]*t/5 for j in range(2)),
            tuple(p[j]+2*v[j]*t/5+a[j]*t*t/20 for j in range(2)),
            tuple(q[j]-2*end_v[j]*t/5+end_a[j]*t*t/20 for j in range(2)),
            tuple(q[j]-end_v[j]*t/5 for j in range(2)),q]


def derivative_controls(controls, duration_s):
    degree = len(controls)-1
    return [tuple(degree*(b[j]-a[j])/duration_s for j in range(2))
            for a,b in zip(controls,controls[1:])]


def evaluate(controls, fraction):
    if not 0 <= fraction <= 1:
        raise ValueError('invalid_fraction')
    row = [tuple(p) for p in controls]
    while len(row) > 1:
        row = [tuple((1-fraction)*a[j]+fraction*b[j] for j in range(2))
               for a,b in zip(row,row[1:])]
    return row[0]


def motion_bounds(controls, duration_s, refinement_depth=0):
    velocity = derivative_controls(controls,duration_s)
    acceleration = derivative_controls(velocity,duration_s)
    jerk = derivative_controls(acceleration,duration_s)
    if type(refinement_depth) is not int or not 0 <= refinement_depth <= 6:
        raise ValueError('invalid_bound_refinement')
    def upper_bound(points):
        # Subdivision changes only the bounding hull, never the curve or limit.
        hulls=[points]
        for _ in range(refinement_depth):
            hulls=[half for hull in hulls for half in _split(hull)]
        return max(math.hypot(*p) for hull in hulls for p in hull)
    return dict(speed_mps=upper_bound(velocity),
        acceleration_mps2=upper_bound(acceleration),
        jerk_mps3=upper_bound(jerk),refinement_depth=refinement_depth)


def _split(controls):
    row = list(controls)
    left,right = [row[0]],[row[-1]]
    while len(row) > 1:
        row = [tuple((a[j]+b[j])/2 for j in range(2)) for a,b in zip(row,row[1:])]
        left.append(row[0])
        right.append(row[-1])
    return left,list(reversed(right))


def _chord_distance(point, a, b):
    dx,dy = b[0]-a[0],b[1]-a[1]
    norm = dx*dx+dy*dy
    t = 0. if norm < 1e-30 else max(0.,min(1.,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/norm))
    return math.hypot(point[0]-a[0]-t*dx,point[1]-a[1]-t*dy)


def certified_chords(controls, *, tolerance_m=.02, max_chord_m=.125):
    """Convex hull bounds curve-to-chord error; never return a partial cover."""
    if tolerance_m <= 0 or max_chord_m <= 0:
        raise ValueError('invalid_flattening_limits')
    pending = [(list(controls),0.,1.,0)]
    leaves = []
    while pending:
        points,lo,hi,depth = pending.pop()
        deviation = max(_chord_distance(p,points[0],points[-1]) for p in points)
        if deviation <= tolerance_m and math.dist(points[0],points[-1]) <= max_chord_m:
            leaves.append(dict(controls=points,interval=(lo,hi),deviation_m=deviation))
        else:
            if depth >= 14 or len(leaves)+len(pending) >= 511:
                raise ValueError('curve_cover_budget')
            left,right = _split(points)
            mid = (lo+hi)/2
            pending.extend([(right,mid,hi,depth+1),(left,lo,mid,depth+1)])
    return leaves


def _known_hull_tube(grid, controls, radius):
    """Cover the safety-clearance tube with FREE cells, including unknown corners."""
    if grid._origin is None:
        return False
    resolution = grid.params.resolution_m
    origin = grid._origin
    low = [math.floor((min(p[j] for p in controls)-radius-origin[j])/resolution) for j in range(2)]
    high = [math.floor((max(p[j] for p in controls)+radius-origin[j])/resolution) for j in range(2)]
    if (high[0]-low[0]+1)*(high[1]-low[1]+1) > 4096:
        return False
    for x in range(low[0],high[0]+1):
        for y in range(low[1],high[1]+1):
            if grid.state_at(origin[0]+(x+.5)*resolution,
                             origin[1]+(y+.5)*resolution) != FREE:
                return False
    return True


def validate_model(controls, duration_s, grid, field, *, hard_clearance=.9,
                   max_speed=1., braking_accel=.35, lateral_accel=.4,
                   field_radius_m=10.,bound_refinement_depth=4):
    """Sufficient derivative-hull and frozen-scene bounds, not reachability proof."""
    controls = [_vector(p) for p in controls]
    values = (duration_s,hard_clearance,max_speed,braking_accel,lateral_accel,field_radius_m)
    if len(controls) != 6 or not all(math.isfinite(v) and v > 0 for v in values):
        raise ValueError('invalid_model_limits')
    bounds = motion_bounds(controls,duration_s,refinement_depth=bound_refinement_depth)
    report = dict(model_certificate_passed=False,online_permission=False,
        execution_changed=False,duration_s=duration_s,bounds=bounds,
        certificate_scope='specified boundary state and frozen observed 2D scene',
        initial_acceleration_boundary_is_zero=math.hypot(*derivative_controls(
            derivative_controls(controls,duration_s),duration_s)[0]) < 1e-10,
        jerk_limit_checked=False)
    def reject(reason):
        report['reason'] = reason
        return report
    if bounds['speed_mps'] > max_speed+1e-9:
        return reject('speed_hull_bound')
    # Total acceleration bound is sufficient for both longitudinal and lateral.
    if bounds['acceleration_mps2'] > min(braking_accel,lateral_accel)+1e-9:
        return reject('acceleration_hull_bound')
    try:
        leaves = certified_chords(controls)
    except ValueError:
        return reject('curve_cover_budget')
    thresholds = []
    for leaf in leaves:
        lo,hi = leaf['interval']
        speed = motion_bounds(leaf['controls'],duration_s*(hi-lo))['speed_mps']
        # Retain the existing conservative braking-clearance convention.
        required = hard_clearance+speed*speed/(2*braking_accel)
        if max(math.dist(controls[0],p) for p in leaf['controls'])+required > field_radius_m:
            return reject('outside_distance_field_coverage')
        thresholds.append(required+leaf['deviation_m'])
    chords = [(leaf['controls'][0],leaf['controls'][-1]) for leaf in leaves]
    distances = field.segment_clearances(chords,cap_distance=max(thresholds))
    for leaf,distance,required in zip(leaves,distances,thresholds):
        if distance+1e-12 < required:
            return reject('braking_clearance_or_curve_deviation')
        if not _known_hull_tube(grid,leaf['controls'],hard_clearance):
            return reject('unknown_or_occupied_body_tube')
    report.update(model_certificate_passed=True,reason='bounded_frozen_model',
        chord_count=len(leaves),max_curve_deviation_m=max(p['deviation_m'] for p in leaves),
        initial_velocity=evaluate(derivative_controls(controls,duration_s),0.),
        terminal_velocity=evaluate(derivative_controls(controls,duration_s),1.))
    return report


def propose_state_matched(position, velocity, target, grid, field, **limits):
    """Try five bounded durations; never truncate/clamp the measured velocity."""
    position,velocity,target = map(_vector,(position,velocity,target))
    max_speed = limits.get('max_speed',1.)
    if not .5 <= math.dist(position,target) <= 8.:
        return dict(execution_changed=False,online_permission=False,trials=[],selected=None,
                    reason='preview_target_out_of_range')
    if math.hypot(*velocity) > max_speed+1e-9:
        return dict(execution_changed=False,online_permission=False,trials=[],selected=None,
                    reason='initial_speed_requires_separate_braking_component')
    base = max(2.,1.5*math.dist(position,target)/max_speed,
               math.hypot(*velocity)/limits.get('braking_accel',.35))
    tried = []
    for scale in (1.,1.2,1.5,2.,2.5):
        duration = min(30.,base*scale)
        controls = build_quintic(position,velocity,target,duration)
        report = validate_model(controls,duration,grid,field,**limits)
        report['controls'] = controls
        tried.append(report)
        if report['model_certificate_passed']:
            break
        if duration == 30.:
            break
    return dict(execution_changed=False,online_permission=False,trials=tried,
        selected=next((i for i,r in enumerate(tried) if r['model_certificate_passed']),None),
        limitation='First passing duration on a finite grid, not time optimal; zero initial acceleration assumed')

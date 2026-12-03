"""Observed route previews and sampled motion screening, for shadow use only.

This is neither a topology-complete search nor a continuous dynamics proof.
Every smoothed proposal must be rechecked; none of these paths dispatch flight.
"""
import bisect
import math

from planners.route_subgoals import known_segment
from planners.route_time_cost import RouteTimeEstimate


def sample_polyline(points, spacing=.125, check_budget=lambda: None):
    if not 2 <= len(points) <= 1024:
        raise ValueError('invalid route size')
    clean = [tuple(float(v) for v in p[:2]) for p in points]
    if any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in clean):
        raise ValueError('nonfinite route')
    out = [clean[0]]
    for a, b in zip(clean, clean[1:]):
        check_budget()
        n = max(1, math.ceil(math.dist(a, b) / spacing))
        if len(out) + n > 512:
            raise ValueError('preview too large')
        if math.dist(a, b) < 1e-9:
            continue
        out.extend((a[0] + (b[0]-a[0])*i/n, a[1] + (b[1]-a[1])*i/n) if i < n else b
                   for i in range(1, n+1))
    return out


def observed_preview(position, route, progress_m, field, known_free, *,
                     clearance=.9, horizon_m=8., join_distance_m=1.25, check_budget=lambda: None):
    """Arc-limited forward prefix; never project onto a different route branch."""
    if not 2 <= len(route) <= 1024 or not math.isfinite(progress_m) or progress_m < 0:
        return [], 'invalid_progress'
    pos = tuple(position)
    points = [tuple(float(v) for v in p[:2]) for p in route]
    if any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in [pos, *points]):
        return [], 'invalid_route'
    clean = [points[0]]
    for p in points[1:]:
        if math.dist(p, clean[-1]) > 1e-8:
            clean.append(p)
    lengths = [0.]
    for a, b in zip(clean, clean[1:]):
        check_budget()
        lengths.append(lengths[-1] + math.dist(a, b))
    if len(clean) < 2 or progress_m > lengths[-1] + 1e-6:
        return [], 'invalid_progress'
    i = min(len(clean)-2, bisect.bisect_right(lengths, progress_m)-1)
    ratio = max(0., min(1., (progress_m-lengths[i]) / (lengths[i+1]-lengths[i])))
    anchor = tuple(clean[i][j] + ratio*(clean[i+1][j]-clean[i][j]) for j in range(2))
    connector = math.dist(pos, anchor)
    if connector > min(2.,horizon_m):
        return [], 'preview_deviation'
    # Fast rejection matters when many points already block the current pose.
    if not known_free(*pos):
        return [], 'map_unknown'
    if field.trajectory_clearances([pos, pos], check_budget=check_budget)[0] < clearance:
        return [], 'preview_start_blocked'
    raw = [pos]
    if connector > 1e-8:
        raw.append(anchor)
    remaining = horizon_m - connector
    previous = anchor
    for end in clean[i+1:]:
        check_budget()
        distance = math.dist(previous, end)
        if remaining <= 1e-8:
            break
        if distance > remaining:
            end = tuple(previous[j] + (end[j]-previous[j])*remaining/distance for j in range(2))
        raw.append(end)
        remaining -= math.dist(previous, end)
        previous = end
    if len(raw) < 2:
        return [], 'preview_too_short'
    sampled = sample_polyline(raw, .25, check_budget)
    clearances = field.segment_clearances(list(zip(sampled, sampled[1:])),
        cap_distance=clearance+.01, check_budget=check_budget)
    accepted, reason = [pos], 'horizon_or_route_end'
    for a, b, d in zip(sampled, sampled[1:], clearances):
        check_budget()
        if d < clearance:
            reason = 'route_blocked'
            break
        if not known_segment(a, b, known_free, .125, check_budget):
            reason = 'map_unknown'
            break
        accepted.append(b)
    # Remove only the artificial projection connector when a short forward
    # join is independently clear and observed. Do not force the vehicle to
    # visit its nearest route projection and stop at a centimetre-scale kink.
    if connector > 1e-6 and len(accepted) > 2:
        arc = 0.
        joins = []
        for j in range(1,len(accepted)):
            arc += math.dist(accepted[j-1],accepted[j])
            if arc > min(join_distance_m,horizon_m):
                break
            joins.append(j)
        for j in reversed(joins):
            check_budget()
            if (field.trajectory_clearances([pos,accepted[j]],check_budget=check_budget)[0] >= clearance
                    and known_segment(pos,accepted[j],known_free,.125,check_budget)):
                accepted = [pos]+accepted[j:]
                break
    if len(accepted) < 2 or sum(math.dist(a,b) for a,b in zip(accepted,accepted[1:])) < .5:
        return [], reason if reason != 'horizon_or_route_end' else 'preview_too_short'
    return accepted, reason


def smooth_corners(route, check_budget=lambda: None):
    """Quintic corner blends: tangent-aligned, zero end second derivative.

    The control polygon bounds the blend, but does not certify clearance.
    Straight segments are retained; every generated curve is checked later.
    """
    compact = [route[0]]
    for p in route[1:]:
        if math.dist(p,compact[-1]) > 1e-8:
            compact.append(p)
    keys = [compact[0]]
    for a,b,c in zip(compact,compact[1:],compact[2:]):
        u,v = (b[0]-a[0],b[1]-a[1]),(c[0]-b[0],c[1]-b[1])
        if abs(math.atan2(u[0]*v[1]-u[1]*v[0],u[0]*v[0]+u[1]*v[1])) > 1e-5:
            keys.append(b)
    keys.append(compact[-1])
    out = [tuple(keys[0])]
    for a,b,c in zip(keys,keys[1:],keys[2:]):
        check_budget()
        ab,bc = math.dist(a,b),math.dist(b,c)
        trim = min(.65, .35*ab, .35*bc)
        u,v = ((b[0]-a[0])/ab,(b[1]-a[1])/ab),((c[0]-b[0])/bc,(c[1]-b[1])/bc)
        pre,post = tuple(b[j]-trim*u[j] for j in range(2)),tuple(b[j]+trim*v[j] for j in range(2))
        d = trim/3
        controls = [pre,tuple(pre[j]+d*u[j] for j in range(2)),
            tuple(pre[j]+2*d*u[j] for j in range(2)),
            tuple(post[j]-2*d*v[j] for j in range(2)),
            tuple(post[j]-d*v[j] for j in range(2)),post]
        out.append(pre)
        n = max(2,math.ceil(sum(math.dist(x,y) for x,y in zip(controls,controls[1:]))/.125))
        for k in range(1,n+1):
            t = k/n
            weights = [math.comb(5,j)*(1-t)**(5-j)*t**j for j in range(6)]
            out.append(tuple(sum(w*p[j] for w,p in zip(weights,controls)) for j in range(2)))
        if len(out) > 256:
            raise ValueError('smoothing budget')
    out.append(tuple(keys[-1]))
    return out


def preview_candidates(reference, check_budget=lambda: None):
    routes = {'reference': list(reference), 'smooth_reference': smooth_corners(reference,check_budget)}
    lengths = [0.]
    for a,b in zip(reference,reference[1:]):
        lengths.append(lengths[-1]+math.dist(a,b))
    for side, sign in (('left',-1),('right',1)):
        for offset in (.75,1.5):
            route = [reference[0]]
            for i,p in enumerate(reference[1:-1],1):
                check_budget()
                a,b = reference[i-1],reference[i+1]
                dx,dy = b[0]-a[0],b[1]-a[1]
                norm = math.hypot(dx,dy)
                if norm < 1e-8:
                    raise ValueError('route cusp')
                t = lengths[i]/lengths[-1]
                shift = sign*offset*16*t*t*(1-t)*(1-t)
                route.append((p[0]-shift*dy/norm,p[1]+shift*dx/norm))
            route.append(reference[-1])
            routes[f'{side}_{offset}'] = smooth_corners(route,check_budget)
    return routes


def evaluate_preview_route(route, field, known_free, *, hard_clearance=.9,
                           max_speed=1., braking_accel=.35, lateral_accel=.4,
                           initial_speed=0., yaw=0., check_budget=lambda: None):
    """Sampled acceleration-limited timing; endpoints stop for equal comparison.

    Curvature is measured from adjacent sampled segments. This is a diagnostic
    screening profile, not a proof of continuous dynamics or controller tracking.
    """
    points = sample_polyline(route,.125,check_budget)
    segments = list(zip(points,points[1:]))
    ds = [math.dist(a,b) for a,b in segments]
    detail = dict(feasible=False, reason='invalid_input', sampled=True, initial_speed_mps=initial_speed)
    def reject(reason):
        detail['reason'] = reason
        return RouteTimeEstimate(False,reason,start_xy=points[0],goal_xy=points[-1]),detail
    if not math.isfinite(initial_speed) or initial_speed < 0:
        return reject('invalid_initial_speed')
    cap = hard_clearance+max(max_speed,initial_speed)**2/(2*braking_accel)
    clearances = field.segment_clearances(segments,cap_distance=cap,check_budget=check_budget)
    for (a,b),clear in zip(segments,clearances):
        check_budget()
        if not known_segment(a,b,known_free,.125,check_budget):
            return reject('map_unknown')
        if clear < hard_clearance:
            return reject('blocked')
    safety_caps = [math.sqrt(max(0.,2*braking_accel*(c-hard_clearance))) for c in clearances]
    segment_caps = [min(max_speed,c) for c in safety_caps]
    if not segment_caps or min(segment_caps) <= 1e-6:
        return reject('no_speed_margin')
    speed = [segment_caps[0]]+[min(a,b) for a,b in zip(segment_caps,segment_caps[1:])]+[segment_caps[-1]]
    curvature = [0.]*len(points)
    turn_time = 0.
    stops = set()
    for i,(a,b,c) in enumerate(zip(points,points[1:],points[2:]),1):
        check_budget()
        u,v = (b[0]-a[0],b[1]-a[1]),(c[0]-b[0],c[1]-b[1])
        cross,dot = u[0]*v[1]-u[1]*v[0],u[0]*v[0]+u[1]*v[1]
        angle = abs(math.atan2(cross,dot))
        # Unsmooth polygon corners require an explicit stop and yaw allowance.
        if angle > .35:
            speed[i] = 0.
            stops.add(i)
            turn_time += angle/.65
        else:
            curvature[i] = 2*abs(cross)/max(ds[i-1]*ds[i]*math.dist(a,c),1e-12)
            if curvature[i] > 1e-9:
                speed[i] = min(speed[i],math.sqrt(lateral_accel/curvature[i]))
    # Bound between-vertex peak speeds by adjacent sampled curvatures too.
    for i in range(len(ds)):
        curve = max(curvature[i],curvature[i+1])
        if curve > 1e-9:
            safety_caps[i] = min(safety_caps[i],math.sqrt(lateral_accel/curve))
            segment_caps[i] = min(segment_caps[i],safety_caps[i])
        speed[i] = min(speed[i],segment_caps[i])
        speed[i+1] = min(speed[i+1],segment_caps[i])
    # Cruise speed is a command target, not a reason to falsify the measured
    # initial state. Transient overspeed may only decay under maximum braking,
    # and remains bounded by obstacle/curvature safety at every sample.
    safety_vertices = [safety_caps[0]]+[min(a,b) for a,b in zip(safety_caps,safety_caps[1:])]+[safety_caps[-1]]
    distance = 0.
    required = []
    for i in range(len(points)):
        if i:
            distance += ds[i-1]
        minimum_reachable = math.sqrt(max(0.,initial_speed**2-2*braking_accel*distance))
        limit = 0. if i in stops or i == len(points)-1 else safety_vertices[i]
        if minimum_reachable > limit+1e-6:
            return reject('initial_braking_infeasible')
        required.append(minimum_reachable)
        speed[i] = max(speed[i],minimum_reachable)
    for i in range(len(segment_caps)):
        segment_caps[i] = min(safety_caps[i],max(segment_caps[i],required[i]))
    speed[0] = initial_speed
    speed[-1] = 0.
    for i,d in enumerate(ds):
        speed[i+1] = min(speed[i+1],math.sqrt(speed[i]**2+2*braking_accel*d))
    for i in range(len(ds)-1,-1,-1):
        allowed = math.sqrt(speed[i+1]**2+2*braking_accel*ds[i])
        if i == 0 and (initial_speed > allowed+1e-6 or initial_speed > segment_caps[0]+1e-6):
            return reject('initial_braking_infeasible')
        speed[i] = min(speed[i],allowed)
    initial_heading = math.atan2(points[1][1]-points[0][1],points[1][0]-points[0][0])
    duration = turn_time+abs(math.atan2(math.sin(initial_heading-yaw),math.cos(initial_heading-yaw)))/.65
    for i,d in enumerate(ds):
        check_budget()
        vi,vf = speed[i],speed[i+1]
        peak = min(segment_caps[i],math.sqrt(braking_accel*d+(vi*vi+vf*vf)/2))
        accel_dist = max(0.,(peak*peak-vi*vi)/(2*braking_accel))
        decel_dist = max(0.,(peak*peak-vf*vf)/(2*braking_accel))
        duration += max(0.,peak-vi)/braking_accel+max(0.,peak-vf)/braking_accel+max(0.,d-accel_dist-decel_dist)/max(peak,1e-9)
    detail.update(feasible=True,reason='sampled_profile',max_speed_mps=max(speed),
        nominal_speed_mps=max_speed,initial_overspeed=initial_speed>max_speed,
        max_lateral_accel_mps2=max(v*v*k for v,k in zip(speed,curvature)),
        max_longitudinal_accel_mps2=max(abs(b*b-a*a)/(2*d) for a,b,d in zip(speed,speed[1:],ds)),
        end_speed_mps=speed[-1],initial_speed_mps=speed[0])
    return RouteTimeEstimate(True,'observed_motion_profile',sum(ds),duration,points[0],points[-1]),detail

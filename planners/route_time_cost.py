"""Offline, observed-space route-time comparison; not a flight dispatcher.

Unknown suffixes are explicitly incomplete and cannot win by pretending their
travel time is zero. This is a conservative comparison experiment, not RAPTOR.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RouteTimeEstimate:
    complete: bool
    reason: str
    known_distance_m: float = 0.
    estimated_time_s: float = 0.
    start_xy: tuple | None = None
    goal_xy: tuple | None = None


def estimate_route_time(route, field, known_free, *, hard_clearance=.9,
                        max_speed=1., braking_accel=.35, yaw_rate=.65,
                        waiting_time_s=0., sample_spacing=.25, initial_yaw_rad=None,
                        check_budget=lambda: None, batch_clearance=False):
    if (not isinstance(route,(list,tuple)) or len(route)<2 or len(route)>1024 or known_free is None
            or not all(math.isfinite(v) and v>0 for v in (hard_clearance,max_speed,braking_accel,yaw_rate,sample_spacing))
            or not math.isfinite(waiting_time_s) or waiting_time_s<0):
        return RouteTimeEstimate(False,'invalid_input')
    if initial_yaw_rad is not None and not math.isfinite(initial_yaw_rad):
        return RouteTimeEstimate(False,'invalid_input')
    check_budget()
    try:points=[(float(p[0]),float(p[1])) for p in route]
    except (ValueError,TypeError,IndexError):return RouteTimeEstimate(False,'invalid_input')
    if not all(math.isfinite(v) for p in points for v in p):return RouteTimeEstimate(False,'invalid_input')
    length=sum(math.dist(a,b) for a,b in zip(points,points[1:]))
    if length<1e-9:return RouteTimeEstimate(False,'zero_length')
    if length>250 or sample_spacing<.1:return RouteTimeEstimate(False,'comparison_budget')
    clearances = None
    if batch_clearance:
        # Preserve exactly the scalar subdivision geometry and rejection order.
        # Only clearance evaluation is batched; unknown membership still gates
        # each original step before its clearance can contribute to the cost.
        segments = []
        for a,b in zip(points,points[1:]):
            check_budget()
            segment = math.dist(a,b)
            if segment < 1e-9:
                continue
            n = max(1,math.ceil(segment/sample_spacing))
            start = a
            for i in range(1,n+1):
                end = (a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)
                segments.append((start,end))
                start = end
        # Beyond this distance speed already saturates at max_speed. Capping
        # lowers far clearances but cannot raise an unsafe near clearance.
        cap = hard_clearance + max_speed**2 / (2 * braking_accel)
        clearances = field.segment_clearances(segments, cap_distance=cap,
                                              check_budget=check_budget)
    clearance_index = 0
    distance=0.;duration=waiting_time_s;previous=initial_yaw_rad
    for a,b in zip(points,points[1:]):
        segment=math.dist(a,b)
        if segment<1e-9:continue
        heading=math.atan2(b[1]-a[1],b[0]-a[0])
        if previous is not None:
            angle=math.atan2(math.sin(heading-previous),math.cos(heading-previous))
            duration+=abs(angle)/yaw_rate  # explicit stop-turn approximation
        previous=heading
        n=max(1,math.ceil(segment/sample_spacing))
        start=a
        for i in range(1,n+1):
            check_budget()
            end=(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)
            middle=((start[0]+end[0])/2,(start[1]+end[1])/2)
            if not all(known_free(*p) for p in (start,middle,end)):
                return RouteTimeEstimate(False,'map_unknown',distance,duration,points[0],points[-1])
            if clearances is None:
                clearance=field.trajectory_clearances([start,end], check_budget=check_budget)[0]
            else:
                clearance=clearances[clearance_index]
                clearance_index += 1
            if not clearance>=hard_clearance:return RouteTimeEstimate(False,'blocked',distance,duration)
            speed=min(max_speed,math.sqrt(2*braking_accel*max(0.,clearance-hard_clearance)))
            if speed<=1e-6:return RouteTimeEstimate(False,'no_speed_margin',distance,duration)
            step=math.dist(start,end);distance+=step;duration+=step/speed;start=end
    return RouteTimeEstimate(True,'observed_route',distance,duration,points[0],points[-1])


def fastest_observed_route(estimates):
    endpoints={(v.start_xy,v.goal_xy) for v in estimates.values() if v.start_xy is not None and v.goal_xy is not None}
    if len(endpoints)>1:return None  # different tasks are not competing routes
    eligible=[(key,value) for key,value in estimates.items() if value.complete]
    return min(eligible,key=lambda item:item[1].estimated_time_s)[0] if eligible else None

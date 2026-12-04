"""Optional path-progress speed caps over an already admitted local polyline.

This preserves the legacy cap as fallback. It is a frozen-geometry braking
model, not a tracking or dynamic-obstacle safety certificate. Final perception,
collision and gateway checks remain mandatory.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SpeedEnvelope:
    points: tuple
    arc_starts: tuple
    arc_ends: tuple
    clearances: tuple
    legacy_cap: float
    nominal_cap: float
    hard_clearance: float
    braking_accel: float
    tracking_margin: float = .25
    reserve_s: float = 1.3  # .6 perception + .2 command + .5 cache allowance
    max_age_s: float = .5


def build_envelope(points, field, *, legacy_cap, nominal_cap, hard_clearance,
                   braking_accel, check_budget=lambda: None):
    check_budget()
    points = tuple(tuple(float(v) for v in p) for p in points)
    limits = (legacy_cap,nominal_cap,hard_clearance,braking_accel)
    if (not 2 <= len(points) <= 129 or any(len(p)!=2 for p in points)
            or not all(math.isfinite(v) for p in points for v in p)
            or not all(math.isfinite(v) and v >= 0 for v in limits)
            or min(nominal_cap,hard_clearance,braking_accel) <= 0
            or legacy_cap > nominal_cap+1e-9):
        raise ValueError('invalid_envelope_input')
    lengths = [math.dist(a,b) for a,b in zip(points,points[1:])]
    if min(lengths) < 1e-8 or max(lengths) > .5 or not .5 <= sum(lengths) <= 8.:
        raise ValueError('invalid_envelope_geometry')
    margin = .25
    cap_distance = hard_clearance+margin+nominal_cap**2/(2*braking_accel)
    distances = field.segment_clearances(list(zip(points,points[1:])),
        cap_distance=cap_distance,check_budget=check_budget)
    check_budget()
    if len(distances) != len(lengths) or not all(math.isfinite(d) and d >= hard_clearance for d in distances):
        raise ValueError('envelope_clearance_unavailable')
    verified_legacy=min(nominal_cap,math.sqrt(2*braking_accel*max(0.,min(distances)-hard_clearance)))
    if legacy_cap > verified_legacy+1e-9:
        raise ValueError('legacy_cap_not_supported_by_clearance')
    starts,ends=[],[]
    arc=0.
    for length in lengths:
        starts.append(arc)
        arc+=length
        ends.append(arc)
    return SpeedEnvelope(points,tuple(starts),tuple(ends),tuple(distances),legacy_cap,
                         nominal_cap,hard_clearance,braking_accel)


def cap_at_position(envelope, position, *, plan_age_s=0.):
    """Recompute remaining braking distance on every tracking tick (O(samples))."""
    fallback=envelope.legacy_cap
    if (not math.isfinite(plan_age_s) or not 0 <= plan_age_s <= envelope.max_age_s
            or len(position)<2 or not all(math.isfinite(v) for v in position[:2])):
        return fallback
    best=(float('inf'),0.)
    for i,(a,b) in enumerate(zip(envelope.points,envelope.points[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1]
        norm=dx*dx+dy*dy
        fraction=max(0.,min(1.,((position[0]-a[0])*dx+(position[1]-a[1])*dy)/norm))
        distance=math.hypot(position[0]-a[0]-fraction*dx,position[1]-a[1]-fraction*dy)
        progress=envelope.arc_starts[i]+fraction*math.sqrt(norm)
        if distance<best[0]:best=(distance,progress)
    if best[0] > envelope.tracking_margin:
        return fallback
    # Once the vehicle nears the unchecked suffix, preserve the old behavior;
    # this enhancement grants no extra speed from unobserved space.
    reserve=envelope.nominal_cap*envelope.reserve_s
    if best[1]+reserve >= envelope.arc_ends[-1]:
        return fallback
    cap=envelope.nominal_cap
    for start,end,clearance in zip(envelope.arc_starts,envelope.arc_ends,envelope.clearances):
        if end < best[1]-1e-9:
            continue
        speed_squared=2*envelope.braking_accel*max(0.,clearance-envelope.hard_clearance-envelope.tracking_margin)
        available=max(0.,start-best[1]-reserve)
        cap=min(cap,math.sqrt(speed_squared+2*envelope.braking_accel*available))
    return max(fallback,min(envelope.nominal_cap,cap))

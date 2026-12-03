"""Bounded local route comparison for diagnostics, never flight dispatch.

Offset polylines are geometric proposals, not a complete topology search or
executable dynamically feasible trajectories. Unknown/blocked proposals lose
eligibility. All proposals share the current observed subgoal and start.
"""
import math
import time
import json
from pathlib import Path

from planners.route_time_cost import estimate_route_time, fastest_observed_route
from planners.route_preview import observed_preview, preview_candidates, evaluate_preview_route


def write_shadow_record(report, log_file, request_id, route_version):
    """Single-worker JSONL sidecar avoids shared FileHandler write collisions."""
    if not log_file:
        return False
    try:
        path = Path(log_file)
        path = path.with_name(path.stem + '_route_time_shadow.jsonl')
        record = dict(report, request_id=request_id, route_version=route_version)
        with path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(record, allow_nan=False, separators=(',', ':')) + '\n')
        return True
    except (OSError, ValueError, TypeError):
        return False  # A diagnostic write must not stop flight planning.


def propose_local_routes(start, target):
    """At most five proposals, at most six metres from their common start."""
    start, target = tuple(start), tuple(target)
    if len(start) != 2 or len(target) != 2:
        return {}
    if not all(math.isfinite(v) for v in (*start, *target)):
        return {}
    distance = math.dist(start, target)
    if not .5 <= distance <= 6.0:
        return {}
    dx, dy = target[0] - start[0], target[1] - start[1]
    # World NED XY: positive perpendicular is to the right of travel.
    nx, ny = -dy / distance, dx / distance
    routes = {"reference": [start, target]}
    for side, sign in (("left", -1), ("right", 1)):
        for offset in (.75, 1.5):
            middle = [
                (start[0] + t * dx + sign * offset * nx,
                 start[1] + t * dy + sign * offset * ny)
                for t in (1 / 3, 2 / 3)
            ]
            routes[f"{side}_{offset}"] = [start, *middle, target]
    return routes


def compare_local_routes(start, target, yaw, field, known_free, *,
                         hard_clearance=.9, max_speed=1., braking_accel=.35,
                         budget_ms=12., clock=time.perf_counter, batch_clearance=True,
                         reference_route=None, progress_m=0., initial_speed=0., lateral_accel=.4,
                         field_radius_m=None):
    """No recommendation on partial comparison; use an injected clock in tests."""
    began = clock()
    report = dict(mode="shadow", execution_changed=False, status="invalid_input",
                  reference="reference", recommended=None, estimates={}, routes={},
                  clearance_backend="batch" if batch_clearance else "scalar",
                  compute_ms=0., estimated_saving_s=None)
    if not math.isfinite(budget_ms) or not 0 < budget_ms <= 20:
        return report
    deadline = began + budget_ms / 1000

    def check_budget():
        if clock() >= deadline:
            raise TimeoutError("shadow_budget")

    try:
        report["execution_target_xy"] = target
        report["preview_enabled"] = reference_route is not None
        report["cost_model"] = "sampled_motion_v2" if reference_route is not None else "clearance_yaw_v1"
        if reference_route is not None:
            preview_limit = 8.
            if field_radius_m is not None:
                # Reserve the maximum lateral proposal plus the clearance at
                # which speed saturates. Historical points outside the local
                # field radius must not be implicitly treated as absent.
                speed_clearance = hard_clearance + max(max_speed,initial_speed)**2/(2*braking_accel)
                preview_limit = min(preview_limit,field_radius_m-1.5-speed_clearance)
            report["preview_horizon_cap_m"] = preview_limit
            if not math.isfinite(preview_limit) or preview_limit < .5:
                report["status"] = "preview_unavailable"
                report["preview_stop_reason"] = "insufficient_field_coverage"
                return report
            reference, stop_reason = observed_preview(start,reference_route,progress_m,
                field,known_free,clearance=hard_clearance,horizon_m=preview_limit,
                join_distance_m=max(1.25,min(2.5,initial_speed**2/(2*braking_accel)+.5)),
                check_budget=check_budget)
            report["preview_stop_reason"] = stop_reason
            if not reference:
                report["status"] = "preview_unavailable"
                return report
            report["preview_target_xy"] = reference[-1]
            report["preview_arc_length_m"] = sum(math.dist(a,b) for a,b in zip(reference,reference[1:]))
            routes = preview_candidates(reference,check_budget)
        else:
            routes = propose_local_routes(start, target)
        report["routes"] = routes
        if not routes:
            return report
        estimates = {}
        baseline_names = ("reference","smooth_reference") if reference_route is not None else ("reference",)
        report["baseline_policy"] = "best_feasible_reference_bundle_v1" if reference_route is not None else "legacy_raw_reference"
        for name, points in routes.items():
            check_budget()
            dynamics = None
            if reference_route is not None:
                estimate,dynamics = evaluate_preview_route(points,field,known_free,
                    hard_clearance=hard_clearance,max_speed=max_speed,
                    braking_accel=braking_accel,lateral_accel=lateral_accel,
                    initial_speed=initial_speed,yaw=yaw,check_budget=check_budget)
            else:
                estimate = estimate_route_time(points, field, known_free,
                    hard_clearance=hard_clearance, max_speed=max_speed,
                    braking_accel=braking_accel, sample_spacing=.125,
                    initial_yaw_rad=yaw, check_budget=check_budget, batch_clearance=batch_clearance)
            estimates[name] = estimate
            report["estimates"][name] = dict(complete=estimate.complete,
                reason=estimate.reason, distance_m=estimate.known_distance_m,
                time_s=estimate.estimated_time_s)
            if dynamics is not None:
                report["estimates"][name]["motion_screen"] = dynamics
            if name == baseline_names[-1]:
                feasible = [key for key in baseline_names if estimates[key].complete]
                if not feasible:
                    report["status"] = "reference_unavailable"
                    return report
                baseline = feasible[0]
                for key in feasible[1:]:
                    if estimates[key].estimated_time_s < estimates[baseline].estimated_time_s-1e-6:
                        baseline = key
                report["reference"] = baseline
        check_budget()
        reference = estimates[report["reference"]]
        if not reference.complete:
            # A new route cannot be presented as a saving against an invalid
            # reference; this may instead be input to later recovery research.
            report["status"] = "reference_unavailable"
            return report
        winner = fastest_observed_route(estimates)
        if winner is None:
            report["status"] = "endpoint_mismatch"
            return report
        # Smoothing the current corridor is a baseline representation, not a
        # new-channel gain. Ignore insignificant round-off-only differences.
        if winner in baseline_names or reference.estimated_time_s-estimates[winner].estimated_time_s <= 1e-6:
            winner = report["reference"]
        report["status"] = "compared"
        report["recommendation_kind"] = "reference_corridor" if winner in baseline_names else "offset_corridor"
        report["recommended"] = winner
        report["estimated_saving_s"] = (
            reference.estimated_time_s - estimates[winner].estimated_time_s)
    except TimeoutError:
        report["status"] = "budget_exhausted"
    except Exception as exc:
        # Diagnostics must not terminate the production planning worker.
        report["status"] = "shadow_error"
        report["error_type"] = type(exc).__name__
    finally:
        report["compute_ms"] = max(0., (clock() - began) * 1000)
    return report


class RouteTimeShadowObserver:
    """Observe at most once a second; do not modify the production plan."""

    def __init__(self, clock=time.perf_counter):
        self._clock = clock
        self._last = -float("inf")

    def observe(self, result, position, yaw, field, known_free, **kwargs):
        now = self._clock()
        if now - self._last < 1.0:
            return None
        self._last = now
        guidance = getattr(result, "route_guidance", None)
        if guidance is None or not guidance.valid or guidance.target_xy is None:
            return dict(mode="shadow", execution_changed=False,
                        status="guidance_unavailable", recommended=None)
        report = compare_local_routes(position, guidance.target_xy, yaw, field,
                                      known_free, clock=self._clock,
                                      progress_m=getattr(guidance,"progress_m",0.), **kwargs)
        selected = getattr(result, "selected", None)
        report["production_family"] = getattr(selected, "family", None)
        return report

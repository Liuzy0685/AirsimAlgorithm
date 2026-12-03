import math
import pytest
from mapping.distance_field import DistanceField
from planners.path_speed_envelope import build_envelope,cap_at_position
from planners.trajectory_tracker import TrajectoryTracker
from planners.local_trajectory_planner import LocalTrajectoryPlanner,TrajectoryPlannerParams,STRAIGHT,_PlanningDeadline


def scene():
    points=[(i*.25,0.) for i in range(17)]
    field=DistanceField([(3.8,1.)])
    legacy=math.sqrt(.7*.1)
    profile=build_envelope(points,field,legacy_cap=legacy,nominal_cap=1.,hard_clearance=.9,braking_accel=.35)
    return points,field,profile


def test_far_bottleneck_allows_cruise_then_retains_legacy_near_it():
    points,field,e=scene()
    assert .9 < cap_at_position(e,(0.,0.)) <= 1.
    assert cap_at_position(e,(2.5,0.)) == pytest.approx(e.legacy_cap)
    assert cap_at_position(e,(3.9,0.)) == pytest.approx(e.legacy_cap)


def test_speed_at_each_progress_retains_all_future_braking_constraints():
    _,_,e=scene()
    for i in range(41):
        progress=i/10
        speed=cap_at_position(e,(progress,0.))
        assert e.legacy_cap-1e-12 <= speed <= 1.
        for start,end,d in zip(e.arc_starts,e.arc_ends,e.clearances):
            if end < progress-1e-9:continue
            available=max(0.,start-progress-e.nominal_cap*e.reserve_s)
            assert speed**2 <= 2*e.braking_accel*(max(0.,d-e.hard_clearance)+available)+1e-9


@pytest.mark.parametrize('position,age',[((0.,.26),0.),((0.,0.),.501),((0.,0.),math.nan),((math.nan,0.),0.)])
def test_stale_or_deviated_enhancement_falls_back_to_legacy(position,age):
    _,_,e=scene()
    assert cap_at_position(e,position,plan_age_s=age)==e.legacy_cap


def test_tracker_updates_cap_with_progress_and_does_not_restore_speed_near_terminal():
    points,_,e=scene()
    tracker=TrajectoryTracker(forward_speed_mps=1.,lateral_speed_mps=.6)
    early=tracker.compute_command(points,(0.,0.,-2.),0.,speed_limit_mps=1.,speed_envelope=e)
    late=tracker.compute_command(points,(2.5,0.,-2.),0.,speed_limit_mps=1.,speed_envelope=e)
    assert math.hypot(early.vx,early.vy)==pytest.approx(cap_at_position(e,(0.,0.)))
    assert math.hypot(late.vx,late.vy)<=e.legacy_cap+1e-9
    assert late.effective_speed_limit_mps==pytest.approx(e.legacy_cap)
    expired=tracker.compute_command(points,(0.,0.,-2.),0.,speed_limit_mps=1.,speed_envelope=e,profile_age_s=.6)
    assert expired.vx <= e.legacy_cap+1e-9


def test_wrong_path_cannot_reuse_faster_profile():
    points,_,e=scene()
    other=[(x,y+.1) for x,y in points]
    r=TrajectoryTracker(forward_speed_mps=1.).compute_command(other,(0.,.1,-2.),0.,speed_limit_mps=1.,speed_envelope=e)
    assert math.hypot(r.vx,r.vy)<=e.legacy_cap+1e-9


def test_builder_rejects_blocked_or_inconsistent_fallback():
    points,field,e=scene()
    with pytest.raises(ValueError):build_envelope(points,field,legacy_cap=1.,nominal_cap=1.,hard_clearance=.9,braking_accel=.35)
    with pytest.raises(ValueError):build_envelope(points,DistanceField([(2,0)]),legacy_cap=0.,nominal_cap=1.,hard_clearance=.9,braking_accel=.35)


def test_cancellation_never_returns_partial_envelope():
    points,field,e=scene()
    def cancelled():raise TimeoutError('test_budget')
    with pytest.raises(TimeoutError):build_envelope(points,field,legacy_cap=e.legacy_cap,nominal_cap=1.,hard_clearance=.9,braking_accel=.35,check_budget=cancelled)


class StraightGenerator:
    def generate(self,params,**ctx):
        return [(STRAIGHT,[(i*.25,0.) for i in range(17)],0.,False)]


def plan(enabled):
    p=TrajectoryPlannerParams(adaptive_candidates_enabled=True,route_subgoals_enabled=True,
        speed_envelope_enabled=enabled,adaptive_proposals=0,adaptive_refinements=0,
        adaptive_horizon_enabled=False,horizon_m=4.,forward_speed_mps=1.,hard_clearance_m=.9,
        route_lookahead_min_m=4.,route_lookahead_max_m=4.)
    return LocalTrajectoryPlanner(p,generator=StraightGenerator(),compute_clock=lambda:0.).plan(
        (0.,0.,-2.),0.,(10.,0.),[(0.,0.),(10.,0.)],DistanceField([(3.8,1.)]),
        known_free_query=lambda x,y:True)


def test_planner_opt_in_preserves_same_checked_path_and_deadline_fallback(monkeypatch):
    baseline=plan(False)
    enhanced=plan(True)
    assert baseline.selected.points == enhanced.selected.points
    assert enhanced.speed_envelope_status == 'active'
    assert enhanced.speed_limit_mps > baseline.speed_limit_mps
    import planners.path_speed_envelope as module
    def fail(*a,**k):raise _PlanningDeadline()
    monkeypatch.setattr(module,'build_envelope',fail)
    fallback=plan(True)
    assert fallback.selected is not None and not fallback.budget_exhausted
    assert fallback.speed_envelope is None
    assert fallback.speed_limit_mps == baseline.speed_limit_mps
    assert fallback.speed_envelope_status == 'budget_fallback_legacy'


def test_invalid_configuration_cannot_silently_activate_profile():
    with pytest.raises(ValueError):TrajectoryPlannerParams(speed_envelope_enabled=True)
    assert not TrajectoryPlannerParams().speed_envelope_enabled


def test_failure_after_geometry_check_cannot_publish_a_partial_enhancement(monkeypatch):
    import planners.path_speed_envelope as module
    baseline=plan(False)
    def failed_cap(*a,**k):raise RuntimeError('injected_cap_failure')
    monkeypatch.setattr(module,'cap_at_position',failed_cap)
    fallback=plan(True)
    assert fallback.selected is not None
    assert fallback.speed_envelope is None
    assert fallback.speed_limit_mps == baseline.speed_limit_mps
    assert fallback.speed_envelope_status == 'invalid_fallback_legacy'

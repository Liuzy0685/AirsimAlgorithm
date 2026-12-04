import copy
import math
from types import SimpleNamespace

import pytest

from mapping.distance_field import DistanceField
from planners.route_preview import (
    observed_preview, preview_candidates, smooth_corners, evaluate_preview_route,
)
from planners.route_time_shadow import compare_local_routes, RouteTimeShadowObserver


FREE = lambda x,y: True


def test_long_preview_preserves_corner_and_short_execution_target():
    route = [(0,0),(4,0),(4,8)]
    report = compare_local_routes((0,0),(2,0),0.,DistanceField(),FREE,
        reference_route=route,clock=lambda: 0.)
    assert report['status'] == 'compared'
    assert report['execution_target_xy'] == (2,0)
    assert report['preview_target_xy'] == (4,4)
    assert report['preview_arc_length_m'] == pytest.approx(8.)
    assert (4.,0.) in report['routes']['reference']
    for points in report['routes'].values():
        assert points[0] == (0,0) and points[-1] == (4,4)


def test_unknown_and_blocked_prefixes_stop_before_the_bad_segment():
    route = [(0,0),(10,0)]
    points,reason = observed_preview((0,0),route,0.,DistanceField(),lambda x,y: x<5)
    assert reason == 'map_unknown' and points[-1][0] < 5
    points,reason = observed_preview((0,0),route,0.,DistanceField([(6,0)]),FREE)
    assert reason == 'route_blocked' and points[-1][0] <= 5.1
    assert all(DistanceField([(6,0)]).trajectory_clearances([a,b])[0] >= .9
               for a,b in zip(points,points[1:]))


def test_progress_does_not_jump_to_nearby_future_branch():
    route = [(0,0),(4,0),(4,1),(0,1)]
    points,reason = observed_preview((0,.1),route,0.,DistanceField(),FREE,horizon_m=3.)
    assert max(p[1] for p in points) <= .1
    assert points[-1][0] > 2.8
    assert points[-1][1] == 0.
    assert reason == 'horizon_or_route_end'


@pytest.mark.parametrize('progress', [-1.,100.,float('nan')])
def test_invalid_route_progress_is_rejected(progress):
    assert observed_preview((0,0),[(0,0),(8,0)],progress,DistanceField(),FREE)[0] == []


def test_smoothed_corner_is_rechecked_and_cannot_cut_through_an_obstacle():
    route = [(0,0),(4,0),(4,4)]
    field = DistanceField([(3.84,.16)])
    reference,_ = evaluate_preview_route(route,field,FREE,hard_clearance=.1)
    smooth,_ = evaluate_preview_route(smooth_corners(route),field,FREE,hard_clearance=.1)
    assert reference.complete
    assert not smooth.complete and smooth.reason == 'blocked'


def test_sampled_motion_profiles_obey_both_acceleration_limits():
    route = smooth_corners([(0,0),(4,0),(4,4)])
    estimate,detail = evaluate_preview_route(route,DistanceField(),FREE,initial_speed=.3)
    assert estimate.complete and detail['feasible']
    assert detail['max_speed_mps'] <= 1.+1e-9
    assert detail['max_lateral_accel_mps2'] <= .4+1e-9
    assert detail['max_longitudinal_accel_mps2'] <= .35+1e-9
    assert detail['initial_speed_mps'] == pytest.approx(.3)
    assert detail['end_speed_mps'] == 0.


def test_actual_initial_speed_is_not_silently_lowered_to_claim_feasibility():
    estimate,detail = evaluate_preview_route([(0,0),(1,0)],DistanceField(),FREE,initial_speed=2.)
    assert not estimate.complete and detail['reason'] == 'initial_braking_infeasible'


def test_observer_does_not_modify_route_guidance_or_selected_trajectory():
    result = SimpleNamespace(route_guidance=SimpleNamespace(valid=True,
        target_xy=(2,0),progress_m=0.),selected=SimpleNamespace(family='STRAIGHT'))
    before = copy.deepcopy(result)
    report = RouteTimeShadowObserver(clock=lambda: 0.).observe(result,(0,0),0.,
        DistanceField(),FREE,reference_route=[(0,0),(10,0)])
    assert report['preview_arc_length_m'] > 4
    assert report['execution_changed'] is False
    assert result == before


def test_reference_failure_does_not_waste_work_on_other_candidates():
    report = compare_local_routes((0,0),(4,0),0.,DistanceField([(0,0)]),FREE,
        clock=lambda: 0.)
    assert report['status'] == 'reference_unavailable'
    assert list(report['estimates']) == ['reference']
    assert report['recommended'] is None


def test_preview_reserves_distance_field_coverage_for_offset_and_braking():
    report = compare_local_routes((0,0),(2,0),0.,DistanceField(),FREE,
        reference_route=[(0,0),(12,0)],field_radius_m=10.,clock=lambda: 0.)
    cap = .9 + 1./(.35*2)
    assert report['preview_arc_length_m'] <= 10.-1.5-cap+1e-9
    for route in report['routes'].values():
        assert all(math.hypot(*p)+cap <= 10.+1e-9 for p in route)
    unavailable = compare_local_routes((0,0),(2,0),0.,DistanceField(),FREE,
        reference_route=[(0,0),(12,0)],field_radius_m=3.,clock=lambda: 0.)
    assert unavailable['status'] == 'preview_unavailable'
    assert unavailable['preview_stop_reason'] == 'insufficient_field_coverage'


def test_connector_cannot_consume_more_than_the_allowed_preview_length():
    points,reason = observed_preview((0,1.5),[(0,0),(4,0)],0.,DistanceField(),FREE,horizon_m=1.)
    assert points == [] and reason == 'preview_deviation'


def test_checked_forward_join_removes_artificial_projection_stop():
    points,_ = observed_preview((0,.1),[(0,0),(10,0)],0.,DistanceField(),FREE)
    assert points[1][0] >= .75
    estimate,detail = evaluate_preview_route(points,DistanceField(),FREE,initial_speed=.85)
    assert estimate.complete and detail['initial_speed_mps'] == pytest.approx(.85)


def test_projection_join_cannot_cross_a_thin_obstacle():
    field = DistanceField([(.35,.05)])
    points,_ = observed_preview((0,.1),[(0,0),(10,0)],0.,field,FREE,clearance=.02)
    assert all(field.trajectory_clearances([a,b])[0] >= .02 for a,b in zip(points,points[1:]))


def test_forward_join_length_respects_actual_braking_distance_without_lowering_speed():
    report = compare_local_routes((0,.35),(2,0),0.,DistanceField(),FREE,
        reference_route=[(0,0),(10,0)],initial_speed=1.,field_radius_m=10.,clock=lambda: 0.)
    assert report['status'] == 'compared'
    assert report['estimates']['reference']['motion_screen']['initial_speed_mps'] == pytest.approx(1.)
    assert report['routes']['reference'][1][0] >= 1.25


@pytest.mark.parametrize('initial_speed',[1.0001,1.01,1.05])
def test_small_initial_overspeed_is_braked_explicitly_and_not_relabelled(initial_speed):
    estimate,detail = evaluate_preview_route([(0,0),(6,0)],DistanceField(),FREE,initial_speed=initial_speed)
    assert estimate.complete
    assert detail['initial_speed_mps'] == pytest.approx(initial_speed)
    assert detail['nominal_speed_mps'] == 1.
    assert detail['initial_overspeed']
    assert detail['max_longitudinal_accel_mps2'] <= .35+1e-9


def test_initial_overspeed_cannot_ignore_near_obstacles():
    estimate,detail = evaluate_preview_route([(0,0),(6,0)],DistanceField([(0,1.0)]),FREE,initial_speed=1.05)
    assert not estimate.complete and detail['reason'] == 'initial_braking_infeasible'


def test_resampling_keeps_exact_common_endpoints_despite_rounding():
    from planners.route_preview import sample_polyline
    start,end = (38.182736,-23.927364),(41.871293,-29.281736)
    routes = [[start,end],[start,(39.827364,-25.192837),end]]
    for route in routes:
        sampled = sample_polyline(route)
        assert sampled[0] == start and sampled[-1] == end
        assert all(math.dist(a,b) <= .125+1e-9 for a,b in zip(sampled,sampled[1:]))

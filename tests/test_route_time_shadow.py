import copy
import math
from types import SimpleNamespace

import pytest

from mapping.distance_field import DistanceField
from planners.route_time_shadow import (
    compare_local_routes, propose_local_routes, RouteTimeShadowObserver,
)


def compare(field=None, known=lambda x, y: True):
    return compare_local_routes((0, 0), (4, 0), 0., field or DistanceField(),
                                known, budget_ms=20, clock=lambda: 0.)


def test_proposals_share_endpoints_and_offsets_have_consistent_sides():
    routes = propose_local_routes((0, 0), (4, 0))
    assert len(routes) == 5
    for points in routes.values():
        assert points[0] == (0, 0) and points[-1] == (4, 0)
    assert routes['left_1.5'][1][1] < 0
    assert routes['right_1.5'][1][1] > 0


def test_empty_observed_space_prefers_reference_over_unnecessary_detours():
    report = compare()
    assert report['status'] == 'compared'
    assert report['recommended'] == 'reference'
    assert report['estimated_saving_s'] == pytest.approx(0)
    assert not report['execution_changed']


def test_wall_parallel_route_can_favor_wider_longer_proposal():
    field = DistanceField([(x / 4, -.95) for x in range(-4, 21)])
    report = compare(field)
    assert report['status'] == 'compared'
    assert report['recommended'].startswith('right')
    winner = report['estimates'][report['recommended']]
    assert winner['distance_m'] > report['estimates']['reference']['distance_m']
    assert report['estimated_saving_s'] > 0


def test_unknown_shortcuts_and_blocked_detours_cannot_win():
    # Keep the direct corridor known; off-corridor proposals are unknown.
    report = compare(known=lambda x, y: abs(y) < .05)
    assert report['recommended'] == 'reference'
    assert all(not value['complete'] for key, value in report['estimates'].items()
               if key != 'reference')
    report = compare(DistanceField([(1.5, 1.0)]))
    assert not report['estimates']['right_1.5']['complete']


def test_unknown_reference_is_not_used_as_zero_cost_comparison():
    report = compare(known=lambda x, y: x < 2)
    assert report['status'] == 'reference_unavailable'
    assert report['recommended'] is None


def test_timeout_and_error_never_become_recommendations():
    ticks = iter([0., .1, .2])
    report = compare_local_routes((0, 0), (4, 0), 0., DistanceField(),
        lambda x, y: True, clock=lambda: next(ticks))
    assert report['status'] == 'budget_exhausted' and report['recommended'] is None
    def broken(*args):
        raise RuntimeError('sensor query failed')
    report = compare(known=broken)
    assert report['status'] == 'shadow_error' and report['recommended'] is None


def test_observer_throttles_and_does_not_mutate_the_production_result():
    clock = [0.]
    observer = RouteTimeShadowObserver(clock=lambda: clock[0])
    result = SimpleNamespace(route_guidance=SimpleNamespace(valid=True, target_xy=(4, 0)),
        selected=SimpleNamespace(family='STRAIGHT', points=[(0, 0), (1, 0)]))
    before = copy.deepcopy(result)
    args = (result, (0, 0), 0., DistanceField(), lambda x, y: True)
    assert observer.observe(*args)['status'] == 'compared'
    assert observer.observe(*args) is None
    assert result == before
    clock[0] = 1.1
    assert observer.observe(*args)['production_family'] == 'STRAIGHT'


@pytest.mark.parametrize('target', [(0, 0), (7, 0), (math.nan, 0)])
def test_generation_rejects_invalid_or_out_of_radius_targets(target):
    assert propose_local_routes((0, 0), target) == {}


def test_city_enables_shadow_only_and_default_stays_off():
    from pathlib import Path
    from flight_modes.automatic_mode import AutomaticMode
    from planners.local_trajectory_planner import TrajectoryPlannerParams
    from test_automatic_mode import _make_mock_session
    assert TrajectoryPlannerParams().route_time_shadow_enabled is False
    root = Path(__file__).resolve().parents[1]
    mode = AutomaticMode(_make_mock_session(), cli_overrides=dict(
        local_navigation_mode='trajectory',
        trajectory_config_path=str(root/'configs/city/modular_low_poly_city/trajectory_1.yaml')))
    assert mode._local_traj_worker._traj_config['route_time_shadow_enabled'] is True
    with pytest.raises(ValueError):
        TrajectoryPlannerParams(route_time_shadow_enabled='true')


def test_estimate_includes_initial_heading_cost():
    from planners.route_time_cost import estimate_route_time
    args = ([(0, 0), (4, 0)], DistanceField(), lambda x, y: True)
    aligned = estimate_route_time(*args, initial_yaw_rad=0.)
    turned = estimate_route_time(*args, initial_yaw_rad=math.pi / 2)
    assert turned.estimated_time_s - aligned.estimated_time_s == pytest.approx((math.pi / 2) / .65)

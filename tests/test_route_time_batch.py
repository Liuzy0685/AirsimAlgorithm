import math

import numpy as np
import pytest

from mapping.distance_field import DistanceField
from planners.route_time_cost import estimate_route_time
from planners.route_time_shadow import compare_local_routes


def test_batch_catches_between_sample_obstacles_and_zero_length_segments():
    field = DistanceField([(1., .2)])
    result = field.segment_clearances([[(0, 0), (2, 0)], [(1, 0), (1, 0)]])
    assert result == pytest.approx([.2, .2])
    assert math.isinf(DistanceField().segment_clearances([[(0, 0), (1, 0)]])[0])


def test_blocked_near_segment_is_never_raised_by_speed_saturation_cap():
    field = DistanceField([(1., .2), (1000., 1000.)])
    segments = [[(0, 0), (2, 0)], [(6, 0), (8, 0)]]
    assert field.segment_clearances(segments, cap_distance=2.) == pytest.approx([.2, 2.])


def test_randomized_batch_and_cap_match_scalar_continuous_geometry():
    rng = np.random.default_rng(31)
    field = DistanceField(rng.uniform(-15, 15, (1300, 2)).tolist())
    segments = rng.uniform(-10, 10, (77, 2, 2))
    scalar = [field.trajectory_clearances(pair)[0] for pair in segments]
    assert field.segment_clearances(segments) == pytest.approx(scalar, abs=1e-12)
    assert field.segment_clearances(segments, cap_distance=.9) == pytest.approx(
        np.minimum(scalar, .9), abs=1e-12)


@pytest.mark.parametrize('case', ['clear', 'wall', 'blocked', 'unknown', 'duplicates'])
def test_batched_estimate_preserves_complete_partial_cost_and_rejection(case):
    field = DistanceField([(x / 4, -.95) for x in range(-4, 21)] if case == 'wall'
                          else [(2, .1)] if case == 'blocked' else [])
    route = [(0, 0), (1, 1), (4, 0)]
    if case == 'duplicates':
        route.insert(1, (0, 0))
    known = lambda x, y: x < 2 if case == 'unknown' else True
    kwargs = dict(initial_yaw_rad=.5, sample_spacing=.125)
    scalar = estimate_route_time(route, field, known, **kwargs)
    batched = estimate_route_time(route, field, known, batch_clearance=True, **kwargs)
    assert (batched.complete, batched.reason, batched.start_xy, batched.goal_xy) == (
        scalar.complete, scalar.reason, scalar.start_xy, scalar.goal_xy)
    assert batched.known_distance_m == pytest.approx(scalar.known_distance_m, abs=1e-12)
    assert batched.estimated_time_s == pytest.approx(scalar.estimated_time_s, abs=1e-10)


def test_shadow_rankings_do_not_change_when_switching_clearance_backend():
    field = DistanceField([(x / 4, -.95) for x in range(-4, 21)])
    args = ((0, 0), (4, 0), 0., field, lambda x, y: True)
    scalar = compare_local_routes(*args, clock=lambda: 0., batch_clearance=False)
    batched = compare_local_routes(*args, clock=lambda: 0., batch_clearance=True)
    assert scalar['recommended'] == batched['recommended']
    assert scalar['recommended'].startswith('right')
    assert batched['estimated_saving_s'] == pytest.approx(scalar['estimated_saving_s'])


def test_batch_budget_cancels_without_returning_partial_clearance_array():
    def expired():
        raise TimeoutError('cancelled')
    with pytest.raises(TimeoutError):
        DistanceField([(0, 0)]).segment_clearances([[(0, 0), (1, 0)]], check_budget=expired)


@pytest.mark.parametrize('cap', [0., -1., float('nan'), float('inf')])
def test_invalid_caps_are_rejected(cap):
    with pytest.raises(ValueError):
        DistanceField().segment_clearances([[(0, 0), (1, 0)]], cap_distance=cap)

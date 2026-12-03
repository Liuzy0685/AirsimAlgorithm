import math
import pytest
from mapping.distance_field import DistanceField
from planners.route_time_cost import estimate_route_time, fastest_observed_route

def test_longer_wide_route_can_have_lower_estimated_time_than_wall_hugging_route():
    field = DistanceField([(x * 0.25, -1.0) for x in range(-4, 37)])
    short = estimate_route_time([(0, 0), (8, 0)], field, lambda x, y: True)
    wide = estimate_route_time([(0, 0), (0, 3), (8, 3), (8, 0)], field, lambda x, y: True)
    assert short.complete and wide.complete
    assert wide.known_distance_m > short.known_distance_m
    assert wide.estimated_time_s < short.estimated_time_s
    assert fastest_observed_route(dict(short=short, wide=wide)) == 'wide'

def test_unknown_suffix_cannot_win_by_appearing_to_have_zero_travel_time():
    field = DistanceField()
    partial = estimate_route_time([(0, 0), (8, 0)], field, lambda x, y: x < 2)
    complete = estimate_route_time([(0, 0), (0, 6), (8, 6), (8, 0)], field, lambda x, y: True)
    assert not partial.complete and partial.reason == 'map_unknown'
    assert partial.estimated_time_s < complete.estimated_time_s
    assert fastest_observed_route(dict(partial=partial, complete=complete)) == 'complete'
    assert fastest_observed_route(dict(partial=partial)) is None

def test_different_endpoints_and_zero_length_cannot_be_shortcuts():
    field = DistanceField()
    a = estimate_route_time([(0, 0), (8, 0)], field, lambda x, y: True)
    b = estimate_route_time([(0, 0), (1, 0)], field, lambda x, y: True)
    assert fastest_observed_route(dict(a=a, b=b)) is None
    assert not estimate_route_time([(0, 0), (0, 0)], field, lambda x, y: True).complete

@pytest.mark.parametrize('kind', ['blocked', 'invalid', 'budget'])
def test_offline_cost_rejects_unsafe_or_unbounded_inputs(kind):
    field = DistanceField([(1, 0)]) if kind == 'blocked' else DistanceField()
    route = [(0, 0), (3, 0)]
    if kind == 'invalid':
        route[1] = (math.nan, 0)
    if kind == 'budget':
        route[1] = (300, 0)
    assert not estimate_route_time(route, field, lambda x, y: True).complete

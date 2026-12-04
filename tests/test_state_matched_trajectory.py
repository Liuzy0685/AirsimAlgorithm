import math

import pytest

from mapping.distance_field import DistanceField
from mapping.occupancy_grid import OccupancyGridMap
from planners.state_matched_trajectory import (build_quintic,evaluate,derivative_controls,
    motion_bounds,certified_chords,validate_model,propose_state_matched)


def grid():
    value=OccupancyGridMap()
    value._origin=(0.,0.)
    value._log_odds={(x,y):-2. for x in range(-40,41) for y in range(-40,41)}
    return value


def test_matches_full_initial_velocity_vector_and_specified_acceleration():
    controls=build_quintic((.1,.2),(.7,.3),(6,1),12.,(.02,-.01))
    velocity=derivative_controls(controls,12.)
    acceleration=derivative_controls(velocity,12.)
    assert evaluate(controls,0.)==(.1,.2)
    assert evaluate(controls,1.)==(6.,1.)
    assert evaluate(velocity,0.)==pytest.approx((.7,.3),abs=1e-12)
    assert evaluate(acceleration,0.)==pytest.approx((.02,-.01),abs=1e-12)
    assert evaluate(velocity,1.)==pytest.approx((0,0),abs=1e-12)
    assert evaluate(acceleration,1.)==pytest.approx((0,0),abs=1e-12)


def test_two_segments_can_share_position_velocity_and_acceleration_at_join():
    join,velocity,acceleration=(3.,1.),(.4,.2),(.01,-.02)
    first=build_quintic((0,0),(.5,0),join,10.,terminal_velocity=velocity,
                        terminal_acceleration=acceleration)
    second=build_quintic(join,velocity,(6,2),10.,acceleration)
    for derivative in range(3):
        assert evaluate(first,1.)==pytest.approx(evaluate(second,0.),abs=1e-12)
        first=derivative_controls(first,10.)
        second=derivative_controls(second,10.)


def test_control_hull_bounds_cover_dense_velocity_and_acceleration_samples():
    controls=build_quintic((0,0),(.8,.1),(6,0),13.5)
    velocity=derivative_controls(controls,13.5)
    acceleration=derivative_controls(velocity,13.5)
    bounds=motion_bounds(controls,13.5)
    for i in range(1001):
        assert math.hypot(*evaluate(velocity,i/1000)) <= bounds['speed_mps']+1e-12
        assert math.hypot(*evaluate(acceleration,i/1000)) <= bounds['acceleration_mps2']+1e-12


def test_refined_hulls_tighten_bounds_without_underestimating_derivatives():
    controls=build_quintic((0,0),(0,0),(4,0),9.)
    coarse=motion_bounds(controls,9.)
    refined=motion_bounds(controls,9.,refinement_depth=4)
    assert coarse['speed_mps'] > 1 and refined['speed_mps'] < 1
    assert refined['acceleration_mps2'] < .35
    velocity=derivative_controls(controls,9.)
    acceleration=derivative_controls(velocity,9.)
    for i in range(1001):
        assert math.hypot(*evaluate(velocity,i/1000)) <= refined['speed_mps']+1e-12
        assert math.hypot(*evaluate(acceleration,i/1000)) <= refined['acceleration_mps2']+1e-12
    assert validate_model(controls,9.,grid(),DistanceField())['model_certificate_passed']


def test_free_scene_has_a_certified_candidate_without_dispatch_permission():
    report=propose_state_matched((0,0),(.8,.1),(6,0),grid(),DistanceField())
    assert report['selected'] is not None
    selected=report['trials'][report['selected']]
    assert selected['bounds']['speed_mps'] <= 1.+1e-9
    assert selected['bounds']['acceleration_mps2'] <= .35+1e-9
    assert selected['initial_velocity']==pytest.approx((.8,.1))
    assert selected['terminal_velocity']==pytest.approx((0,0))
    assert selected['model_certificate_passed'] and not selected['online_permission']
    assert report['execution_changed'] is False


def test_obstacle_between_endpoints_cannot_be_missed():
    controls=build_quintic((0,0),(.8,0),(6,0),13.5)
    report=validate_model(controls,13.5,grid(),DistanceField([(2.013,0)]))
    assert not report['model_certificate_passed']
    assert report['reason']=='braking_clearance_or_curve_deviation'


def test_curved_path_is_checked_between_samples_with_a_deviation_margin():
    controls=build_quintic((0,0),(.7,.2),(6,0),13.5)
    point=evaluate(controls,.371)
    report=validate_model(controls,13.5,grid(),DistanceField([point]))
    assert not report['model_certificate_passed']
    assert report['reason']=='braking_clearance_or_curve_deviation'


def test_unknown_body_tube_rejects_an_otherwise_clear_centerline():
    known=grid()
    known._log_odds.pop((4,1))
    report=validate_model(build_quintic((0,0),(.8,0),(6,0),13.5),13.5,known,DistanceField())
    assert not report['model_certificate_passed']
    assert report['reason']=='unknown_or_occupied_body_tube'


def test_missing_far_obstacles_cannot_be_assumed_free():
    report=validate_model(build_quintic((0,0),(.8,0),(6,0),13.5),13.5,grid(),DistanceField(),field_radius_m=3.)
    assert not report['model_certificate_passed']
    assert report['reason']=='outside_distance_field_coverage'


def test_actual_initial_overspeed_is_not_clamped_to_manufacture_a_candidate():
    report=propose_state_matched((0,0),(1.01,.2),(6,0),grid(),DistanceField())
    assert report['selected'] is None and not report['trials']
    assert report['reason']=='initial_speed_requires_separate_braking_component'


def test_curve_cover_is_complete_and_ordered():
    controls=build_quintic((0,0),(.7,.2),(6,0),13.5)
    leaves=certified_chords(controls)
    assert leaves[0]['interval'][0]==0 and leaves[-1]['interval'][1]==1
    for a,b in zip(leaves,leaves[1:]):
        assert a['interval'][1]==b['interval'][0]
        assert a['controls'][-1]==b['controls'][0]
    assert max(p['deviation_m'] for p in leaves) <= .02


@pytest.mark.parametrize('duration',[0,-1,float('nan'),100])
def test_invalid_duration_rejected(duration):
    with pytest.raises(ValueError):build_quintic((0,0),(.8,0),(6,0),duration)



def test_zero_boundary_flag_does_not_claim_measurement_or_assumption_provenance():
    report=validate_model(build_quintic((0,0),(0,0),(4,0),10.),10.,grid(),DistanceField())
    assert report['initial_acceleration_boundary_is_zero'] is True
    assert 'initial_acceleration_assumed_zero' not in report

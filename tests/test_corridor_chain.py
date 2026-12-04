import math
import pytest
from mapping.distance_field import DistanceField
from mapping.occupancy_grid import OccupancyGridMap
from planners.corridor_chain import compact_route, propose_corridor_chain
from planners.state_matched_trajectory import evaluate,derivative_controls,propose_state_matched


def grid():
    g=OccupancyGridMap()
    g._origin=(0.,0.)
    g._log_odds={(x,y):-2. for x in range(-40,41) for y in range(-40,41)}
    return g


def test_compaction_preserves_corner_and_reversal():
    assert compact_route([(0,0),(1,0),(2,0),(2,0),(2,2)]) == [(0,0),(2,0),(2,2)]
    assert compact_route([(0,0),(2,0),(1,0)]) == [(0,0),(2,0),(1,0)]


def test_l_chain_routes_around_obstacle_instead_of_cutting_corner():
    g=grid()
    f=DistanceField([(2.,2.)])
    direct=propose_state_matched((0,0),(0,0),(4,4),g,f,field_radius_m=20.)
    assert direct['selected'] is None
    r=propose_corridor_chain([(0,0),(4,0),(4,4)],(0,0),g,f,field_radius_m=20.)
    assert r['selected'] is not None
    t=r['trials'][r['selected']]
    assert len(t['segments']) == 2 and t['passed']
    assert not r['online_permission'] and not r['execution_changed']
    assert t['join_speed_mps'] > 0
    first,second=t['segments']
    a,b=first['controls'],second['controls']
    for derivative in range(3):
        assert evaluate(a,1.) == pytest.approx(evaluate(b,0.),abs=1e-10)
        a=derivative_controls(a,first['duration_s'])
        b=derivative_controls(b,second['duration_s'])


def test_obstacle_in_second_leg_rejects_whole_chain():
    r=propose_corridor_chain([(0,0),(4,0),(4,4)],(0,0),grid(),DistanceField([(4,2)]),field_radius_m=20.)
    assert r['selected'] is None
    assert all(not t['passed'] for t in r['trials'])


def test_later_leg_cannot_reset_sensor_coverage_center():
    r=propose_corridor_chain([(0,0),(4,0),(4,4)],(0,0),grid(),DistanceField(),field_radius_m=5.)
    assert r['selected'] is None
    assert any(t['reason']=='outside_original_distance_field_coverage' for t in r['trials'])


def test_unknown_in_later_leg_does_not_allow_partial_success():
    g=grid()
    g._log_odds.pop((8,4))
    r=propose_corridor_chain([(0,0),(4,0),(4,4)],(0,0),g,DistanceField(),field_radius_m=20.)
    assert r['selected'] is None


def test_actual_initial_velocity_and_acceleration_are_retained():
    r=propose_corridor_chain([(0,0),(4,0)],(.3,.05),grid(),DistanceField(),acceleration=(.01,.02))
    assert r['selected'] is not None
    s=r['trials'][r['selected']]['segments'][0]
    d=derivative_controls(s['controls'],s['duration_s'])
    assert evaluate(d,0.) == pytest.approx((.3,.05))
    assert evaluate(derivative_controls(d,s['duration_s']),0.) == pytest.approx((.01,.02))


def test_overspeed_is_not_clipped():
    r=propose_corridor_chain([(0,0),(4,0)],(1.1,0),grid(),DistanceField())
    assert r['selected'] is None and not r['trials']


@pytest.mark.parametrize('route',[[(0,0),(0,0)],[(0,0),(9,0)],[(0,0),(.01,0)],[(0,0),(math.nan,1)]])
def test_invalid_routes_rejected(route):
    with pytest.raises(ValueError): compact_route(route)


def test_shallow_prefix_proposal_never_removes_real_corner():
    from planners.corridor_chain import shallow_prefix_variant
    assert shallow_prefix_variant([(0,0),(1,0),(1,4)]) is None
    assert shallow_prefix_variant([(0,0),(1,.02),(4,0)]) == [(0.,0.),(4.,0.)]


def test_shallow_prefix_still_checks_obstacle_on_shortcut():
    r=propose_corridor_chain([(0,0),(1,.02),(4,0)],(0,0),grid(),DistanceField([(2,0)]))
    assert r['selected'] is None
    assert 'shallow_prefix' in r['routes']


def test_reversal_joins_have_zero_velocity_and_complete_checks():
    r=propose_corridor_chain([(0,0),(3,0),(1,0)],(0,0),grid(),DistanceField())
    assert r['selected'] is not None
    t=r['trials'][r['selected']]
    assert t['segments'][0]['terminal_velocity'] == pytest.approx((0,0))
    assert len(t['segments']) == 2


def test_identical_boundary_states_are_checked_only_once():
    straight=propose_corridor_chain([(0,0),(4,0)],(0,0),grid(),DistanceField())
    assert len(straight['trials']) == 1
    reversal=propose_corridor_chain([(0,0),(3,0),(1,0)],(0,0),grid(),DistanceField())
    assert len(reversal['trials']) == 1



def test_initial_acceleration_above_bound_is_not_replaced_with_zero():
    r=propose_corridor_chain([(0,0),(4,0)],(0,0),grid(),DistanceField(),acceleration=(.36,0.))
    assert r['selected'] is None and not r['trials']
    assert r['reason'] == 'initial_acceleration_exceeds_model_bound'



def test_replay_distinguishes_recorded_acceleration_from_explicit_counterfactual(monkeypatch):
    from pathlib import Path
    from scripts import analyze_corridor_chains as script
    monkeypatch.setattr(script,'read_snapshot',lambda path:dict(
        request=dict(velocity_xy=[0.,0.],acceleration_xy=[.5,0.]),limits={}))
    monkeypatch.setattr(script,'replay_snapshot',lambda *a,**k:dict(
        comparison=dict(routes=dict(reference=[(0.,0.),(4.,0.)])),source_code_changed=False))
    monkeypatch.setattr(script,'restore_snapshot',lambda data:(grid(),DistanceField()))
    measured=script.analyze(Path('fake.json'))
    assumed=script.analyze(Path('fake.json'),assume_zero_acceleration=True)
    assert measured['status'] == 'initial_acceleration_exceeds_model_bound'
    assert measured['initial_acceleration_assumed_zero'] is False
    assert assumed['status'] == 'candidate_found'
    assert assumed['acceleration_source'] == 'diagnostic_zero_override'
    assert assumed['recorded_acceleration_xy'] == [.5,0.]
    assert assumed['initial_acceleration_assumed_zero'] is True

import math
from types import SimpleNamespace as NS
import pytest
from test_city_alignment_lifecycle import city_mode


def setup_mode():
    mode=city_mode()
    mode._prefer_checked_motion_enabled=True
    mode._traj_cached_checked_route_version=1
    mode._traj_last_apply_time=1.
    mode._traj_cached_speed_limit=.8
    mode._traj_cached_family='RIGHT'
    mode._traj_force_replan=False
    mode._traj_cached_points=[(0.,0.),(.5,.1),(.9,.4),(1.1,.8),(1.,1.4),(.5,2.3),(0.,2.8)]
    mode._traj_route_guidance=NS(valid=True,route_version=1,target_xy=(0.,3.))
    return mode,NS(position_ned_m=(0.,0.,-2.),yaw_rad=0.)


def test_fresh_admitted_forward_progress_keeps_original_command_and_path():
    mode,state=setup_mode()
    previous=list(mode._traj_cached_points)
    assert mode._navigation_heading_alignment_command(state,(72.,-62.,-2.),1.1,
        translation_command=(.5,.2)) == (False,False,None)
    assert mode._traj_cached_points==previous
    assert not mode._runtime_heading_alignment_active
    assert not mode._traj_force_replan
    assert mode._checked_motion_continued_frames==1


@pytest.mark.parametrize('fault',['stale','wrong_version','off_path','no_progress','reverse','short','zero_command','non_trajectory','terminal','yaw_disabled'])
def test_missing_admission_condition_preserves_in_place_direction_guard(fault):
    mode,state=setup_mode()
    command=(.5,.2);mission=(72.,-62.,-2.)
    if fault=='stale':mode._traj_last_apply_time=.8
    if fault=='wrong_version':mode._traj_cached_checked_route_version=0
    if fault=='off_path':state.position_ned_m=(.4,-.4,-2.)
    if fault=='no_progress':mode._traj_cached_points=[(0.,0.),(.5,0.),(2.,0.)]
    if fault=='reverse':mode._traj_cached_family='REVERSE_RIGHT'
    if fault=='short':mode._traj_cached_points=[(0.,0.),(.1,.1),(.2,.2)]
    if fault=='zero_command':command=(0.,0.)
    if fault=='non_trajectory':command=None
    if fault=='terminal':mission=(0.,2.,-2.)
    if fault=='yaw_disabled':mode._trajectory_yaw_enabled=False
    active,complete,rate=mode._navigation_heading_alignment_command(state,mission,1.1,translation_command=command)
    assert active and not complete and rate!=0.
    assert mode._traj_cached_points==[]


def test_default_disabled_policy_matches_old_turn_and_active_turn_still_finishes():
    mode,state=setup_mode();mode._prefer_checked_motion_enabled=False
    assert mode._navigation_heading_alignment_command(state,(72.,-62.,-2.),1.1,translation_command=(.5,.2))[0]
    mode._prefer_checked_motion_enabled=True
    assert mode._navigation_heading_alignment_command(state,(72.,-62.,-2.),1.2,translation_command=(.5,.2))[0]
    state.yaw_rad=math.pi/2
    active,completed,rate=mode._navigation_heading_alignment_command(state,(72.,-62.,-2.),1.3,translation_command=(.5,.2))
    assert not active and completed and rate==0.


def test_no_turn_is_counted_as_avoided_when_original_policy_already_allows_motion():
    mode,state=setup_mode()
    mode._traj_route_guidance.target_xy=(3.,0.)
    mode._traj_cached_points=[(0.,0.),(1.,0.),(3.,0.)]
    assert not mode._can_keep_checked_motion(state,(72.,-62.,-2.),1.1,(.5,0.))
    assert mode._navigation_heading_alignment_command(state,(72.,-62.,-2.),1.1,translation_command=(.5,0.)) == (False,False,None)
    assert mode._traj_cached_points



def test_unvalidated_experiment_combination_is_rejected_before_flight():
    from pathlib import Path
    from flight_modes.automatic_mode import AutomaticMode
    from test_automatic_mode import _make_mock_session
    with pytest.raises(ValueError,match='evaluated separately'):
        AutomaticMode(_make_mock_session(),cli_overrides=dict(local_navigation_mode='trajectory',
            trajectory_config_path=str(Path(__file__).resolve().parents[1]/'configs/city/modular_low_poly_city/trajectory_1.yaml'),
            trajectory_prefer_checked_motion=True,trajectory_speed_envelope_enabled=True))

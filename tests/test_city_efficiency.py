import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest
import yaml
from flight_modes.automatic_mode import AutomaticMode,_build_trajectory_params
from planners.local_trajectory_planner import LocalTrajectoryPlanner,_candidate_is_narrow_passage
from planners.trajectory_tracker import TrajectoryTracker
from mapping.distance_field import DistanceField
from test_automatic_mode import _make_mock_session


def params():
    root=Path(__file__).resolve().parents[1]
    p=_build_trajectory_params(yaml.safe_load((root/'configs/city/modular_low_poly_city/trajectory_1.yaml').read_text(encoding='utf-8')))
    return replace(p,max_compute_ms=200)


def wall(y):return [(float(x),y) for x in np.arange(-5,11,.2)]


@pytest.mark.parametrize('yaw',[0.,math.pi/2,-math.pi/2,math.pi])
def test_one_wall_cannot_count_as_two_corridor_sides(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    points=[(x*c-y*s,x*s+y*c) for x,y in wall(-1.2)]
    field=DistanceField(points)
    straight=NS(valid=True,min_clearance_m=1.2)
    assert not _candidate_is_narrow_passage(straight,(0,0,-2),yaw,field,params())


def test_real_two_wall_corridor_retains_centered_straight_protection():
    field=DistanceField(wall(-1.3)+wall(1.3))
    result=LocalTrajectoryPlanner(params()).plan((0,0,-2),0,(10,0),[(0,0),(10,0)],field,
        known_free_query=lambda x,y:True,global_path_version=1)
    assert result.narrow_passage_active and result.selected.family=='STRAIGHT'


@pytest.mark.parametrize('yaw',[float('nan'),float('inf')])
def test_invalid_heading_cannot_certify_a_corridor_side(yaw):
    assert math.isinf(DistanceField(wall(-1.2)).lateral_probe_distance(0,0,yaw,-1,1.))


@pytest.mark.parametrize('side',[-1,1])
def test_efficiency_choice_gently_opens_space_without_increasing_braking_cap(side):
    p=params();field=DistanceField(wall(side*1.2))
    def plan(p):return LocalTrajectoryPlanner(p).plan((0,0,-2),0,(10,0),[(0,0),(10,0)],field,
        known_free_query=lambda x,y:True,global_path_version=1)
    old=plan(replace(p,weights=dict(p.weights,traversal_efficiency=0.)))
    new=plan(p)
    assert old.selected.family=='STRAIGHT'
    assert new.selected.curvature*side<0
    assert new.selected.mean_clearance_m>old.selected.mean_clearance_m
    assert new.selected.min_clearance_m>=p.hard_clearance_m
    assert new.speed_limit_mps==pytest.approx(old.speed_limit_mps)
    braking=math.sqrt(2*p.adaptive_braking_accel_mps2*(new.selected.min_clearance_m-p.hard_clearance_m))
    assert new.speed_limit_mps<=braking+1e-9
    assert math.hypot(new.command_vx,new.command_vy)<=new.speed_limit_mps+1e-9


def test_open_straight_route_does_not_gain_an_unnecessary_detour():
    result=LocalTrajectoryPlanner(params()).plan((0,0,-2),0,(10,0),[(0,0),(10,0)],DistanceField(),
        known_free_query=lambda x,y:True,global_path_version=1)
    assert result.selected.family=='STRAIGHT' and result.selected.traversal_efficiency>0


@pytest.mark.parametrize('angle,expected',[(-45,False),(45,False),(-65,True),(65,True),(180,True)])
def test_city_turn_trigger_preserves_large_turn_guard(angle,expected):
    root=Path(__file__).resolve().parents[1]
    mode=AutomaticMode(_make_mock_session(),cli_overrides=dict(local_navigation_mode='trajectory',
        trajectory_config_path=str(root/'configs/city/modular_low_poly_city/trajectory_1.yaml')))
    a=math.radians(angle);goal=(2*math.cos(a),2*math.sin(a),-2.)
    mode._traj_global_path_version=1
    mode._traj_route_guidance=NS(valid=True,route_version=1,target_xy=goal[:2])
    mode._traj_cached_points=[(0.,0.),goal[:2]]
    active,complete,rate=mode._navigation_heading_alignment_command(NS(position_ned_m=(0,0,-2),yaw_rad=0.),goal,1.)
    assert active==expected and not complete
    if expected:assert rate!=0
    else:
        assert rate is None and mode._traj_cached_points
        result=LocalTrajectoryPlanner(params()).plan((0,0,-2),0,goal[:2],[(0,0),goal[:2]],DistanceField(),
            known_free_query=lambda x,y:True,global_path_version=1)
        assert result.selected
        cmd=TrajectoryTracker(forward_speed_mps=1.,lateral_speed_mps=.6).compute_command(
            result.selected.points,(0,0,-2),0.,speed_limit_mps=result.speed_limit_mps)
        assert math.hypot(cmd.vx,cmd.vy)>.1


def test_efficiency_cannot_make_an_unsafe_start_executable():
    result=LocalTrajectoryPlanner(params()).plan((0,0,-2),0,(10,0),[(0,0),(10,0)],DistanceField(wall(-.5)),
        known_free_query=lambda x,y:True,global_path_version=1)
    assert result.selected is None

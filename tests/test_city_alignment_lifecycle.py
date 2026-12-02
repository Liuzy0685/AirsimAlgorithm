"""Multi-tick regressions for the 2026-12-02 city takeoff yaw deadlock.

Exercises the navigation dispatch entry point, not only its inner yaw helper.
Kinematic integration is not an AirSim flight acceptance result.
"""
import math
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from flight_modes.automatic_mode import AutomaticMode
from mapping.distance_field import DistanceField
from planners.local_trajectory_planner import LocalTrajectoryPlanner
from planners.trajectory_tracker import TrajectoryTracker
from test_automatic_mode import _make_mock_session


def city_mode():
    root = Path(__file__).resolve().parents[1]
    mode = AutomaticMode(_make_mock_session(), cli_overrides=dict(
        local_navigation_mode='trajectory',
        trajectory_config_path=str(root/'configs/city/modular_low_poly_city/trajectory_1.yaml')))
    mode._traj_global_path_version = 1
    return mode


@pytest.mark.parametrize('angle', [-40.6, 40.6, 65., 180.])
def test_alignment_continues_with_empty_cache_then_replans_and_moves(angle):
    mode = city_mode()
    # Exercise the historical 40-degree deadlock boundary independently of
    # the city's configurable trigger policy.
    mode._runtime_heading_alignment_trigger_rad=math.radians(40.)
    planner = LocalTrajectoryPlanner(mode._traj_params)
    theta = math.radians(angle)
    goal = (10*math.cos(theta), 10*math.sin(theta), -2.)
    state = NS(position_ned_m=(0., 0., -2.), yaw_rad=0.)
    route = [(0., 0.), goal[:2]]
    # Reproduce the observed 0.5m known-free startup prefix.
    mode._traj_route_guidance = NS(valid=True, route_version=1,
        target_xy=(.5*math.cos(theta), .5*math.sin(theta)))
    mode._traj_cached_points = [(0.,0.), mode._traj_route_guidance.target_xy]
    turns = 0
    for step in range(300):
        active, completed, rate = mode._navigation_heading_alignment_command(
            state, goal, step*.05)
        if completed:
            assert not active and rate == 0. and mode._traj_force_replan
            assert not mode._runtime_heading_alignment_active
            break
        assert active and not completed and rate != 0.
        # No local planning occurs while yaw alignment is active. Its own
        # deliberate invalidation must not prevent the NEXT control tick.
        assert mode._traj_cached_points == []
        state.yaw_rad += rate*.05
        turns += 1
    else:
        pytest.fail('Yaw alignment never completed')
    assert turns > 1
    plan = planner.plan(state.position_ned_m, state.yaw_rad, goal[:2], route,
        DistanceField(), known_free_query=lambda x,y:True, global_path_version=1)
    assert plan.selected and plan.route_guidance.valid
    mode._traj_route_guidance = plan.route_guidance
    mode._traj_cached_points = list(plan.selected.points)
    assert mode._navigation_heading_alignment_command(state, goal, 16.) == (False,False,None)
    command = TrajectoryTracker().compute_command(plan.selected.points,
        state.position_ned_m, state.yaw_rad, speed_limit_mps=plan.speed_limit_mps)
    world = (command.vx*math.cos(state.yaw_rad)-command.vy*math.sin(state.yaw_rad),
             command.vx*math.sin(state.yaw_rad)+command.vy*math.cos(state.yaw_rad))
    assert math.hypot(*world) > .1
    assert world[0]*goal[0]+world[1]*goal[1] > 0.


@pytest.mark.parametrize('withdrawal', ['missing', 'invalid', 'obsolete'])
def test_withdrawn_route_cancels_turn_and_unblocks_planning(withdrawal):
    mode = city_mode()
    mode._runtime_heading_alignment_active = True
    mode._runtime_heading_alignment_started_mono = 1.
    mode._traj_cached_points = []
    mode._traj_route_guidance = (None if withdrawal == 'missing' else
        NS(valid=withdrawal!='invalid',route_version=0 if withdrawal=='obsolete' else 1))
    state = NS(position_ned_m=(0.,0.,-2.), yaw_rad=0.)
    assert mode._navigation_heading_alignment_command(state,(72.,-62.,-2.),2.) == (False,True,0.)
    assert not mode._runtime_heading_alignment_active
    assert mode._runtime_heading_alignment_started_mono is None
    assert mode._traj_force_replan
    assert mode._navigation_heading_alignment_command(state,(72.,-62.,-2.),3.) == (False,False,None)


def test_route_without_feasible_translation_does_not_start_new_turn():
    mode = city_mode()
    mode._traj_route_guidance = NS(valid=True, route_version=1, target_xy=(0.,-1.))
    mode._traj_cached_points = []
    assert mode._navigation_heading_alignment_command(
        NS(position_ned_m=(0.,0.,-2.),yaw_rad=0.),(72.,-62.,-2.),1.) == (False,False,None)
    assert not mode._runtime_heading_alignment_active


def test_legacy_mode_still_uses_final_goal_heading_guard():
    mode = city_mode()
    mode._traj_params.route_subgoals_enabled = False
    active, completed, rate = mode._navigation_heading_alignment_command(
        NS(position_ned_m=(0.,0.,-2.),yaw_rad=0.),(-5.,0.,-2.),1.)
    assert active and not completed and rate != 0.

from dataclasses import replace
import math
import pytest
from planners.cbmba_astar import CbmbaAStarPlanner,CbmbaParams,_vec3_to_cell


def planner(enabled):
    p=CbmbaAStarPlanner(CbmbaParams(horizontal_only=True,exact_start_connector=enabled,
        line_of_sight_inflation=0.,resolution=.75,wall_penalty_radius=0,max_planning_time_ms=500))
    p._compute_origin=lambda *args:[0.,0.,0.]
    return p


def obstacle():return dict(position=[0.,0.,0.],footprint_half_extents=[.25,.25,.25],type='map')


def test_exact_start_is_connected_without_clearing_occupied_voxel_or_moving_the_vehicle():
    start=[1.4,0.,0.];goal=[6.,0.,0.];obs=[obstacle()]
    old=planner(False);before=old.plan_with_result(obs,start,goal)
    new=planner(True);after=new.plan_with_result(obs,start,goal)
    assert not before.success and before.failure_reason=='start_occupied'
    assert after.success and after.path_world[0]==start and after.path_world[-1]==goal
    key=_vec3_to_cell(start,new.last_origin,new.params.resolution).key()
    assert key in new._grid and old._grid==new._grid
    assert len(after.start_connector)==2
    assert after.start_connector[0]==start
    assert 0<math.dist(*after.start_connector)<=2.
    assert new._continuous_connector_clear(*after.start_connector,obs,new.params)
    assert _vec3_to_cell(after.start_connector[1],new.last_origin,new.params.resolution).key() not in new._grid


@pytest.mark.parametrize('start',[[0,0,0],[.9,0,0],[1.,0,0]])
def test_true_or_boundary_collision_cannot_be_escaped_by_relabeling_start(start):
    p=planner(True);result=p.plan_with_result([obstacle()],start,[6,0,0])
    assert not result.success and not result.start_connector


def test_short_connector_never_crosses_a_padded_wall():
    p=planner(True)
    obs=[dict(position=[2.,0.,0.],footprint_half_extents=[.1,5.,.1],type='map')]
    assert not p._continuous_connector_clear([0,0,0],[4,0,0],obs,p.params)
    assert not p._continuous_connector_clear([4,0,0],[0,0,0],obs,p.params)


def test_goal_inside_obstacle_is_still_rejected():
    p=planner(True);result=p.plan_with_result([obstacle()],[6,0,0],[0,0,0])
    assert not result.success and result.failure_reason=='goal_occupied'


def test_radius_is_bounded_and_legacy_default_is_disabled():
    assert not CbmbaParams().exact_start_connector
    p=planner(True);p.params=replace(p.params,start_connector_radius_m=100.)
    result=p.plan_with_result([obstacle()],[1.4,0,0],[6,0,0])
    assert not result.success and not result.start_connector


def test_city_flag_reaches_global_worker_and_failed_trial_controls_are_restored():
    from pathlib import Path
    from flight_modes.automatic_mode import AutomaticMode
    from test_automatic_mode import _make_mock_session
    root=Path(__file__).resolve().parents[1]
    mode=AutomaticMode(_make_mock_session(),cli_overrides=dict(local_navigation_mode='trajectory',
        trajectory_config_path=str(root/'configs/city/modular_low_poly_city/trajectory_1.yaml')))
    assert mode._global_planner_worker._planner_config['exact_start_connector'] is True
    assert mode._runtime_heading_alignment_trigger_rad==pytest.approx(math.radians(60.))
    assert mode._traj_params.weights['traversal_efficiency']==10.

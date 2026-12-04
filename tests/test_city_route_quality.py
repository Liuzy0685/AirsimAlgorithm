"""Long-shortcut, search-edge and legacy reverse-state regressions."""
import math
from dataclasses import replace
import pytest
from mapping.distance_field import DistanceField
from planners.cbmba_astar import CbmbaAStarPlanner,CbmbaParams,_Cell
from planners.local_trajectory_planner import LocalTrajectoryPlanner,TrajectoryPlannerParams


def planner():
    p=CbmbaAStarPlanner(CbmbaParams(horizontal_only=True,resolution=1.,line_of_sight_inflation=0.))
    p.last_origin=[0.,0.,0.]
    return p


@pytest.mark.parametrize('wall_x',[2,7,12,47,92])
def test_long_shortcut_cannot_skip_thin_wall_between_fixed_samples(wall_x):
    p=planner();p._grid={_Cell(wall_x,0,0).key()}
    assert not p._has_line_of_sight([0,0,0],[100,0,0],p.params)
    assert not p._has_line_of_sight([100,0,0],[0,0,0],p.params)


def test_diagonal_corner_touch_and_boundary_line_are_not_free_space():
    p=planner();p._grid={_Cell(1,0,0).key()}
    assert not p._has_line_of_sight([0,0,0],[1,1,0],p.params)
    assert not p._has_line_of_sight([.5,-2,0],[.5,2,0],p.params)


def test_clear_long_route_can_still_be_compacted():
    p=planner();p._grid=set()
    assert p._smooth_path([[0,0,0],[50,10,0],[100,0,0]],p.params)==[[0,0,0],[100,0,0]]


def test_long_search_steps_cannot_jump_across_wall():
    p=planner()
    p.params=replace(p.params,adaptive_long_step_cells=4,max_search_nodes=10000,max_planning_time_ms=1000.)
    p._grid={_Cell(3,y,0).key() for y in range(-2,3)}
    p._corridor_start=[0,0,0];p._corridor_end=[6,0,0]
    path,_=p._run_astar_with_stats(_Cell(0,0,0),[_Cell(6,0,0)],10000,p.params)
    assert path
    points=[[c.x,c.y,c.z] for c in path]
    assert any(abs(c.y)>=3 for c in path)
    assert all(p._has_line_of_sight(a,b,p.params) for a,b in zip(points,points[1:]))


def test_expired_legacy_reverse_hold_cannot_suppress_valid_route_candidates():
    p=TrajectoryPlannerParams(route_subgoals_enabled=True,adaptive_candidates_enabled=True,
        max_compute_ms=200,narrow_passage_enabled=False,narrow_passage_hold_enabled=False)
    planner=LocalTrajectoryPlanner(p,clock=lambda:100.)
    planner._route_memory_version=1
    planner._memory.previous_family='REVERSE_LEFT'
    planner._memory.previous_score=0.
    planner._memory.current_family_held_since=0.
    planner._memory.reverse_hold_started_at=0.
    planner._memory.reverse_hold_start_position=(0.,0.)
    result=planner.plan((0.,0.,-2.),0.,(10.,0.),[(0.,0.),(10.,0.)],DistanceField([(3.1,0.)]),
        known_free_query=lambda x,y:True,global_path_version=1)
    assert result.route_guidance.valid
    assert result.valid_count>0 and result.selected is not None
    assert not result.selected.is_reverse


def test_progress_already_flown_is_not_counted_as_a_new_route_improvement():
    from flight_modes.automatic_mode import AutomaticMode
    from test_trajectory_phase_c3r import TestNoDuplicateInitial
    from types import SimpleNamespace as NS
    mode=TestNoDuplicateInitial()._auto()
    old=[[0,0,-2],[100,0,-2]]
    new=[[80,0,-2],[100,20,-2],[100,0,-2]]
    mode._traj_global_path=old
    mode._traj_global_path_version=1
    mode._traj_params.route_subgoals_enabled=True
    mode._traj_route_guidance=NS(route_version=1,remaining_m=20.)
    mode._path_length_xy=AutomaticMode._path_length_xy.__get__(mode)
    mode._global_planner_worker.get_latest_result=lambda:dict(request_id=1,success=True,
        path_world=new,planning_time_ms=1.,nodes_expanded=1)
    mode._tick_global_replan(NS(position_ned_m=[80,0,-2]),(100,0,-2),[],10.)
    assert mode._traj_global_path==old
    assert mode._traj_global_path_version==1

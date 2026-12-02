"""Geometric detour, map failure, and live planner integration regressions."""
import math
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest
import yaml
from mapping.distance_field import DistanceField
from planners.route_subgoals import RouteSubgoalSelector
from planners.local_trajectory_planner import LocalTrajectoryPlanner, TrajectoryPlannerParams
from flight_modes.automatic_mode import AutomaticMode, _build_trajectory_params
from planners.cbmba_astar import CbmbaAStarPlanner, CbmbaParams, _Cell


def select(selector, pos=(0,0,-2), route=((0,0),(6,0),(6,-8)), goal=(6,-8), version=1,
           obstacles=(), known=lambda x,y:True, **kw):
    return selector.select(pos, route, goal, version, DistanceField(list(obstacles)), known,
                           clearance=.9, lookahead=4, max_deviation=2, **kw)


def test_street_detour_aims_forward_before_left_turn():
    selector=RouteSubgoalSelector()
    first=select(selector)
    assert first.valid and first.target_xy==(4,0) and not first.terminal_visible
    previous=0
    for x in np.arange(.5,6.1,.5):
        guide=select(selector,pos=(float(x),0,-2))
        assert guide.valid and guide.progress_m>=previous
        previous=guide.progress_m
    assert guide.target_xy[1]<0 and guide.remaining_m==pytest.approx(8)
    assert not guide.terminal_visible


def test_needed_corner_survives_shortcut_clearance_check():
    # Wall below the forward street: route turns left only beyond its end.
    wall=[(x,-1) for x in np.arange(0,5.1,.1)]
    guide=select(RouteSubgoalSelector(),pos=(3,0,-2),route=((3,0),(6,0),(6,-8)),obstacles=wall)
    assert guide.valid and guide.target_xy==(6,0)
    assert (6,0) in guide.keypoints and len(guide.keypoints)>2
    # The apparently attractive diagonal is actually blocked.
    assert DistanceField(wall).trajectory_clearances([(3,0),guide.keypoints[-1]])[0]<.9


def test_unknown_prefix_is_not_shortcut_or_free_space():
    guide=select(RouteSubgoalSelector(),known=lambda x,y:x<=1.01)
    assert guide.valid and guide.target_xy[0]<=1.01
    missing=select(RouteSubgoalSelector(),known=None)
    assert not missing.valid


def test_obstacle_between_samples_is_detected_and_requests_replan():
    guide=select(RouteSubgoalSelector(),obstacles=[(1.13,0)])
    assert not guide.valid and guide.reason=='route_blocked' and guide.replan_required


def test_no_jump_to_nearby_later_branch_of_u_route():
    route=((0,0),(8,0),(8,2),(0,2))
    selector=RouteSubgoalSelector()
    a=select(selector,route=route,goal=(0,2))
    b=select(selector,pos=(0,1.8,-2),route=route,goal=(0,2))
    assert a.valid and b.progress_m<3
    assert not b.terminal_visible


def test_tracking_jump_and_route_endpoint_mismatch_fail_closed():
    selector=RouteSubgoalSelector();select(selector)
    bad=select(selector,pos=(20,0,-2))
    assert not bad.valid and bad.reason=='tracking_deviation' and bad.replan_required
    bad=select(RouteSubgoalSelector(),goal=(40,40))
    assert bad.reason=='route_endpoint_mismatch'


def test_new_obstacle_rechecks_same_version_and_new_route_recovers():
    selector=RouteSubgoalSelector()
    assert select(selector).valid
    assert not select(selector,obstacles=[(2,0)]).valid
    new=select(selector,route=((0,0),(0,4),(6,4),(6,-8)),version=2)
    assert new.valid and new.target_xy==(0,4) and new.progress_m==0


def test_terminal_requires_remaining_route_and_checked_direct_visibility():
    selector=RouteSubgoalSelector()
    guide=select(selector,route=((0,0),(3,0)),goal=(3,0))
    assert guide.terminal_visible and guide.target_xy==(3,0)
    blocked=select(RouteSubgoalSelector(),route=((0,0),(3,0)),goal=(3,0),obstacles=[(2,0)])
    assert not blocked.terminal_visible


@pytest.mark.parametrize('route',[[],[(0,0)],[(0,0),(float('nan'),1)],[(0,0)]*1025])
def test_malformed_or_unbounded_routes_rejected(route):
    assert not select(RouteSubgoalSelector(),route=route).valid


def params(**kw):
    return replace(TrajectoryPlannerParams(route_subgoals_enabled=True,
        adaptive_candidates_enabled=True,max_compute_ms=200.,
        narrow_passage_enabled=False,narrow_passage_hold_enabled=False),**kw)


def test_candidate_generation_and_scores_follow_subgoal_even_when_final_goal_is_behind():
    planner=LocalTrajectoryPlanner(params())
    result=planner.plan((0,0,-2),0,(-6,8),[(0,0),(6,0),(6,8),(-6,8)],
                        DistanceField(),known_free_query=lambda x,y:True,global_path_version=1)
    assert result.selected and result.route_guidance.target_xy[0]>0
    assert result.route_guidance.target_xy[1]==0
    assert result.selected.goal_heading_alignment>.99
    assert result.selected.points[-1][0]>0


def test_route_unavailable_never_falls_back_to_direct_goal():
    result=LocalTrajectoryPlanner(params()).plan((0,0,-2),0,(10,0),[],DistanceField(),
                                                known_free_query=lambda x,y:True)
    assert result.selected is None and result.route_guidance.replan_required
    assert result.fallback_reason=='route_unavailable'


def test_candidate_cannot_run_beyond_observed_prefix():
    result=LocalTrajectoryPlanner(params()).plan((0,0,-2),0,(10,0),[(0,0),(10,0)],
        DistanceField(),known_free_query=lambda x,y:x<1.05)
    assert result.route_guidance.valid
    assert result.selected and max(p[0] for p in result.selected.points)<1.05


def test_selector_work_is_inside_compute_budget():
    clock=[0.]
    def tick():clock[0]+=.002;return clock[0]
    result=LocalTrajectoryPlanner(params(max_compute_ms=5),compute_clock=tick).plan(
        (0,0,-2),0,(10,0),[(0,0),(10,0)],DistanceField(),known_free_query=lambda x,y:True)
    assert result.selected is None and result.budget_exhausted
    assert result.fallback_reason=='route_budget_exhausted'


@pytest.mark.parametrize('override',[dict(route_subgoals_enabled='true'),
    dict(route_lookahead_max_m=0),dict(route_lookahead_time_s=float('nan')),
    dict(route_lookahead_min_m=5,route_lookahead_max_m=2),dict(max_compute_ms=0),
    dict(enable_distance_field_refinement=True)])
def test_invalid_configuration_rejected(override):
    with pytest.raises(ValueError):params(**override)


def test_horizontal_search_does_not_invent_vertical_subgoals():
    planner=CbmbaAStarPlanner(CbmbaParams(horizontal_only=True))
    assert all(n.z==0 for n in planner._ordered_neighbors(_Cell(0,0,0),_Cell(4,2,0),None,planner.params))
    assert planner._build_goal_cells(_Cell(2,3,0),planner.params)==[_Cell(2,3,0)]
    result=planner.plan_with_result([], [0,0,-2],[10,5,-2])
    assert result.success and all(p[2]==-2 for p in result.path_world)


def test_city_profile_enabled_and_shared_profile_retained():
    root=Path(__file__).resolve().parents[1]
    city=yaml.safe_load((root/'configs/city/modular_low_poly_city/trajectory_1.yaml').read_text(encoding='utf-8'))
    shared=yaml.safe_load((root/'configs/trajectory_planner.yaml').read_text(encoding='utf-8'))
    assert _build_trajectory_params(city).route_subgoals_enabled
    assert not _build_trajectory_params(shared).route_subgoals_enabled
    assert city['occupancy_grid']['map_radius_m']>=110


def mode_with_route(guide,version=1):
    mode=AutomaticMode.__new__(AutomaticMode)
    mode._traj_params=params();mode._traj_route_guidance=guide;mode._traj_global_path_version=version
    return mode


def test_tracker_and_heading_do_not_use_final_goal_through_wall():
    guide=select(RouteSubgoalSelector())
    mode=mode_with_route(guide)
    assert mode._route_heading_target((6,-8,-2))==(4,0,-2)
    assert not mode._route_terminal_visible()
    assert mode._prune_global_path([(0,0),(1,0),(2,0)],(2,0))==[(0,0),(1,0),(2,0)]


def test_old_version_worker_result_cannot_restore_a_stale_route():
    mode=mode_with_route(select(RouteSubgoalSelector()),version=2)
    mode._traj_local_plan_seq=0;mode._traj_force_replan=False
    mode._local_traj_worker=NS(poll_latest_result=lambda:dict(request_id=1,global_path_version=1,result=object()))
    assert mode._poll_local_plan() is None and mode._traj_force_replan


def test_closed_loop_street_turn_with_real_planner_and_tracker():
    """Kinematic integration only, not an AirSim/flight acceptance claim."""
    from planners.trajectory_tracker import TrajectoryTracker
    planner=LocalTrajectoryPlanner(params(forward_speed_mps=.8,lateral_speed_mps=.6))
    tracker=TrajectoryTracker(forward_speed_mps=.8,lateral_speed_mps=.6)
    wall=[(float(x),-1.5) for x in np.arange(-1,5.01,.2)]
    field=DistanceField(wall)
    route=[(0.,0.),(6.,0.),(6.,-8.)]
    pos=[0.,0.,-2.];yaw=0.;trace=[]
    for step in range(350):
        r=planner.plan(tuple(pos),yaw,(6.,-8.),route,field,global_path_version=1,
                       known_free_query=lambda x,y:True,speed_mps=.8)
        assert r.selected is not None, (step,pos,r.fallback_reason,r.route_guidance)
        visible=r.route_guidance.terminal_visible
        cmd=tracker.compute_command(r.selected.points,tuple(pos),yaw,
            is_reverse=r.selected.is_reverse,goal_ned=(6.,-8.,-2.) if visible else None,
            speed_limit_mps=r.speed_limit_mps)
        dt=.2
        next_pos=[pos[0]+dt*(cmd.vx*math.cos(yaw)-cmd.vy*math.sin(yaw)),
                  pos[1]+dt*(cmd.vx*math.sin(yaw)+cmd.vy*math.cos(yaw)),-2.]
        assert field.trajectory_clearances([pos[:2],next_pos[:2]])[0]>=.85
        pos=next_pos;yaw+=cmd.yaw_rate_radps*dt;trace.append(tuple(pos))
        if math.dist(pos[:2],(6,-8))<.25:break
    assert math.dist(pos[:2],(6,-8))<.25
    assert all(p[1]>-.5 for p in trace if p[0]<4.)


def test_local_process_waits_for_observed_map_and_preserves_route_version():
    import time
    from planners.process_workers import LocalTrajectoryPlannerWorker
    from mapping.occupancy_grid import OccupancyGridParams
    worker=LocalTrajectoryPlannerWorker(traj_config=asdict(params()),
        occ_config=asdict(OccupancyGridParams()),memory_history_length=8,
        dfield_radius_m=10.,downsample_m=.25)
    angles=np.linspace(-math.pi,math.pi,180)
    scan=np.array([(8*math.cos(a),8*math.sin(a),0) for a in angles])
    snapshot=dict(drone_position_ned=[0,0,-2],yaw_rad=0.,goal_xy=[6,-8],
                  global_path=[[0,0,-2],[6,0,-2],[6,-8,-2]],global_path_version=4,
                  lidar_points=scan,speed_mps=.8)
    def wait_for(rid):
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            result=worker.poll_latest_result()
            if result and result['request_id']>=rid:return result
            time.sleep(.01)
        pytest.fail('Local worker did not return')
    worker.start()
    try:
        first=wait_for(worker.request_plan(snapshot))
        assert first['global_path_version']==4
        assert not first['result'].route_guidance.valid
        second=wait_for(worker.request_plan(snapshot))
        assert second['global_path_version']==4
        assert second['result'].route_guidance.valid and second['result'].selected
    finally:worker.shutdown()


def test_blocked_route_result_requests_global_repair_and_disallows_terminal_bias():
    from planners.local_trajectory_planner import TrajectoryPlanResult
    guide=select(RouteSubgoalSelector(),obstacles=[(1,0)])
    mode=mode_with_route(guide)
    mode._traj_local_plan_seq=0;mode._traj_global_replan_requested=False
    mode._local_traj_worker=NS(poll_latest_result=lambda:dict(request_id=1,
        global_path_version=1,result=TrajectoryPlanResult(route_guidance=guide)))
    assert mode._poll_local_plan() is not None
    assert mode._traj_global_replan_requested and not mode._route_terminal_visible()


def test_uninitialized_map_is_unknown_not_an_exception_or_free():
    from mapping.occupancy_grid import OccupancyGridMap, UNKNOWN
    assert OccupancyGridMap().state_at(0,0)==UNKNOWN


def test_route_tracking_failure_repairs_route_instead_of_unchecked_escape():
    from unittest.mock import Mock
    mode=mode_with_route(select(RouteSubgoalSelector()))
    mode._traj_cached_points=[(0,0),(1,0)]
    mode._traj_global_replan_requested=False;mode._traj_force_replan=False
    mode._log_throttled=Mock();mode._recovery_sm=Mock()
    mode._traj_last_track_cmd=(.5,0.)
    mode._route_recovery_gate(NS(needs_recovery=True),1.)
    assert not mode._traj_global_replan_requested
    mode._route_recovery_gate(NS(needs_recovery=True),3.7)
    assert mode._traj_global_replan_requested and mode._traj_force_replan
    assert mode._traj_cached_points==[] and mode._traj_route_guidance is None
    mode._recovery_sm.force_exit.assert_called_with('route_subgoal_navigation',3.7)
    mode._recovery_sm.tick.assert_not_called()

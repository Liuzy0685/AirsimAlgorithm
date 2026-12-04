"""Regressions prompted by the real city stall on 2026-12-02."""
from dataclasses import asdict, replace
from types import SimpleNamespace as NS
from unittest.mock import Mock
import math
import pytest
from flight_modes.automatic_mode import AutomaticMode
from mapping.distance_field import DistanceField
from planners.local_trajectory_planner import LocalTrajectoryPlanner, TrajectoryPlannerParams
from planners.cbmba_astar import CbmbaAStarPlanner, CbmbaParams
from test_trajectory_phase_c3r import TestNoDuplicateInitial as _ReplanFixture
from test_scene_runner import harness, FlightResult


def route_params():
    return TrajectoryPlannerParams(route_subgoals_enabled=True,adaptive_candidates_enabled=True,
        max_compute_ms=200,narrow_passage_enabled=False,narrow_passage_hold_enabled=False)


def test_new_street_route_forgets_previous_side_and_reverse_episode():
    planner=LocalTrajectoryPlanner(route_params())
    planner.plan((0,0,-2),0,(8,5),[(0,0),(4,0),(8,5)],DistanceField(),
        known_free_query=lambda x,y:True,global_path_version=1)
    planner._memory.previous_family='HARD_LEFT'
    planner._memory.previous_curvature=-.9
    planner._memory.reverse_hold_started_at=1.
    seen=[]
    generator=planner._generator.generate
    def observe(*args,**kwargs):
        seen.append((planner._memory.previous_family,planner._memory.reverse_hold_started_at))
        return generator(*args,**kwargs)
    planner._generator.generate=observe
    result=planner.plan((0,0,-2),0,(4,4),[(0,0),(4,4)],DistanceField(),
        known_free_query=lambda x,y:True,global_path_version=2)
    assert seen==[(None,-float('inf'))]
    assert result.selected and result.selected.curvature>0


def recovery_mode():
    mode=AutomaticMode.__new__(AutomaticMode)
    mode._traj_route_guidance=NS(valid=True)
    mode._traj_cached_points=[(0,0),(1,0)]
    mode._traj_last_track_cmd=(0.,0.)
    mode._runtime_heading_alignment_active=False
    mode._traj_global_replan_requested=False;mode._traj_force_replan=False
    mode._recovery_sm=Mock();mode._log_throttled=Mock()
    return mode


@pytest.mark.parametrize('kind',['map_wait','zero_command','yaw_only'])
def test_waiting_and_yaw_alignment_do_not_clear_new_plan_as_stuck(kind):
    mode=recovery_mode()
    if kind=='map_wait':mode._traj_route_guidance=None
    if kind=='yaw_only':
        mode._runtime_heading_alignment_active=True
        mode._traj_last_track_cmd=(.5,0.)
    for now in (1.,3.,6.,10.):mode._route_recovery_gate(NS(needs_recovery=True),now)
    assert not mode._traj_global_replan_requested
    assert mode._traj_cached_points


def test_genuine_commanded_motion_failure_requests_route_repair_after_window():
    mode=recovery_mode();mode._traj_last_track_cmd=(.5,0.)
    mode._route_recovery_gate(NS(needs_recovery=True),1.)
    assert not mode._traj_global_replan_requested
    mode._route_recovery_gate(NS(needs_recovery=True),3.7)
    assert mode._traj_global_replan_requested and mode._traj_cached_points==[]


def test_failed_global_route_does_not_search_at_control_frequency():
    # Existing production integration fixture exercises the real request logic.
    mode=_ReplanFixture()._auto()
    mode._traj_global_path=[(0,0),(10,0)]
    mode._traj_params.route_subgoals_enabled=True
    mode._traj_global_replan_requested=True
    mode._tick_global_replan(NS(position_ned_m=[0,0,-2]),(10,0,-2),[],10.)
    count=len(mode._global_planner_worker.reasons)
    for now in (10.05,10.1,10.2,10.3):
        mode._traj_global_replan_requested=True
        mode._tick_global_replan(NS(position_ned_m=[0,0,-2]),(10,0,-2),[],now)
    assert len(mode._global_planner_worker.reasons)==count
    mode._tick_global_replan(NS(position_ned_m=[0,0,-2]),(10,0,-2),[],11.)
    assert len(mode._global_planner_worker.reasons)==count+1


@pytest.mark.parametrize('position,reason',[([0,0,-2],'start_occupied'),([10,0,-2],'goal_occupied')])
def test_search_failure_reports_occupied_endpoint_without_relocating_it(position,reason):
    planner=CbmbaAStarPlanner(CbmbaParams(horizontal_only=True))
    obstacles=[dict(position=position,footprint_half_extents=[.2,.2,.2])]
    result=planner.plan_with_result(obstacles,[0,0,-2],[10,0,-2])
    assert not result.success and result.failure_reason==reason


def test_disabled_planner_has_explicit_failure_reason():
    result=CbmbaAStarPlanner(CbmbaParams(enabled=False)).plan_with_result([], [0,0,-2],[10,0,-2])
    assert not result.success and result.failure_reason=='planner_disabled'


def test_failed_projection_does_not_log_zero_remaining_distance():
    from planners.route_subgoals import RouteSubgoalSelector
    selector=RouteSubgoalSelector()
    result=selector.select((20,20,-2),[(0,0),(10,0)],(10,0),1,DistanceField(),
        lambda x,y:True,clearance=.9,lookahead=3,max_deviation=2)
    assert not result.valid and result.reason=='tracking_deviation'
    assert result.remaining_m==10


def test_city_handover_turns_in_place_before_drifting_towards_wall():
    from pathlib import Path
    from test_automatic_mode import _make_mock_session
    root=Path(__file__).resolve().parents[1]
    mode=AutomaticMode(_make_mock_session(),cli_overrides=dict(local_navigation_mode='trajectory',
        trajectory_config_path=str(root/'configs/city/modular_low_poly_city/trajectory_1.yaml')))
    state=NS(position_ned_m=[10.08,-8.51,-2],yaw_rad=math.radians(-40))
    mode._traj_cached_points=[(10.08,-8.51),(11.,-8.)]
    active,completed,rate=mode._runtime_heading_alignment_command(state,(11.88,-7.64,-2),1.)
    assert active and not completed and rate>0 and mode._traj_cached_points==[]
    assert mode._runtime_heading_alignment_command_duration_s==.2


def test_running_result_is_written_before_flight_execution(harness):
    from scripts import run_scene_trajectory as runner
    import json
    h=harness
    def run():
        pending=json.loads(h.output.read_text())
        assert pending['flight_in_progress'] and pending['cleanup_verified'] is False
        assert pending['termination_reason']=='running_cleanup_unverified'
        return FlightResult()
    h.auto.return_value.run.side_effect=run
    h.session.cleanup.side_effect=lambda:setattr(h.session.state.phase,'name','CONTROL_RELEASED')
    assert runner.main(h.argv+['--fly','--confirm-simulation-clearance'])==0
    assert json.loads(h.output.read_text())['flight_in_progress'] is False


def test_verified_cleanup_updates_actual_landing_flags(harness):
    from scripts import run_scene_trajectory as runner
    from dataclasses import dataclass
    import json
    @dataclass
    class Result(FlightResult):
        takeoff_completed:bool=True
        landing_confirmed:bool=False
        disarmed:bool=False
        api_control_released:bool=False
    h=harness;h.auto.return_value.run.return_value=Result()
    h.session.cleanup.side_effect=lambda:setattr(h.session.state.phase,'name','CONTROL_RELEASED')
    assert runner.main(h.argv+['--fly','--confirm-simulation-clearance'])==0
    result=json.loads(h.output.read_text())
    assert all(result[k] for k in ('landing_confirmed','disarmed','api_control_released','cleanup_verified'))


def test_failed_search_input_is_saved_for_offline_replay(tmp_path,monkeypatch):
    from planners.process_workers import CbmbaProcessWorker
    import time,json
    monkeypatch.setenv('AIRSIM_FLIGHT_LOG_FILE',str(tmp_path/'flight.log'))
    worker=CbmbaProcessWorker(asdict(CbmbaParams(horizontal_only=True)))
    worker.start()
    try:
        rid=worker.request_replan([dict(position=[0,0,-2],footprint_half_extents=[.2,.2,.2])],
            [0,0,-2],[10,0,-2],reason='route_invalidated')
        deadline=time.monotonic()+10
        result=None
        while time.monotonic()<deadline:
            result=worker.get_latest_result()
            if result and result['request_id']==rid:break
            time.sleep(.01)
        assert result and result['failure_reason']=='start_occupied'
        sample=json.loads((tmp_path/'route_search_failure_1.json').read_text())
        assert not sample['obstacles_truncated']
        p=CbmbaAStarPlanner(CbmbaParams(**sample['planner_config']))
        req=sample['request'];replayed=p.plan_with_result(req['obstacles'],req['start'],req['goal'])
        assert not replayed.success and replayed.failure_reason=='start_occupied'
    finally:worker.shutdown()

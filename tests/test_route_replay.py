import copy
from dataclasses import asdict
import gzip
import json
import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

from mapping.distance_field import DistanceField
from mapping.occupancy_grid import OccupancyGridMap, OccupancyGridParams, FREE
from planners.route_subgoals import RouteGuidance
from planners.route_time_shadow import compare_local_routes
from planners.route_replay import (make_snapshot,restore_snapshot,replay_snapshot,
                                  read_snapshot,RouteReplayRecorder)


def scene():
    grid = OccupancyGridMap()
    grid._origin = (0.,0.)
    grid._log_odds = {(i,j):-2. for i in range(-24,25) for j in range(-24,25)}
    grid._log_odds[(3,7)] = .85
    grid.version = 12
    field = DistanceField([(i/4,-3.) for i in range(-8,40)])
    req = dict(request_id=17,drone_position_ned=[0,.1,-2],yaw_rad=0.,goal_xy=[10,0],
        global_path=[[0,0,-2],[10,0,-2]],global_path_version=3,speed_mps=.8,velocity_xy=[.8,0])
    result = SimpleNamespace(route_guidance=RouteGuidance(True,'route_subgoal',(2,0),
        ((0,.1),(2,0)),0.,10.,3),speed_limit_mps=.8,
        selected=SimpleNamespace(family='STRAIGHT',points=[(0,.1),(1,.05),(2,0)],
                                 curvature=0.,is_reverse=False))
    limits = dict(hard_clearance=.9,max_speed=1.,braking_accel=.35,lateral_accel=.4,field_radius_m=10.)
    shadow = compare_local_routes((0,.1),(2,0),0.,field,lambda x,y:grid.state_at(x,y)==FREE,
        reference_route=req['global_path'],initial_speed=.8,clock=lambda:0.,**limits)
    return req,result,shadow,grid,field,limits


def test_snapshot_roundtrip_preserves_free_occupied_unknown_and_field():
    req,result,shadow,grid,field,limits = scene()
    data,encoded = make_snapshot(req,result,shadow,grid,field,limits)
    restored,restored_field = restore_snapshot(json.loads(encoded))
    for x,y in [(0,0),(1.7,3.7),(20,20),(100,0),(-.1,-.1)]:
        assert restored.state_at(x,y) == grid.state_at(x,y)
    assert restored.version == grid.version
    assert restored_field.trajectory_clearances([(0,0),(4,0)]) == pytest.approx(
        field.trajectory_clearances([(0,0),(4,0)]))
    req['global_path'][0][0] = 999
    grid._log_odds[(0,0)] = 6.
    assert data['request']['global_path'][0][0] == 0
    assert restored.state_at(0,0) == FREE


def test_functional_replay_is_deterministic_without_fake_latency_claim():
    data,_ = make_snapshot(*scene())
    first,second = replay_snapshot(data),replay_snapshot(data)
    assert first['comparison'] == second['comparison']
    assert first['comparison']['status'] == 'compared'
    assert first['comparison']['estimates'] == data['runtime_shadow']['estimates']
    assert 'compute_ms' not in first['comparison']
    assert first['deadline_disabled'] and first['wall_compute_ms'] > 0
    assert not first['source_code_changed']
    assert first['production_selected_screen']['comparison'].startswith('different_endpoint')


@pytest.mark.parametrize('fault',['schema','duplicate','nan','oversize'])
def test_malformed_or_truncated_inputs_are_rejected(fault):
    data,_ = make_snapshot(*scene())
    if fault == 'schema': data['schema'] = 'unknown'
    if fault == 'duplicate': data['map']['cells'].append(data['map']['cells'][0])
    if fault == 'nan': data['field_points'][0][0] = math.nan
    if fault == 'oversize': data['field_points'] = [[0,0]]*8193
    with pytest.raises(ValueError): restore_snapshot(data)


def test_recorder_is_rate_limited_and_does_not_mutate_the_planning_state(tmp_path):
    req,result,shadow,grid,field,limits = scene()
    before = copy.deepcopy((req,result,grid._log_odds,field._obstacles))
    now = [0.]
    recorder = RouteReplayRecorder(tmp_path/'flight.log',clock=lambda:now[0])
    written = recorder.capture(req,result,shadow,grid,field,limits)
    assert written['status'] == 'saved'
    assert recorder.capture(req,result,shadow,grid,field,limits) is None
    data = read_snapshot(tmp_path/written['file'])
    assert data['request']['request_id'] == 17
    assert data['read_before_write'] is True
    assert (req,result,grid._log_odds,field._obstacles) == before
    now[0] = 4.
    assert recorder.capture(req,result,shadow,grid,field,limits) is None


def test_spawned_worker_captures_exact_pre_write_snapshot(tmp_path,monkeypatch):
    from planners.local_trajectory_planner import TrajectoryPlannerParams
    from planners.process_workers import LocalTrajectoryPlannerWorker
    monkeypatch.setenv('AIRSIM_FLIGHT_LOG_FILE',str(tmp_path/'flight.log'))
    worker = LocalTrajectoryPlannerWorker(traj_config=asdict(TrajectoryPlannerParams(
        route_subgoals_enabled=True,route_time_shadow_enabled=True,route_time_replay_enabled=True)),
        occ_config=asdict(OccupancyGridParams()),memory_history_length=8,
        dfield_radius_m=10.,downsample_m=.25)
    angles=np.linspace(-math.pi,math.pi,180)
    scan=np.array([(8*math.cos(a),8*math.sin(a),0) for a in angles])
    snapshot=dict(drone_position_ned=[0,0,-2],yaw_rad=0.,goal_xy=[4,0],global_path=[[0,0,-2],[4,0,-2]],
        global_path_version=4,lidar_points=scan,speed_mps=0.,velocity_xy=[0,0])
    def wait(rid):
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            result=worker.poll_latest_result()
            if result and result['request_id']==rid:return result
            time.sleep(.01)
        pytest.fail('worker result unavailable')
    try:
        worker.start()
        assert not wait(worker.request_plan(snapshot))['result'].route_guidance.valid
        time.sleep(1.05)
        result=wait(worker.request_plan(snapshot))
        assert result['result'].route_guidance.valid
        deadline=time.monotonic()+5
        files=[]
        while time.monotonic()<deadline:
            files=list(tmp_path.glob('flight_route_replay_*.json.gz'))
            if files:break
            time.sleep(.01)
        assert files
        saved=read_snapshot(files[0])
        assert saved['map']['version']==1  # second scan not integrated yet
        assert saved['request']['velocity_xy']==[0,0]
        replay=replay_snapshot(saved)
        assert replay['comparison']['execution_changed'] is False
        assert replay['comparison']['status']=='compared'
    finally:
        worker.shutdown()


def test_restarted_recorder_never_overwrites_an_existing_snapshot(tmp_path):
    target=tmp_path/'flight_route_replay_01.json.gz'
    target.write_bytes(b'keep existing diagnostic')
    recorder=RouteReplayRecorder(tmp_path/'flight.log')
    status=recorder.capture(*scene())
    assert status['status']=='capture_failed'
    assert target.read_bytes()==b'keep existing diagnostic'


def test_real_failed_reference_snapshot_uses_a_checked_feasible_smoother():
    from pathlib import Path
    data=read_snapshot(Path(__file__).parent/'fixtures/route_replay_initial_join.json.gz')
    assert data['runtime_shadow']['status']=='reference_unavailable'
    replay=replay_snapshot(data)
    current=replay['comparison']
    assert current['status']=='compared'
    assert not current['estimates']['reference']['complete']
    assert current['estimates']['smooth_reference']['complete']
    assert current['reference']=='smooth_reference'
    assert current['baseline_policy']=='best_feasible_reference_bundle_v1'
    assert current['execution_changed'] is False
    assert replay['source_code_changed'] is True


def test_smoothing_the_reference_is_not_reported_as_a_new_channel_gain():
    data,_=make_snapshot(*scene())
    current=replay_snapshot(data)['comparison']
    assert current['recommended']==current['reference']
    assert current['recommendation_kind']=='reference_corridor'
    assert current['estimated_saving_s']==pytest.approx(0.)


def test_no_feasible_reference_still_suppresses_a_time_saving_claim():
    current=compare_local_routes((0,0),(.5,0),0.,DistanceField(),lambda x,y:True,
        reference_route=[(0,0),(.5,0),(.5,5)],initial_speed=1.,clock=lambda:0.)
    assert current['status']=='reference_unavailable'
    assert set(current['estimates'])=={'reference','smooth_reference'}
    assert current['recommended'] is None


def test_summary_uses_the_declared_reference_bundle_baseline():
    from scripts.summarize_route_time_shadow import summarize
    rows=[dict(status='compared',reference='smooth_reference',recommended='smooth_reference',
        execution_changed=False,estimated_saving_s=0.,baseline_policy='best_feasible_reference_bundle_v1',
        recommendation_kind='reference_corridor'),
        dict(status='compared',reference='smooth_reference',recommended='left_0.75',
        execution_changed=False,estimated_saving_s=.3,baseline_policy='best_feasible_reference_bundle_v1',
        recommendation_kind='offset_corridor')]
    result=summarize([json.dumps(row) for row in rows])
    assert result['non_reference_recommendations']==1
    assert result['recommendation_kinds']=={'reference_corridor':1,'offset_corridor':1}



def test_optional_acceleration_context_roundtrips_without_mutating_input():
    req,result,shadow,grid,field,limits=scene()
    req.update(acceleration_xy=[.1,-.2],state_timestamp=123,
               state_received_monotonic_seconds=17.)
    data,encoded=make_snapshot(req,result,shadow,grid,field,limits)
    req['acceleration_xy'][0]=99
    restored=json.loads(encoded)
    assert restored['request']['acceleration_xy'] == [.1,-.2]
    assert restored['request']['state_timestamp'] == 123
    restore_snapshot(restored)


@pytest.mark.parametrize('bad',[[0],[0,0,0],[math.nan,0],['0',0],[True,0]])
def test_bad_optional_acceleration_context_rejected(bad):
    data,_=make_snapshot(*scene())
    data['request']['acceleration_xy']=bad
    with pytest.raises(ValueError,match='acceleration_context'):restore_snapshot(data)

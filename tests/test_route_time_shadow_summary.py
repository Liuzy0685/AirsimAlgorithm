import json

from scripts.summarize_route_time_shadow import summarize


def line(**values):
    return 'INFO route_time_shadow request_id=12 route_version=3 ' + json.dumps(values)


def test_summary_distinguishes_partial_estimates_from_valid_recommendations():
    result = summarize([
        'ordinary telemetry', 'route_time_shadow invalid json',
        line(status='budget_exhausted', execution_changed=False,
             recommended=None, compute_ms=12.2,
             estimates={'right': {'complete': False, 'reason': 'map_unknown'}}),
        line(status='compared', execution_changed=False, recommended='right_1.5',
             compute_ms=8., estimated_saving_s=3.5),
        line(status='compared', execution_changed=False, recommended='reference',
             compute_ms=5., estimated_saving_s=0.),
    ])
    assert result['records'] == 3 and result['malformed'] == 1
    assert result['complete_comparisons'] == 2
    assert result['non_reference_recommendations'] == 1
    assert result['compute_max_ms'] == 12.2
    assert result['execution_change_or_missing_flag_count'] == 0
    assert result['rejection_reasons'] == {'map_unknown': 1}
    assert result['mean_estimated_saving_s'] == 3.5


def test_empty_log_does_not_imply_zero_latency_or_successful_validation():
    result = summarize([])
    assert result['records'] == 0 and result['complete_comparisons'] == 0
    assert result['compute_p95_ms'] is None
    assert result['mean_estimated_saving_s'] is None


def test_dedicated_jsonl_is_append_only_and_accepted_by_summary(tmp_path):
    from planners.route_time_shadow import write_shadow_record
    report = dict(mode='shadow', status='compared', execution_changed=False,
                  recommended='reference', compute_ms=2., estimates={})
    logfile = tmp_path / 'Drone1.log'
    logfile.write_text('production log remains unchanged')
    assert write_shadow_record(report, logfile, 11, 3)
    assert write_shadow_record(report, logfile, 12, 3)
    sidecar = tmp_path / 'Drone1_route_time_shadow.jsonl'
    records = sidecar.read_text().splitlines()
    assert [json.loads(line)['request_id'] for line in records] == [11, 12]
    assert summarize(records)['complete_comparisons'] == 2
    assert logfile.read_text() == 'production log remains unchanged'
    assert not write_shadow_record(report, tmp_path / 'missing' / 'flight.log', 1, 1)


def test_spawned_worker_publishes_plan_and_durable_shadow_record(tmp_path, monkeypatch):
    from dataclasses import asdict
    import time
    from planners.process_workers import LocalTrajectoryPlannerWorker
    from planners.local_trajectory_planner import TrajectoryPlannerParams
    from mapping.occupancy_grid import OccupancyGridParams
    monkeypatch.setenv('AIRSIM_FLIGHT_LOG_FILE', str(tmp_path / 'flight.log'))
    worker = LocalTrajectoryPlannerWorker(
        traj_config=asdict(TrajectoryPlannerParams(route_subgoals_enabled=True,
                                                 route_time_shadow_enabled=True)),
        occ_config=asdict(OccupancyGridParams()), memory_history_length=8,
        dfield_radius_m=10., downsample_m=.25)
    snapshot = dict(drone_position_ned=[0, 0, -2], yaw_rad=0., goal_xy=[4, 0],
        global_path=[[0, 0, -2], [4, 0, -2]], global_path_version=5, lidar_points=[])
    result = None
    try:
        worker.start()
        request_id = worker.request_plan(snapshot)
        sidecar = tmp_path / 'flight_route_time_shadow.jsonl'
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            result = worker.poll_latest_result() or result
            if result is not None and sidecar.exists():
                records = sidecar.read_text().splitlines()
                if records:
                    break
            time.sleep(.01)
        assert result is not None and result['request_id'] == request_id
        assert not result['result'].route_guidance.valid  # no observed map
        record = json.loads(sidecar.read_text().splitlines()[0])
        assert record['status'] == 'guidance_unavailable'
        assert record['execution_changed'] is False
        assert record['request_id'] == request_id and record['route_version'] == 5
    finally:
        worker.shutdown()

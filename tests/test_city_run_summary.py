import json
from scripts.summarize_city_runs import summarize,parse_values


def make_run(tmp_path):
    run=tmp_path/'run';run.mkdir()
    result=dict(success=True,cleanup_verified=True,landing_confirmed=True,disarmed=True,
        api_control_released=True,final_phase='CONTROL_RELEASED',flight_duration_s=3.,speed_envelope_requested=True)
    (run/'result.json').write_text(json.dumps(result))
    (run/'flight.log').write_text('perception_worker_timing lidar_timestamp=1000000000\n'
        'perception_worker_timing lidar_timestamp=3000000000\n'
        'path_speed_envelope status=active start_cap=1.0\n'
        'trajectory_flight_summary success=true dur=3.0 min_clear=inf\n'
        'realtime_architecture_summary control_hz_mean=20.0\n')
    return run,result


def test_summary_separates_clock_span_and_requires_complete_cleanup(tmp_path):
    run,_=make_run(tmp_path)
    report=summarize(run)
    assert report['lifecycle_passed'] and report['enhanced']
    assert report['lidar_sim_span_s']==2.
    assert report['lidar_span_mean_rtf']==2./3.
    assert report['envelope_statuses']=={'active':1}
    assert report['flight']['min_clear'] is None


def test_success_flag_alone_does_not_hide_unreleased_control(tmp_path):
    run,result=make_run(tmp_path)
    result['api_control_released']=False
    (run/'result.json').write_text(json.dumps(result))
    assert not summarize(run)['lifecycle_passed']


def test_regressed_sensor_clock_cannot_produce_fake_speedup(tmp_path):
    run,_=make_run(tmp_path)
    text=(run/'flight.log').read_text().replace('3000000000','500000000')
    (run/'flight.log').write_text(text)
    report=summarize(run)
    assert report['lidar_sim_span_s'] is None
    assert report['lidar_span_mean_rtf'] is None
    assert parse_values('dt=nan count=inf')['dt'] is None



def test_grouping_uses_actual_enabled_policy_not_only_requested_cli_flag(tmp_path):
    run,result=make_run(tmp_path)
    result.update(prefer_checked_motion_enabled=True,prefer_checked_motion_requested=False,
                  speed_envelope_enabled=False,speed_envelope_requested=True)
    (run/'result.json').write_text(json.dumps(result))
    assert summarize(run,feature='checked-motion')['enhanced']
    assert not summarize(run)['enhanced']


def test_geometric_grouping_does_not_confuse_included_continuation_policy(tmp_path):
    run,result=make_run(tmp_path)
    result.update(geometric_tracking_enabled=True,prefer_checked_motion_enabled=True)
    (run/'result.json').write_text(json.dumps(result))
    assert summarize(run,feature='geometric-tracking')['enhanced']
    result['geometric_tracking_enabled']=False
    (run/'result.json').write_text(json.dumps(result))
    assert not summarize(run,feature='geometric-tracking')['enhanced']

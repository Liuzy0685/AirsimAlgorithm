import json
from types import SimpleNamespace as NS
import pytest
from control.perception_audit import PerceptionAudit,optional_perception_audit
from scripts.analyze_perception_audit import correlate


def frame(stamp=1,request=10.,received=10.1):
    return NS(raw_timestamp_ns=stamp,request_started_monotonic_seconds=request,
              received_monotonic_seconds=received,frame_valid=True)


def record(audit,lf=None,**kw):
    data=dict(loop_started=10.,reader_returned=10.12,raw_published=10.13,
              processing_done=10.4,finished=10.41,raw_replaced=True,error=None)
    data.update(kw);audit.record(lf or frame(),**data)


def test_bounded_records_no_io_or_timestamp_rewriting(tmp_path):
    a=PerceptionAudit(tmp_path/'trace.json','Drone1',capacity=2);lf=frame()
    for _ in range(3):record(a,lf)
    assert not a.path.exists() and lf.request_started_monotonic_seconds==10.
    report=a.save()
    assert report['total']==3 and report['overwritten']==1 and report['retained']==2
    assert json.loads(a.path.read_text())==report
    with pytest.raises(FileExistsError):a.save()


def test_invalid_context_and_default_off(tmp_path,monkeypatch):
    monkeypatch.delenv('UAV_PERCEPTION_AUDIT',raising=False)
    assert optional_perception_audit('Drone1') is None
    a=PerceptionAudit(tmp_path/'trace.json','Drone1')
    record(a,finished=9.)
    record(a,frame(received=float('nan')))
    assert a.invalid_contexts==2 and a.total==0


def test_worker_records_real_order_repeats_and_filter_failure(tmp_path,monkeypatch):
    from flight_modes.automatic_mode import PerceptionWorker
    clock=NS(now=10.);a=PerceptionAudit(tmp_path/'trace.json','Drone1')
    count=[0]
    def read():
        start=clock.now;clock.now+=.1;count[0]+=1
        if count[0]==3:worker._running=False
        return frame(1,start,clock.now)
    def process(lf):
        assert worker.get_latest_raw_frame().request_started_monotonic_seconds==10.
        clock.now+=.2
        if count[0]==2:raise OSError('filter failed')
        return NS(filtered_points_sensor=[]),NS(frame_valid=True),{}
    worker=PerceptionWorker(NS(read=read),process,clock=lambda:clock.now,audit=a)
    monkeypatch.setattr('flight_modes.automatic_mode.time.sleep',lambda s:setattr(clock,'now',clock.now+s))
    worker._running=True;worker._run()
    assert not a.path.exists()
    worker.shutdown();worker.shutdown()
    rows=json.loads(a.path.read_text())['rows']
    assert len(rows)==3 and [r['raw_replaced'] for r in rows]==[True,False,False]
    assert rows[0]['raw_published_s']<rows[0]['processing_done_s']
    assert rows[1]['error']=='OSError' and rows[1]['processing_done_s'] is None


def test_audit_failure_cannot_stop_polling_or_shutdown(monkeypatch):
    from flight_modes.automatic_mode import PerceptionWorker
    from unittest.mock import Mock
    audit=Mock();audit.record.side_effect=OSError();audit.save.side_effect=OSError()
    def read():worker._running=False;return frame()
    worker=PerceptionWorker(NS(read=read),lambda f:(NS(filtered_points_sensor=[]),NS(),{}),audit=audit)
    monkeypatch.setattr('flight_modes.automatic_mode.time.sleep',lambda s:None)
    worker._running=True;worker._run();worker.shutdown()
    assert worker.poll_count==1 and worker.error_count==0


def test_live_worker_is_not_saved_concurrently(tmp_path):
    from flight_modes.automatic_mode import PerceptionWorker
    from unittest.mock import Mock
    a=PerceptionAudit(tmp_path/'trace.json','Drone1')
    worker=PerceptionWorker(None,None,audit=a)
    thread=Mock();thread.is_alive.return_value=True;worker._thread=thread
    worker.shutdown()
    assert not a.path.exists() and worker._thread is thread


def test_join_uses_original_request_and_causal_raw_publication(tmp_path):
    a=PerceptionAudit(tmp_path/'trace.json','Drone1')
    record(a)
    record(a,frame(request=10.2,received=10.3),reader_returned=10.31,
           raw_published=10.32,raw_replaced=False)
    dispatch=dict(version=1,vehicle='Drone1',overwritten=0,invalid_contexts=0,
        sample_columns=['client_call_monotonic_s','lidar_request_age_ms','scan_timestamp_ns',
                        'budget_after_duration_ms','outcome'],
        samples=[[10.3,300.,'1',50.,'client_submit_returned'],
                 [10.5,300.,'1',50.,'client_submit_returned'],
                 [10.1,100.,'1',50.,'client_submit_returned']])
    report=correlate(a.save(),dispatch)
    assert report['matched']==1 and report['unmatched']==2
    assert report['timestamp_observations']==dict(advanced=1,repeated=1,regressed=0,invalid_or_missing=0)
    assert report['observed_raw_publication_gaps_ms'] is None
    row=report['tightest_budget_samples'][0]
    assert row['request_to_receive_ms']==pytest.approx(100.)
    assert row['receive_to_raw_publish_ms']==pytest.approx(30.)
    assert row['raw_publish_to_dispatch_ms']==pytest.approx(170.)
    assert row['processing_completed_before_dispatch'] is False


def test_reader_error_is_recorded_without_inventing_scan_timing(tmp_path,monkeypatch):
    from flight_modes.automatic_mode import PerceptionWorker
    a=PerceptionAudit(tmp_path/'trace.json','Drone1')
    def read():worker._running=False;raise TimeoutError()
    worker=PerceptionWorker(NS(read=read),None,audit=a)
    monkeypatch.setattr('flight_modes.automatic_mode.time.sleep',lambda s:None)
    worker._running=True;worker._run();worker.shutdown()
    row=json.loads(a.path.read_text())['rows'][0]
    assert row['error']=='TimeoutError' and row['scan_timestamp_ns'] is None
    assert row['request_started_s'] is None and row['raw_published_s'] is None


def test_cross_vehicle_audits_are_rejected(tmp_path):
    a=PerceptionAudit(tmp_path/'trace.json','Drone1')
    with pytest.raises(ValueError,match='vehicle mismatch'):
        correlate(a.save(),dict(version=1,vehicle='Drone2'))

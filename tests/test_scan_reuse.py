import copy
from types import SimpleNamespace as NS
from unittest.mock import Mock
import numpy as np
import pytest

from models.lidar_frame import LidarFrame
from models.directional_distances import DirectionalDistances
from perception.pointcloud_filter import FilterResult
from perception.scan_reuse import ScanResultReuse,optional_scan_reuse


def frame(stamp=1,at=10.,points=None):
    points=np.array([[2.,0.,0.],[3.,1.,0.]],dtype=np.float32) if points is None else points
    return LidarFrame(raw_timestamp_ns=stamp,frame_valid=True,vehicle_name='Drone1',lidar_name='LidarSensor1',
        request_started_monotonic_seconds=at-.01,received_monotonic_seconds=at,
        point_cloud_sensor=points,point_count=len(points),
        sensor_pose={'position':dict(x=0.,y=0.,z=-2.),'orientation':dict(x=0.,y=0.,z=0.,w=1.)})


def pipeline(lf):
    if not lf.frame_valid:return None,None,None
    return (FilterResult(valid=True,filtered_points_sensor=lf.point_cloud_sensor.copy()),
            DirectionalDistances(frame_valid=True,fov_compatible=True,minimum_distance_m=2.),{'front':2.})


def test_cache_matches_input_and_keeps_original_times_and_private_outputs():
    cache=ScanResultReuse(lambda:{'voxel':.2});compute=Mock(side_effect=pipeline)
    a=frame();first=cache.process(a,10.01,compute)
    first.filtered.filtered_points_sensor[:]=999;first.rays['front']=99
    repeat=frame(at=10.2);second=cache.process(repeat,10.21,compute)
    assert second.reused and compute.call_count==1
    assert second.received_mono==10.01
    assert second.frame.request_started_monotonic_seconds==9.99
    assert second.frame.received_monotonic_seconds==10.
    assert repeat.received_monotonic_seconds==10.2
    assert second.rays=={'front':2.}
    np.testing.assert_array_equal(second.filtered.filtered_points_sensor,a.point_cloud_sensor)
    second.frame.point_cloud_sensor[:]=99
    third=cache.process(frame(at=10.4),10.41,compute)
    np.testing.assert_array_equal(third.frame.point_cloud_sensor,a.point_cloud_sensor)


@pytest.mark.parametrize('change',['points','pose','params','new_timestamp','dtype','point_order','source'])
def test_changed_inputs_cannot_reuse(change):
    params={'voxel':.2};cache=ScanResultReuse(lambda:params);compute=Mock(side_effect=pipeline)
    cache.process(frame(),10.01,compute);new=frame(at=10.2)
    if change=='points':new.point_cloud_sensor[0,0]=2.1
    if change=='pose':new.sensor_pose['position']['x']=.1
    if change=='params':params['voxel']=.3
    if change=='new_timestamp':new.raw_timestamp_ns=2
    if change=='dtype':new.point_cloud_sensor=new.point_cloud_sensor.astype(np.float64)
    if change=='point_order':new.point_cloud_sensor=new.point_cloud_sensor[::-1].copy()
    if change=='source':new.lidar_name='other'
    result=cache.process(new,10.21,compute)
    assert not result.reused and compute.call_count==2
    if change not in ('new_timestamp','source'):assert result.received_mono==10.01


def test_invalid_frame_and_exceptions_clear_result_without_renewing_scan_age():
    cache=ScanResultReuse(lambda:());cache.process(frame(),10.01,pipeline)
    invalid=frame(at=10.2);invalid.frame_valid=False;invalid.invalid_reason='stale'
    result=cache.process(invalid,10.21,pipeline)
    assert not result.frame.frame_valid and cache.entry is None
    def fail(lf):raise OSError()
    with pytest.raises(OSError):cache.process(frame(at=10.3),10.31,fail)
    result=cache.process(frame(at=10.4),10.41,pipeline)
    assert not result.reused and result.received_mono==10.01


def test_regression_and_unknown_timing_are_invalid_not_cache_hits():
    cache=ScanResultReuse(lambda:());cache.process(frame(2),10.01,pipeline)
    regressed=cache.process(frame(1,10.2),10.21,pipeline)
    assert not regressed.frame.frame_valid and regressed.filtered is None
    missing=frame(3,10.3);missing.request_started_monotonic_seconds=None
    assert not cache.process(missing,10.31,pipeline).frame.frame_valid


def test_oversized_input_and_invalid_output_are_never_retained():
    cache=ScanResultReuse(lambda:(),max_points=1)
    cache.process(frame(),10.01,pipeline);assert cache.entry is None
    cache=ScanResultReuse(lambda:())
    cache.process(frame(),10.01,lambda lf:(FilterResult(valid=False),None,None))
    assert cache.entry is None


def test_parameter_key_failure_discards_existing_cache():
    key=Mock(return_value={});cache=ScanResultReuse(key);cache.process(frame(),10.01,pipeline)
    key.side_effect=OSError()
    result=cache.process(frame(at=10.2),10.21,pipeline)
    assert not result.reused and cache.entry is None


def test_optional_cache_is_off_by_default(monkeypatch):
    monkeypatch.delenv('UAV_PERCEPTION_REUSE',raising=False)
    assert optional_scan_reuse(lambda:()) is None
    monkeypatch.setenv('UAV_PERCEPTION_REUSE','1')
    assert isinstance(optional_scan_reuse(lambda:()),ScanResultReuse)


def test_worker_duplicate_reuse_never_refreshes_snapshot_age(monkeypatch):
    from flight_modes.automatic_mode import PerceptionWorker
    clock=NS(now=10.);calls=[0]
    def read():
        calls[0]+=1;clock.now+=.01
        if calls[0]==5:worker._running=False
        return frame(at=clock.now)
    compute=Mock(side_effect=pipeline)
    worker=PerceptionWorker(NS(read=read),compute,clock=lambda:clock.now,scan_reuse=ScanResultReuse(lambda:()))
    monkeypatch.setattr('flight_modes.automatic_mode.time.sleep',lambda s:setattr(clock,'now',clock.now+s))
    worker._running=True;worker._run()
    assert compute.call_count==1 and worker.perception_reuse_count==4
    assert worker.get_latest_snapshot().received_mono==10.01
    clock.now+=1.
    assert worker.snapshot_age_s()>1.
    assert worker.get_latest_raw_frame().received_monotonic_seconds==10.01


def test_input_bit_changes_and_noncontiguous_arrays_do_not_hit():
    cache=ScanResultReuse(lambda:());a=frame();cache.process(a,10.01,pipeline)
    b=frame(at=10.2);b.point_cloud_sensor[0,1]=-0.
    assert not cache.process(b,10.21,pipeline).reused
    c=frame(at=10.3);c.point_cloud_sensor=c.point_cloud_sensor[::-1]
    assert not cache.process(c,10.31,pipeline).reused and cache.entry is None


def test_reused_processing_is_explicit_in_audit(tmp_path,monkeypatch):
    import json
    from flight_modes.automatic_mode import PerceptionWorker
    from control.perception_audit import PerceptionAudit
    clock=NS(now=10.);reads=[0]
    def read():
        clock.now+=.01;reads[0]+=1
        if reads[0]==2:worker._running=False
        return frame(at=clock.now)
    audit=PerceptionAudit(tmp_path/'trace.json','Drone1')
    worker=PerceptionWorker(NS(read=read),pipeline,clock=lambda:clock.now,audit=audit,
                            scan_reuse=ScanResultReuse(lambda:()))
    monkeypatch.setattr('flight_modes.automatic_mode.time.sleep',lambda s:setattr(clock,'now',clock.now+s))
    worker._running=True;worker._run();worker.shutdown()
    rows=json.loads(audit.path.read_text())['rows']
    assert rows[1]['processing_reused'] is True
    assert rows[1]['processed_source_received_s']==rows[0]['processed_source_received_s']
    assert rows[1]['received_s']>rows[0]['received_s']

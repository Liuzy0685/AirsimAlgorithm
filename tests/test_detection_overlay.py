import copy,json,time
from types import SimpleNamespace as NS
import numpy as np
import pytest
from mapping.detection_overlay import DetectionOverlay,validate_detection
from mapping.scene_display import SceneScanExport
from mapping.pointcloud_stream import ScanSpoolWriter
from mapping.service import MappingHub


def frame():
    return NS(frame_valid=True,raw_timestamp_ns=100,request_started_monotonic_seconds=9.9,
        point_cloud_sensor=np.array([[3.,0.,0.],[3.3,.1,0.],[3.6,-.1,0.],[0.,4.,0.],[0.,4.3,0.],[0.,4.6,0.]]),
        sensor_pose=dict(position=dict(x=10.,y=20.,z=-2.),orientation=dict(x=0.,y=0.,z=0.,w=1.)))


def detection(source='ground_preview'):
    overlay=DetectionOverlay();f=frame();dd=overlay.preview(f)
    world=f.point_cloud_sensor+np.array([10.,20.,-2.])
    return overlay.build(f,world,[0.,0.,0.,1.],directional=dd,source=source)


def test_detection_uses_existing_algorithm_sectors_and_unknown_stays_unknown():
    d=detection()
    front=next(s for s in d['sectors'] if s['name']=='front')
    assert front['has_return'] and front['distance_m']==pytest.approx(3.3015,abs=.01)
    assert front['azimuth_min_rad']==pytest.approx(-np.pi/8)
    back=next(s for s in d['sectors'] if s['name']=='back')
    assert not back['has_return'] and back['distance_m'] is None
    assert d['source']=='ground_preview' and d['flight_authorized'] is False
    assert d['valid_for_s']==2.


def test_controller_detection_must_belong_to_same_scan_and_preserves_point_six_age():
    overlay=DetectionOverlay();f=frame();dd=overlay.preview(f)
    d=detection('controller_perception')
    assert d['valid_for_s']==.6
    dd.raw_timestamp_ns+=1
    with pytest.raises(ValueError,match='match'):
        overlay.build(f,f.point_cloud_sensor,[0.,0.,0.,1.],directional=dd,source='controller_perception')


@pytest.mark.parametrize('change',[
    lambda d:d.update(flight_authorized=True),lambda d:d.update(valid_for_s=3),
    lambda d:d.update(orientation_xyzw=[0,0,0,2]),lambda d:d.update(current_points_ned_m=[0.] * 1803),
    lambda d:d['sectors'][0].update(distance_m=float('nan')),
    lambda d:d['sectors'][1].update(has_return=False,distance_m=40.)])
def test_invalid_or_overclaiming_detection_is_rejected(change):
    d=detection();change(d)
    with pytest.raises(ValueError):validate_detection(d)


def test_spool_snapshot_transports_detection_without_renewing_capture_time(tmp_path):
    writer=ScanSpoolWriter(tmp_path,'Drone1')
    d=detection('controller_perception')
    assert writer.submit(np.array([[1.,2.,-2.]]),[0.,0.,-2.],100,.4,detection=d)
    deadline=time.monotonic()+2
    while not writer.path.exists() and time.monotonic()<deadline:time.sleep(.01)
    scan=json.loads(writer.path.read_text(encoding='utf-8'));writer.close()
    assert time.time()*1000-scan['captured_unix_ms']>=400
    assert scan['detection']['valid_for_s']==.6
    hub=MappingHub(spool=writer.path);hub._accept(scan)
    import struct
    size=struct.unpack_from('<I',hub.packet)[0]
    header=json.loads(hub.packet[4:4+size])
    assert header['captured_unix_ms']==scan['captured_unix_ms']
    assert header['detection']==scan['detection']


def test_current_scan_highlight_is_bounded_and_export_failure_never_propagates():
    overlay=DetectionOverlay();f=frame();world=np.tile(f.point_cloud_sensor,(1000,1))
    d=overlay.build(f,world,[0.,0.,0.,1.])
    assert len(d['current_points_ned_m'])<=1800
    class Writer:
        def submit(self,*args,**kw):raise OSError('display disk full')
        def close(self):pass
    export=SceneScanExport(Writer(),clock=lambda:10.)
    assert export.submit(f) is False


def test_display_initialization_failure_keeps_existing_point_export(monkeypatch):
    from mapping import detection_overlay
    monkeypatch.setattr(detection_overlay,'DetectionOverlay',lambda:(_ for _ in ()).throw(OSError('preview config unreadable')))
    class Writer:
        def __init__(self):self.count=0
        def submit(self,*args,**kw):self.count+=1;return True
        def close(self):raise OSError('display close failure')
    writer=Writer();export=SceneScanExport(writer,clock=lambda:10.)
    assert export.submit(frame()) and writer.count==1
    export.close()

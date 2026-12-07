import json
from types import SimpleNamespace as NS
import numpy as np
from mapping.scene_display import SceneScanExport
from telemetry.scene_server import SceneSource

class Writer:
    def __init__(self):self.calls=[];self.closed=False
    def submit(self,*args):self.calls.append(args);return True
    def close(self):self.closed=True

def frame(stamp=10):
    return NS(frame_valid=True,raw_timestamp_ns=stamp,request_started_monotonic_seconds=9.9,
        point_cloud_sensor=np.zeros((10000,3)),sensor_pose={'position':dict(x=1.,y=2.,z=3.),'orientation':dict(x=0.,y=0.,z=0.,w=1.)})

def test_existing_scan_export_bounded_and_duplicate_does_not_refresh():
    writer=Writer();clock=[10.];export=SceneScanExport(writer,clock=lambda:clock[0])
    assert export.submit(frame());points,origin,stamp,age=writer.calls[0]
    assert len(points)<=4000 and np.allclose(points[0],origin) and abs(age-.1)<1e-6
    clock[0]=10.6
    assert not export.submit(frame()) and len(writer.calls)==1
    assert export.submit(frame(11))
    export.close();assert writer.closed

def test_export_rejects_invalid_or_old_frame_and_contains_writer_failure():
    writer=Writer();export=SceneScanExport(writer,clock=lambda:10.)
    bad=frame();bad.frame_valid=False;assert not export.submit(bad)
    old=frame();old.request_started_monotonic_seconds=1.;assert not export.submit(old)
    writer.submit=lambda *args:(_ for _ in ()).throw(OSError('disk full'))
    assert not export.submit(frame())

def source_for_collect(tmp_path):
    source=SceneSource.__new__(SceneSource);source.spool=tmp_path;source.scan_at=-float('inf')
    state=NS(landed_state=0,linear_velocity_ned_mps=[0.,0.,0.])
    source.provider=NS(get_snapshot=lambda:NS(states={'Drone1':state}))
    source.export=NS(submit=lambda f:True)
    return source,state

def test_ground_scan_is_paused_before_flight_without_rpc(tmp_path):
    source,state=source_for_collect(tmp_path);(tmp_path/'flight.active').touch()
    source.raw=NS(isApiControlEnabled=lambda **kw:False)
    source.lidar=NS(read=lambda:(_ for _ in ()).throw(AssertionError('extra LiDAR during flight')))
    source.collect();assert source.scan_mode=='controller_export'

def test_api_control_or_unstable_ground_blocks_extra_lidar(tmp_path):
    source,state=source_for_collect(tmp_path)
    source.raw=NS(isApiControlEnabled=lambda **kw:True)
    source.lidar=NS(read=lambda:(_ for _ in ()).throw(AssertionError('extra LiDAR')))
    source.collect();assert source.scan_mode=='controller_export'
    source.scan_at=-float('inf');state.linear_velocity_ned_mps=[1.,0.,0.]
    source.raw=NS(isApiControlEnabled=lambda **kw:False)
    source.collect();assert source.scan_mode=='ground_not_stable_no_scan'

def test_stationary_ground_can_publish_actual_scan(tmp_path):
    source,state=source_for_collect(tmp_path);calls=[]
    source.raw=NS(isApiControlEnabled=lambda **kw:False)
    source.lidar=NS(read=lambda:calls.append('read') or frame())
    source.collect();assert calls==['read'] and source.scan_mode=='ground_readonly'

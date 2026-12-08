import json
from types import SimpleNamespace as NS
import numpy as np
from mapping.scene_display import SceneScanExport
from telemetry.scene_server import SceneSource

class Writer:
    def __init__(self):self.calls=[];self.closed=False
    def submit(self,*args,**kwargs):self.calls.append(args);self.detection=kwargs.get('detection');return True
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


def test_stopped_simulator_is_not_reported_ready_from_old_connection(monkeypatch):
    import telemetry.scene_server as scene
    monkeypatch.setattr(scene.time,'monotonic',lambda:10.)
    gateway=NS(ready=True,last_received=9.9,error=None)
    assert scene.display_health(gateway)[0] is True
    gateway.last_received=7.
    ready,age,error=scene.display_health(gateway)
    assert not ready and age==3. and 'fresh telemetry' in error


def test_camera_uses_separate_client_and_one_second_budget(monkeypatch):
    import sys
    from adapters.airsim_client import AirSimClientAdapter
    import telemetry.scene_server as scene
    calls=[];clock=[10.]
    monkeypatch.setattr(scene.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(AirSimClientAdapter,'_ensure_airsim_importable',lambda:None)
    class Camera:
        def __init__(self,**kwargs):
            assert kwargs==dict(timeout_value=2)
            self.client=NS(close=lambda:None)
        def simGetImage(self,*args,**kwargs):calls.append(args);return b'png'
    monkeypatch.setitem(sys.modules,'airsim',NS(MultirotorClient=Camera,ImageType=NS(Scene=0)))
    source=SceneSource.__new__(SceneSource)
    from scripts.camera_service import CameraConfig
    source.camera_views=['first'];source.camera_states={'first':dict(image=None,at=0.,attempt=-float('inf'),error=None)}
    source.camera_raw=None;source.camera_origins=None;source.camera_last_rpc=-float('inf');source.camera_config=CameraConfig(interval_s=1.)
    source.raw=NS(simGetImage=lambda *a,**kw:(_ for _ in ()).throw(AssertionError('shared state client used')))
    assert source.camera()==(b'png',10.)
    clock[0]=10.5;source.camera();assert len(calls)==1
    clock[0]=11.;source.camera();assert len(calls)==2
    source.camera_raw.simGetImage=lambda *a,**kw:(_ for _ in ()).throw(TimeoutError('camera timeout'))
    clock[0]=12.;source.camera()
    assert source.camera_states['first']['error']=='camera timeout' and source.camera_raw is None


def test_city_camera_http_active_contract_and_frame(monkeypatch,tmp_path):
    import asyncio
    from aiohttp.test_utils import TestClient,TestServer
    import telemetry.scene_server as scene
    class Source:
        def __init__(self,*args):
            self.mission=NS(value={'map_asset':'/Game/CityMaps/ModularLowPolyCity'})
            self.camera_views=['first','third'];self.camera_states={v:dict(at=0.,error=None) for v in self.camera_views}
        def camera(self,view):
            self.camera_states[view]['at']=scene.time.monotonic()
            return b'\x89PNG\r\n\x1a\n',self.camera_states[view]['at']
        def close_camera(self):pass
    async def upstream(self):
        self.ready=True
        while not self.stop_event.is_set():await asyncio.sleep(.01)
    monkeypatch.setattr(scene,'SceneSource',Source)
    monkeypatch.setattr(scene.SceneGateway,'upstream_loop',upstream)
    async def check():
        app=scene.make_app(NS(spool=str(tmp_path),settings_json='',mission_profile='',blocks_project=''))
        async with TestClient(TestServer(app)) as client:
            await asyncio.sleep(.02)
            response=await client.get('/api/cameras')
            assert (await response.json())['Drone1']['first']['active'] is False
            response=await client.post('/api/cameras/active',json=dict(cameras=[dict(vehicle='Drone1',view='first')],fps=1))
            assert response.status==200
            response=await client.get('/frame/Drone1/first')
            assert response.status==200 and await response.read()==b'\x89PNG\r\n\x1a\n'
            response=await client.get('/api/cameras')
            first=(await response.json())['Drone1']['first']
            assert first['active'] and first['status']=='online' and first['effective_fps_limit']==1
            response=await client.post('/api/cameras/active',json=dict(cameras=[dict(vehicle='Drone1',view=v) for v in ('first','third')],fps=1))
            assert response.status==200
            responses=await asyncio.gather(client.get('/frame/Drone1/first'),client.get('/frame/Drone1/third'))
            assert all(r.status==200 for r in responses)
            for r in responses:await r.read()
            response=await client.get('/api/cameras')
            assert (await response.json())['Drone1']['third']['active']
            response=await client.post('/api/cameras/active',json=dict(cameras=[dict(vehicle='Drone1',view='third')],fps=1))
            assert response.status==200
            response=await client.get('/frame/Drone1/first');assert response.status==503
            response=await client.post('/api/cameras/active',json=dict(cameras=[dict(vehicle='Drone2',view='third')],fps=1))
            assert response.status==400
    asyncio.run(check())

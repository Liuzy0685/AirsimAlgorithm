"""City single-vehicle display server. Read-only; never provides a flight API."""
import argparse,asyncio,json,logging,time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from aiohttp import web
from adapters.airsim_client import AirSimClientAdapter
from control.scene_mission import SceneMission
from coordination.coordinate_transform import CoordinateTransformer
from coordination.state_provider import StateProvider
from sensors.state_reader import StateReader
from sensors.lidar_reader import LidarReader
from mapping.pointcloud_stream import ScanSpoolWriter
from mapping.scene_display import SceneScanExport
from mapping.service import MappingHub
from telemetry.server import TelemetryGateway,load_config,create_app
from telemetry.project_adapter import snapshot_to_swarm_frame
from telemetry.protocol import snapshot_to_telemetry
from dataclasses import replace

ROOT=Path(__file__).resolve().parents[1]
LOG=logging.getLogger('city_display')

class SceneSource:
    def __init__(self,settings,mission,project,spool):
        self.settings=settings;self.mission=SceneMission.load(mission,project,settings)
        self.spool=Path(spool);self.adapter=None;self.export=None
        self.image=None;self.image_at=0.;self.camera_attempt_at=-float('inf');self.scan_at=-float('inf');self.scan_mode='waiting'
        self.camera_raw=None;self.camera_error=None
    def connect(self):
        self.adapter=AirSimClientAdapter(readonly=True);self.adapter.connect()
        self.raw=self.adapter.get_raw_client()
        checked=self.mission.verify(self.raw)
        self.goal=[*checked['goal_xy'],-2.]
        tf=CoordinateTransformer.from_settings_json(self.settings,['Drone1'])
        if not tf.validate(self.raw).validated:raise ValueError('city display coordinate validation failed')
        self.provider=StateProvider({'Drone1':StateReader(self.adapter,vehicle_name='Drone1')},tf,allow_legacy_readiness=True)
        self.lidar=LidarReader(self.adapter,vehicle_name='Drone1',lidar_name='LidarSensor1')
        self.export=SceneScanExport(ScanSpoolWriter(self.spool,'Drone1'))
    def collect(self):
        snap=self.provider.get_snapshot();state=snap.states.get('Drone1')
        if time.monotonic()-self.scan_at>=1.:
            self.scan_at=time.monotonic()
            paused=(self.spool/'flight.active').exists()
            api=self.raw.isApiControlEnabled(vehicle_name='Drone1')
            stable=state is not None and state.landed_state==0 and sum(v*v for v in state.linear_velocity_ned_mps)<=.05**2
            if paused or api:
                self.scan_mode='controller_export'
            elif stable:
                self.scan_mode='ground_readonly';self.export.submit(self.lidar.read())
            else:self.scan_mode='ground_not_stable_no_scan'
        return snap
    def camera(self):
        if time.monotonic()-self.camera_attempt_at<1.:return self.image,self.image_at
        self.camera_attempt_at=time.monotonic()
        try:
            # Image rendering must never occupy the telemetry/state RPC thread.
            # The SDK default timeout is one hour; bound this display-only client.
            if self.camera_raw is None:
                AirSimClientAdapter._ensure_airsim_importable()
                import airsim
                self.camera_raw=airsim.MultirotorClient(timeout_value=2)
            import airsim
            image=self.camera_raw.simGetImage('0',airsim.ImageType.Scene,vehicle_name='Drone1')
            if not image:raise ValueError('Camera returned an empty image')
            self.image=bytes(image);self.image_at=time.monotonic();self.camera_error=None
        except Exception as exc:
            self.camera_error=str(exc)
            self.close_camera()
        return self.image,self.image_at
    def close_camera(self):
        if self.camera_raw is not None:
            try:self.camera_raw.client.close()
            except Exception:pass
            self.camera_raw=None
    def close(self):
        if self.export:self.export.close()
        if self.adapter:self.adapter.close()

class SceneGateway(TelemetryGateway):
    def __init__(self,config,source):
        super().__init__(config);self.source=source;self.ready=False;self.error=None
        self.executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='city-display-rpc')
        self.camera_executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='city-camera-rpc')
    async def upstream_loop(self):
        loop=asyncio.get_running_loop()
        try:
            await loop.run_in_executor(self.executor,self.source.connect)
            self.ready=True;self.upstream_connected=True
            while not self.stop_event.is_set():
                try:
                    snapshot=await loop.run_in_executor(self.executor,self.source.collect)
                    frame=snapshot_to_swarm_frame(snapshot,vehicle_names=['Drone1'],producer_id='city-display-readonly',stream_id=self.stream_id,
                        display={'goal':{'position_ned_m':self.source.goal,'label':'MissionEnd'},'coordination_state':'UNKNOWN'})
                    self.latest=snapshot_to_telemetry(frame).as_dict();self.last_received=time.monotonic();self.error=None
                except Exception as exc:
                    self.error=str(exc);LOG.warning('Display read unavailable: %s',exc)
                await asyncio.sleep(.2)
        except Exception as exc:
            self.error=str(exc);LOG.exception('City display admission failed')
        finally:
            self.ready=False;self.upstream_connected=False
            await loop.run_in_executor(self.executor,self.source.close)
    async def stop(self,app):
        await super().stop(app)
        await asyncio.get_running_loop().run_in_executor(self.camera_executor,self.source.close_camera)
        self.executor.shutdown(wait=False,cancel_futures=True)
        self.camera_executor.shutdown(wait=False,cancel_futures=True)

def make_app(args):
    spool=Path(args.spool).resolve()
    cfg=replace(load_config(),expected_producer='city-display-readonly')
    source=SceneSource(args.settings_json,args.mission_profile,args.blocks_project,spool)
    gateway=SceneGateway(cfg,source)
    app=create_app(cfg,mapping=MappingHub(spool=spool/'Drone1.scan.json'),gateway=gateway)
    camera_lock=asyncio.Lock();selection={'active':False}
    async def status(request):
        return web.json_response(dict(mode='city_readonly',map_asset=source.mission.value['map_asset'],vehicle_names=['Drone1'],
            ready=gateway.ready,error=gateway.error,scan_mode=source.scan_mode,flight_enabled=False,camera_views=['first'],camera_fps=1))
    async def cameras(request):
        return web.json_response({'Drone1':{'first':{'active':selection['active'],
            'status':'offline' if source.camera_error else ('online' if source.image_at and time.monotonic()-source.image_at<3 else 'waiting'),
            'error':source.camera_error,'effective_fps_limit':1,
            'captured_at_unix_ms':int((time.time()-(time.monotonic()-source.image_at))*1000) if source.image_at else 0},
            'third':{'active':False,'status':'offline','error':'City shared settings do not configure an external third-person camera'}},'_meta':{'fps':1}})
    async def active(request):
        body=await request.json();cameras=body.get('cameras',[])
        if body.get('fps',1)!=1 or any(c!={'vehicle':'Drone1','view':'first'} for c in cameras):
            raise web.HTTPBadRequest(text='City display supports Drone1 first-person only, at 1 FPS')
        selection['active']=bool(cameras)
        return web.json_response({'active':{'mode':'custom','cameras':cameras,'fps':1}})
    async def image(request):
        if request.match_info['vehicle']!='Drone1' or request.match_info['view']!='first':raise web.HTTPNotFound()
        if not gateway.ready or not selection['active']:raise web.HTTPServiceUnavailable(text='Camera inactive or simulator unavailable')
        if camera_lock.locked():raise web.HTTPTooManyRequests()
        async with camera_lock:
            data,at=await asyncio.get_running_loop().run_in_executor(gateway.camera_executor,source.camera)
        if not data or time.monotonic()-at>3:raise web.HTTPServiceUnavailable(text='Camera stale')
        return web.Response(body=data,content_type='image/png',headers={'Cache-Control':'no-store','X-Captured-At-Unix-Ms':str(int((time.time()-(time.monotonic()-at))*1000))})
    app.router.add_get('/scene/status',status);app.router.add_get('/api/cameras',cameras)
    app.router.add_post('/api/cameras/active',active);app.router.add_get('/frame/{vehicle}/{view}',image)
    return app

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--settings-json',default=str(ROOT/'configs/city/modular_low_poly_city/settings_1.json'))
    p.add_argument('--mission-profile',default=str(ROOT/'configs/city/modular_low_poly_city/mission.json'))
    p.add_argument('--blocks-project',default=str(ROOT.parent/'Map/CityAirSimSandbox/Blocks.uproject'))
    p.add_argument('--spool',default=str(ROOT/'runs/city_display/live'))
    args=p.parse_args();logging.basicConfig(level=logging.INFO)
    web.run_app(make_app(args),host='127.0.0.1',port=8000)
if __name__=='__main__':main()

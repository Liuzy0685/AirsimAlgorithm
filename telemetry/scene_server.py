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
from scripts.camera_service import CameraConfig, capture_view, _load_vehicle_origins

ROOT=Path(__file__).resolve().parents[1]
LOG=logging.getLogger('city_display')

def display_health(gateway):
    age=None if gateway.last_received is None else max(0.,time.monotonic()-gateway.last_received)
    fresh=gateway.ready and age is not None and age<=2.
    return fresh,age,gateway.error or (None if fresh else 'No fresh telemetry; simulator may be stopped or disconnected')

class SceneSource:
    def __init__(self,settings,mission,project,spool):
        self.settings=settings;self.mission=SceneMission.load(mission,project,settings)
        self.spool=Path(spool);self.adapter=None;self.export=None
        self.scan_at=-float('inf');self.scan_mode='waiting'
        self.camera_raw=None;self.camera_origins=None;self.camera_last_rpc=-float('inf')
        self.camera_views=['first']+(['third'] if 'Drone1Third' in self.mission.settings.get('ExternalCameras',{}) else [])
        self.camera_states={view:dict(image=None,at=0.,attempt=-float('inf'),error=None) for view in self.camera_views}
        self.camera_config=CameraConfig(interval_s=1.,third_distance_m=4.,third_height_m=2.5,max_total_fps=2.)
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
    def camera(self,view='first'):
        if view not in self.camera_views:raise ValueError('City camera is not configured')
        state=self.camera_states[view]
        if time.monotonic()-state['attempt']<1.:return state['image'],state['at']
        # Global budget is two captures/second, even when both views are selected.
        delay=.5-(time.monotonic()-self.camera_last_rpc)
        if delay>0:time.sleep(delay)
        state['attempt']=self.camera_last_rpc=time.monotonic()
        try:
            # Image rendering must never occupy the telemetry/state RPC thread.
            # The SDK default timeout is one hour; bound this display-only client.
            if self.camera_raw is None:
                AirSimClientAdapter._ensure_airsim_importable()
                import airsim
                self.camera_raw=airsim.MultirotorClient(timeout_value=2)
            if view=='third' and self.camera_origins is None:
                runtime=json.loads(self.camera_raw.getSettingsString())
                if runtime.get('ExternalCameras',{}).get('Drone1Third')!=self.mission.settings['ExternalCameras']['Drone1Third']:
                    raise ValueError('Restart AirSim with the shared city settings: Drone1Third is missing or changed')
                self.camera_origins=_load_vehicle_origins(self.camera_raw,['Drone1'])
            origin=self.camera_origins['Drone1'] if self.camera_origins is not None else (0.,0.,0.,0.)
            image=capture_view(self.camera_raw,'Drone1',view,self.camera_config,origin)
            state.update(image=image,at=time.monotonic(),error=None)
        except Exception as exc:
            state['error']=str(exc)
            self.close_camera()
        return state['image'],state['at']
    def close_camera(self):
        if self.camera_raw is not None:
            try:self.camera_raw.client.close()
            except Exception:pass
            self.camera_raw=None
            self.camera_origins=None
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
    camera_lock=asyncio.Lock();selection=set();pending=set()
    async def status(request):
        ready,age,error=display_health(gateway)
        return web.json_response(dict(mode='city_readonly',map_asset=source.mission.value['map_asset'],vehicle_names=['Drone1'],
            ready=ready,error=error,state_age_s=age,scan_mode=source.scan_mode,flight_enabled=False,camera_views=source.camera_views,camera_fps=1,camera_max_total_fps=2))
    async def cameras(request):
        views={}
        for view in ('first','third'):
            if view not in source.camera_views:
                views[view]=dict(active=False,status='offline',error='Camera not configured in shared settings')
                continue
            item=source.camera_states[view];at=item['at']
            views[view]=dict(active=view in selection,status='offline' if item['error'] else ('online' if at and time.monotonic()-at<3 else 'waiting'),
                error=item['error'],effective_fps_limit=1,captured_at_unix_ms=int((time.time()-(time.monotonic()-at))*1000) if at else 0)
        return web.json_response({'Drone1':views,'_meta':dict(fps=1,max_total_fps=2)})
    async def active(request):
        body=await request.json();cameras=body.get('cameras',[])
        if (not isinstance(cameras,list) or len(cameras)>2 or type(body.get('fps',1)) is not int or body.get('fps',1)!=1
            or any(not isinstance(c,dict) or set(c)!={'vehicle','view'} or c['vehicle']!='Drone1' or c['view'] not in source.camera_views for c in cameras)
            or len({c['view'] for c in cameras})!=len(cameras)):
            raise web.HTTPBadRequest(text='Select configured Drone1 cameras, at 1 FPS per view')
        selection.clear();selection.update(c['view'] for c in cameras)
        return web.json_response({'active':{'mode':'custom','cameras':cameras,'fps':1}})
    async def image(request):
        view=request.match_info['view']
        if request.match_info['vehicle']!='Drone1' or view not in source.camera_views:raise web.HTTPNotFound()
        if not gateway.ready or view not in selection:raise web.HTTPServiceUnavailable(text='Camera inactive or simulator unavailable')
        if view in pending:raise web.HTTPTooManyRequests()
        pending.add(view)
        try:
            async with camera_lock:
                if view not in selection:raise web.HTTPServiceUnavailable(text='Camera deselected')
                job=asyncio.get_running_loop().run_in_executor(gateway.camera_executor,source.camera,view)
                try:data,at=await asyncio.shield(job)
                except asyncio.CancelledError:
                    await job
                    raise
        finally:pending.discard(view)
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

"""Real C app HTTP/WS observer fixture. No flight API, no browser-FPS claims."""
import argparse,asyncio,json,logging,sys,time
from pathlib import Path
from dataclasses import replace
ROOT=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(ROOT))
from aiohttp import web,ClientSession,ClientTimeout,WSMsgType
from telemetry.server import create_app,load_config
from mapping.service import MappingHub

async def main(args):
    folder=Path(args.output).resolve();folder.mkdir(parents=True,exist_ok=False)
    stats=dict(scope='real_C_backend_API_load_not_browser_rendering',camera_count=args.cameras,
        requested_fps_per_camera=5 if args.cameras else 0,global_camera_budget_fps=10,capture_utilization=args.capture_utilization,
        ws_frames={'mapping':0,'telemetry':0},ws_binary_frames={'mapping':0,'telemetry':0},ws_bytes={'mapping':0,'telemetry':0},
        camera_distinct_captures={},camera_capture_times_ms={},camera_http_ok=0,camera_http_errors=0,errors=[],samples=[])
    runners=[];tasks=[]
    async def consume(session,path,label):
        try:
            async with session.ws_connect('http://127.0.0.1:8001'+path,max_msg_size=4*1024*1024) as socket:
                async for msg in socket:
                    if msg.type in (WSMsgType.TEXT,WSMsgType.BINARY):
                        stats['ws_frames'][label]+=1;stats['ws_bytes'][label]+=len(msg.data.encode('utf-8') if isinstance(msg.data,str) else msg.data)
                        if msg.type==WSMsgType.BINARY:stats['ws_binary_frames'][label]+=1
        except asyncio.CancelledError:raise
        except Exception as exc:stats['errors'].append(label+':'+type(exc).__name__)
    try:
        mapping=MappingHub(spool=args.spool)
        app=create_app(replace(load_config(),frontend_port=8001),mapping=mapping)
        runner=web.AppRunner(app,access_log=None);await runner.setup();runners.append(runner)
        await web.TCPSite(runner,'127.0.0.1',8001).start()
        selected=[]
        if args.cameras:
            from scripts.camera_service import CameraHub,CameraConfig,create_app as camera_app,validate_external_camera_settings,_import_airsim
            client=_import_airsim().MultirotorClient(timeout_value=3)
            names=['Drone'+str(i) for i in range(1,6)]
            validate_external_camera_settings(client,names)
            hub=CameraHub(client,names,CameraConfig(port=8781,max_total_fps=10,capture_utilization=args.capture_utilization))
            runner=web.AppRunner(camera_app(hub),access_log=None);await runner.setup();runners.append(runner)
            await web.TCPSite(runner,'127.0.0.1',8781).start()
            selected=[dict(vehicle=n,view=v) for n in (names if args.cameras==10 else names[:1]) for v in ('first','third')]
        async with ClientSession(timeout=ClientTimeout(total=5)) as session:
            if selected:
                async with session.post('http://127.0.0.1:8781/api/cameras/active',json=dict(mode='custom',cameras=selected,fps=5)) as response:
                    response.raise_for_status();await response.read()
            tasks=[asyncio.create_task(consume(session,'/ws/mapping','mapping')),asyncio.create_task(consume(session,'/ws/telemetry','telemetry'))]
            (folder/'ready.json').write_text(json.dumps(dict(ready=True,cameras=selected,scope=stats['scope'])),encoding='utf-8')
            print('Observer ready: '+str(folder),flush=True)
            started=time.monotonic();next_status=started
            async def image(item):
                try:
                    url='http://127.0.0.1:8781/frame/'+item['vehicle']+'/'+item['view']
                    async with session.get(url) as response:
                        data=await response.read()
                        if response.status==200 and data.startswith(b'\x89PNG'):
                            stats['camera_http_ok']+=1
                            key=item['vehicle']+'/'+item['view']
                            stamp=int(response.headers.get('X-Captured-At-Unix-Ms','0'))
                            times=stats['camera_capture_times_ms'].setdefault(key,[])
                            if stamp>0 and (not times or stamp>times[-1]):
                                times.append(stamp)
                                stats['camera_distinct_captures'][key]=len(times)
                            path=folder/(item['vehicle']+'_'+item['view']+'.png')
                            if time.monotonic()-started>30 and not path.exists():path.write_bytes(data)
                        else:stats['camera_http_errors']+=1
                except Exception:stats['camera_http_errors']+=1
            while not (folder/'STOP').exists():
                now=time.monotonic()
                if now>=next_status:
                    sample=dict(elapsed_s=now-started,unix_ms=int(time.time()*1000))
                    async with session.get('http://127.0.0.1:8001/mapping/status') as response:sample['mapping']=await response.json()
                    if selected:
                        async with session.get('http://127.0.0.1:8781/api/cameras') as response:sample['cameras']=await response.json()
                    stats['samples'].append(sample);next_status=now+1
                    (folder/'progress.json').write_text(json.dumps(dict(elapsed_s=now-started,ws_frames=stats['ws_frames'],ws_binary_frames=stats['ws_binary_frames'],mapping=sample['mapping'],camera_http_ok=stats['camera_http_ok'])),encoding='utf-8')
                if selected:await asyncio.gather(*(image(item) for item in selected))
                await asyncio.sleep(.2)
            for task in tasks:task.cancel()
            await asyncio.gather(*tasks,return_exceptions=True)
    finally:
        for task in tasks:task.cancel()
        await asyncio.gather(*tasks,return_exceptions=True)
        for runner in reversed(runners):await runner.cleanup()
        (folder/'result.json').write_text(json.dumps(stats,indent=2)+'\n',encoding='utf-8')
        print('Observer stopped; frames='+json.dumps(stats['ws_frames']),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);parser.add_argument('--spool',required=True)
    parser.add_argument('--cameras',type=int,choices=[0,2,10],default=0)
    parser.add_argument('--capture-utilization',type=float,default=.5)
    logging.basicConfig(level=logging.WARNING)
    asyncio.run(main(parser.parse_args()))

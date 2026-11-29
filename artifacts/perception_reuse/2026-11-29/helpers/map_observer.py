"""Normal independent WS consumer. Never generates browser render reports."""
import asyncio,json,struct,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
folder=Path(sys.argv[1])
sys.path.insert(0,str(Path(__file__).resolve().parent/'backends'/folder.name))
from dataclasses import replace
from aiohttp import web,ClientSession,WSMsgType
from telemetry.server import create_app,load_config
from mapping.service import MappingHub
hub=MappingHub(spool=folder/'spool/Drone1.scan.json',record=folder/'recorded_scans.jsonl')
app=create_app(replace(load_config(),frontend_port=8002),mapping=hub)
progress={'source':'independent_websocket_consumer_not_browser','snapshots':0,'rows':[]}
async def consume():
 async with ClientSession() as client:
  async with client.ws_connect('http://127.0.0.1:8002/ws/mapping',origin='http://127.0.0.1:8002') as ws:
   (folder/'subscriber.ready').touch()
   async for message in ws:
    if message.type!=WSMsgType.BINARY:continue
    size=struct.unpack('<I',message.data[:4])[0];h=json.loads(message.data[4:4+size])
    assert h['frame']=='world_ned' and h['mode']=='live' and h['source_kind']=='live'
    assert h['point_count']<=24000 and len(message.data)==4+size+12*h['point_count']
    progress['snapshots']+=1
    progress['rows'].append(dict(revision=h['revision'],points=h['point_count'],
     receive_source_age_ms=time.time()*1000-h['captured_unix_ms'],timing=h.get('timing')))
    assert len(progress['rows'])<=1000,'bounded validation duration exceeded'
    (folder/'subscriber.progress.json').write_text(json.dumps(progress,indent=2)+'\n',encoding='utf-8')
async def main():
 runner=web.AppRunner(app,shutdown_timeout=2);await runner.setup();await web.TCPSite(runner,'127.0.0.1',8002).start()
 task=asyncio.create_task(consume())
 try:
  while not (folder/'map.stop').exists():
   if task.done():await task;raise RuntimeError('subscriber stopped unexpectedly')
   await asyncio.sleep(.25)
 finally:
  task.cancel();await asyncio.gather(task,return_exceptions=True)
  (folder/'subscriber.json').write_text(json.dumps(progress,indent=2)+'\n',encoding='utf-8')
  reports={k:list(v['samples']) for k,v in hub.render_reports.items()}
  (folder/'browser_render.json').write_text(json.dumps({'reports':reports,'mapping_status':hub.status(),
    'source':'browser_self_report_if_present_no_browser_claim','independent_gpu_measurement':False},indent=2)+'\n',encoding='utf-8')
  await runner.cleanup()
asyncio.run(main())

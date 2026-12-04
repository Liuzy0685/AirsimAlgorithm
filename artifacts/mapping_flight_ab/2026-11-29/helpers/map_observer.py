import asyncio,json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from aiohttp import web,ClientSession,WSMsgType
from mapping.service import MappingHub,attach_mapping
folder=Path(sys.argv[1]);hub=MappingHub(spool=folder/'spool/Drone1.scan.json',record=folder/'recorded_scans.jsonl');app=web.Application();attach_mapping(app,hub)
async def main():
 runner=web.AppRunner(app);await runner.setup();await web.TCPSite(runner,'127.0.0.1',8001).start()
 report={'frames':0,'bytes':0,'statuses':{},'point_counts':[],'source_ages_ms':[]}
 try:
  async with ClientSession() as c:
   async with c.ws_connect('http://127.0.0.1:8001/ws/mapping',origin='http://127.0.0.1:8001') as w:
    while not (folder/'map.stop').exists():
     try:m=await w.receive(timeout=1)
     except asyncio.TimeoutError:continue
     if m.type==WSMsgType.BINARY:
      import struct
      n=struct.unpack('<I',m.data[:4])[0];head=json.loads(m.data[4:4+n]);assert head['mode']=='live' and head['source_kind']=='live'
      report['frames']+=1;report['bytes']+=len(m.data);report['point_counts'].append(head['point_count']);report['source_ages_ms'].append(time.time()*1000-head['captured_unix_ms'])
     elif m.type==WSMsgType.TEXT:
      state=json.loads(m.data)['state'];report['statuses'][state]=report['statuses'].get(state,0)+1
 finally:
  report['final_status']=hub.status();(folder/'map_metrics.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8');await runner.cleanup()
asyncio.run(main())

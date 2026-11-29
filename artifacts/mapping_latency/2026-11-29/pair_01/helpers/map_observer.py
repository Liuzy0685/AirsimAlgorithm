import asyncio,json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(Path(__file__).resolve().parent/'backends'/Path(sys.argv[1]).name))
from dataclasses import replace
from aiohttp import web
from telemetry.server import create_app,load_config
from mapping.service import MappingHub
folder=Path(sys.argv[1]);hub=MappingHub(spool=folder/'spool/Drone1.scan.json',record=folder/'recorded_scans.jsonl')
app=create_app(replace(load_config(),frontend_port=8000),mapping=hub)
async def main():
 runner=web.AppRunner(app,shutdown_timeout=2);await runner.setup();await web.TCPSite(runner,'127.0.0.1',8000).start()
 try:
  while not (folder/'map.stop').exists():await asyncio.sleep(.25)
 finally:
  reports={k:list(v['samples']) for k,v in hub.render_reports.items()}
  (folder/'browser_render.json').write_text(json.dumps({'reports':reports,'mapping_status':hub.status(),'mapping_subscribers':hub.clients,'source':'browser_self_report','independent_gpu_measurement':False},indent=2)+'\n',encoding='utf-8')
  await runner.cleanup()
asyncio.run(main())

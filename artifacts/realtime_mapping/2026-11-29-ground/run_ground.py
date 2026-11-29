import json,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
from scripts.run_coordination_suite import hidden,port_open
from scripts.capture_mapping_ground import ground_check
OUT=Path(__file__).resolve().parent
names=[f'Drone{i}' for i in range(1,6)]
assert not any(port_open(p) for p in (41451,8765,8780)),'existing flight/state/camera service'
ue_path=Path(r'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe')
project=Path(r'D:\30817\Adrone\blocks\Blocks.uproject')
cmd=[str(ue_path),str(project),'/Game/FlyingCPP/Maps/FlyingExampleMap','-game','-settings='+str(ROOT/'configs/acceptance/settings_5.json'),'-windowed','-ResX=960','-ResY=540','-NoSound','-unattended','-abslog='+str(OUT/'ue.log')]
with (OUT/'ue_stdout.log').open('w',encoding='utf-8') as log:
 ue=subprocess.Popen(cmd,cwd=ROOT,stdout=log,stderr=log,**hidden())
client=None;ground=False;report={'mode':'real_lidar_ground_only_no_api_acquisition','ue_pid':ue.pid,'success':False}
try:
 deadline=time.monotonic()+90
 while not port_open(41451):
  if ue.poll() is not None or time.monotonic()>deadline:raise RuntimeError('UE startup failed')
  time.sleep(.25)
 AirSimClientAdapter._ensure_airsim_importable();import airsim
 client=airsim.MultirotorClient(timeout_value=10)
 for i in range(10):
  try:initial=ground_check(client,names);break
  except RuntimeError:
   if i==9:raise
   time.sleep(.5)
 report['initial_ground']=initial
 cli=[sys.executable,'-X','utf8',str(ROOT/'scripts/capture_mapping_ground.py'),'--settings-json','configs/acceptance/settings_5.json','--map-manifest','configs/operator/flying_example.json','--blocks-project',str(project),'--engine-log',str(OUT/'ue.log'),'--samples','16','--output',str(OUT/'actual_lidar.jsonl'),'--spool',str(OUT/'live/Drone1.scan.json'),'--report',str(OUT/'capture_report.json')]
 result=subprocess.run(cli,cwd=ROOT,capture_output=True,text=True,encoding='utf-8',timeout=100)
 (OUT/'capture_stdout.txt').write_text(result.stdout,encoding='utf-8');(OUT/'capture_stderr.txt').write_text(result.stderr,encoding='utf-8')
 report['capture_returncode']=result.returncode
 data=json.loads((OUT/'capture_report.json').read_text(encoding='utf-8'))
 report['success']=bool(result.returncode==0 and data['success'])
 report['capture_error']=data.get('error')
 report['scan_count']=len(data.get('samples',[]))
finally:
 if client is not None:
  try:
   report['final_ground']=ground_check(client,names);ground=True
   client.simRunConsoleCommand('quit')
  except Exception as exc:report['final_ground_error']=str(exc)
  client.client.close()
 report['final_ground_released']=ground
 if ground:
  ue.wait(timeout=30);report['ue_exited']=ue.returncode is not None
 (OUT/'validation.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
 print(json.dumps({k:v for k,v in report.items() if k not in ('initial_ground','final_ground')}),flush=True)

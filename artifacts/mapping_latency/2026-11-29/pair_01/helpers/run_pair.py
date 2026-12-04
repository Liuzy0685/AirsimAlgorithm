"""Owned dual-UAV mapping export pilot. No scene/config edits; stop on unverified cleanup."""
import asyncio,hashlib,json,os,subprocess,sys,time,uuid,urllib.request
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
from scripts.run_coordination_suite import hidden,port_open
from scripts.capture_mapping_ground import ground_check
from scripts.check_mission_endpoints import check
from coordination.operator_common import OperatorMap,atomic_json
from coordination.operator_map_runtime import verify_map
from types import SimpleNamespace
OUT=Path(__file__).resolve().parent
UE=Path(r'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe');PROJECT=Path(r'D:\30817\Adrone\blocks\Blocks.uproject')
SETTINGS=ROOT/'configs/acceptance/settings_2.json';SWARM=ROOT/'configs/acceptance/swarm_2_navigation.yaml';FORMATION=ROOT/'configs/acceptance/formation_2.yaml';MAP=ROOT/'configs/operator/flying_example.json'

def run_case(version):
 enabled=True;label=version;folder=OUT/label;folder.mkdir(exist_ok=False)
 assert not any(port_open(p) for p in (41451,8765,8780,8000)),'existing service'
 endpoint=check(SETTINGS,SWARM,FORMATION,MAP);atomic_json(folder/'endpoint.json',endpoint)
 assert endpoint['valid'],'invalid endpoint'
 env=os.environ.copy();env.pop('UAV_MAPPING_SPOOL',None);env.pop('UAV_MAPPING_VEHICLE',None)
 env['UAV_GATEWAY_AUDIT']=str(folder/'dispatch_audit')
 if enabled:env.update(UAV_MAPPING_SPOOL=str(folder/'spool'),UAV_MAPPING_VEHICLE='Drone1')
 command=[str(UE),str(PROJECT),'/Game/FlyingCPP/Maps/FlyingExampleMap','-game','-settings='+str(SETTINGS),'-windowed','-ResX=960','-ResY=540','-NoSound','-unattended','-abslog='+str(folder/'ue.log')]
 meta={'label':label,'export_enabled':enabled,'backend_version':version,'backend_sha256':{n:hashlib.sha256((OUT/'backends'/version/'mapping'/n).read_bytes()).hexdigest() for n in ('service.py','pointcloud_stream.py')},'source_parent':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'config_hashes':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (SETTINGS,SWARM,FORMATION,MAP)},'extra_cameras':0,'browser_preview':'Actual user-opened browser in live mode; browser self-reported rendering observations recorded','ue_command':command}
 ue=observer=mapper=None;client=None;verified=False;handles=[]
 try:
  log=(folder/'ue_stdout.log').open('w',encoding='utf-8');handles.append(log);ue=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=log,**hidden());meta['ue_pid']=ue.pid;atomic_json(folder/'ownership.json',meta)
  deadline=time.monotonic()+90
  while not port_open(41451):
   if ue.poll() is not None or time.monotonic()>deadline:raise RuntimeError('UE startup failed')
   time.sleep(.25)
  AirSimClientAdapter._ensure_airsim_importable();import airsim
  client=airsim.MultirotorClient(timeout_value=10)
  stable=0;deadline=time.monotonic()+20
  while stable<3 and time.monotonic()<deadline:
   try:
    meta['initial_ground']=ground_check(client,['Drone1','Drone2']);stable+=1
   except RuntimeError:stable=0
   time.sleep(.3)
  if stable<3:raise RuntimeError('fleet did not settle landed/unowned/stationary')
  assert json.loads(client.getSettingsString())['Vehicles']==json.loads(SETTINGS.read_text())['Vehicles']
  profile=SimpleNamespace(map=OperatorMap(json.loads(MAP.read_text())),blocks_project=PROJECT,engine_log=folder/'ue.log');verify_map(profile,client);meta['runtime_map_verified']=True
  log=(folder/'mapper.log').open('w',encoding='utf-8');handles.append(log)
  mapper=subprocess.Popen([sys.executable,'-X','utf8',str(OUT/'map_observer.py'),str(folder)],cwd=ROOT,env=env,stdout=log,stderr=log,**hidden());meta['mapper_pid']=mapper.pid
  deadline=time.monotonic()+15
  while not port_open(8000):
   if mapper.poll() is not None or time.monotonic()>deadline:raise RuntimeError('map observer startup failed')
   time.sleep(.1)
  deadline=time.monotonic()+25
  while True:
   with urllib.request.urlopen('http://127.0.0.1:8000/mapping/render-stats',timeout=3) as response:render=json.load(response)
   samples=[row for rows in render['clients'].values() for row in rows if row['session_id']==render['session_id'] and row['visible'] and row['in_view'] and not row['paused'] and row['fps']>5]
   if len(samples)>=2:meta['browser_ready']=samples[-1];break
   if time.monotonic()>deadline:raise RuntimeError('browser not visibly reporting; no controllers launched')
   time.sleep(.5)
  cmd=[sys.executable,'-X','utf8',str(ROOT/'scripts/run_swarm_acceptance.py'),'--settings-json',str(SETTINGS),'--swarm-config',str(SWARM),'--formation-config',str(FORMATION),'--map-manifest',str(MAP),'--map-label','FlyingCPP/Maps/FlyingExampleMap','--blocks-project',str(PROJECT),'--engine-log',str(folder/'ue.log'),'--output',str(folder/'flight'),'--duration','200','--confirm-simulation-clearance']
  log=(folder/'observer.log').open('w',encoding='utf-8');handles.append(log);observer=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=log,stderr=log,**hidden());meta['observer_pid']=observer.pid;atomic_json(folder/'ownership.json',meta)
  print(json.dumps({'event':'flight_started','case':label,'observer':observer.pid}),flush=True)
  observer.wait(timeout=360)
  result=json.loads((folder/'flight/summary.json').read_text(encoding='utf-8'))
  meta['flight_acceptance_passed']=result['flight_acceptance_passed'];meta['observer_returncode']=observer.returncode
  results=result.get('vehicle_results',{})
  reported=bool(results) and all(v and v.get('cleanup',{}).get('control_released') and v.get('landing_confirmed') and v.get('disarmed') and v.get('api_control_released') for v in results.values())
  meta['postflight_ground']=ground_check(client,['Drone1','Drone2']);meta['reported_cleanup_verified']=reported
  verified=reported
  with urllib.request.urlopen('http://127.0.0.1:8000/mapping/render-stats',timeout=3) as response:render=json.load(response)
  active=[row for rows in render['clients'].values() for row in rows if row['session_id']==render['session_id'] and row['visible'] and row['in_view'] and not row['paused'] and row['fps']>5 and (not enabled or row['point_count']>0 and row['server_mapping_state']=='LIVE')]
  meta['visible_browser_report_count']=len(active)
  if len(active)<10:raise RuntimeError('insufficient visible browser rendering evidence; stop comparison')
  if not verified:raise RuntimeError('cleanup unverified; leaving UE for diagnosis')
  return {'case':label,'passed':result['flight_acceptance_passed'],'cleanup_verified':True,'elapsed_s':result['elapsed_s'],'minimum_separation_m':result.get('minimum_piecewise_linear_separation_m')}
 except Exception as exc:
  meta['error']=str(exc);raise
 finally:
  (folder/'map.stop').touch()
  if mapper is not None:
   try:mapper.wait(timeout=15)
   except subprocess.TimeoutExpired:meta['map_observer_shutdown_unverified']=True
  if verified and client:
   client.simRunConsoleCommand('quit');ue.wait(timeout=30);meta['ue_exited']=ue.returncode is not None
  elif observer is None and client:
   # No controllers were launched: close only if all still landed and API off.
   try:
    meta['no_flight_final_ground']=ground_check(client,['Drone1','Drone2']);client.simRunConsoleCommand('quit');ue.wait(timeout=30);meta['ue_exited']=True
   except Exception as exc:meta['no_flight_cleanup_error']=str(exc)
  if client:client.client.close()
  for log in handles:log.close()
  atomic_json(folder/'ownership.json',meta)

report={'evidence':'serial_live_browser_dual_uav_old_new_mapping_latency_pilot','cases':[],'not_statistical_performance_proof':True}
try:
 for version in ('baseline','candidate'):
  item=run_case(version);report['cases'].append(item);atomic_json(OUT/'report.json',report);print(json.dumps({'event':'case_completed',**item}),flush=True)
  if not item['passed']:raise RuntimeError('baseline/task failed; stop load comparison and diagnose')
except Exception as exc:report['failure']=str(exc);print(json.dumps({'event':'stopped','reason':str(exc)}),flush=True)
finally:atomic_json(OUT/'report.json',report)

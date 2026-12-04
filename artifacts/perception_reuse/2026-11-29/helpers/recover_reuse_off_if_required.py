import json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
from coordination.operator_runtime import OperatorProfile
from control.recovery_landing import RecoveryLanding
OUT=Path(__file__).resolve().parent/'reuse_off'
assert not (OUT/'explicit_recovery.json').exists()
profile=OperatorProfile(ROOT/'configs/acceptance/settings_2.json',ROOT/'configs/acceptance/swarm_2_navigation.yaml',ROOT/'configs/acceptance/formation_2.yaml',ROOT/'configs/operator/flying_example.json',blocks_project=Path(r'D:\30817\Adrone\blocks\Blocks.uproject'),engine_log=OUT/'ue.log',allow_flight=True)
initial=json.loads((OUT/'ownership.json').read_text())['initial_ground']
refs={name:dict(landed_state=0,position_ned_m=[row['local_position_ned_m'][i]+profile.settings['Vehicles'][name].get(k,0.) for i,k in enumerate(('X','Y','Z'))]) for name,row in initial.items()}
AirSimClientAdapter._ensure_airsim_importable();import airsim
client=airsim.MultirotorClient(timeout_value=5)
try:
 worker=RecoveryLanding(profile,client,ground_reference=refs,timeout_s=90.)
 # Preserve the original A-verified takeoff collision history. A settled new
 # floor contact after the aborted landing must not become a fresh baseline.
 worker.baselines.update({name:int(row['collision_timestamp']) for name,row in initial.items()})
 result=worker.run()
 (OUT/'explicit_recovery.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
 print(json.dumps({k:v for k,v in result.items() if k!='observation_trace'}),flush=True)
 if result['cleanup_verified']:
  import time
  final=None
  for i in range(15):
   states=worker.observe()
   if all(v['landed'] and v['advanced'] for v in states.values()) and all(client.isApiControlEnabled(vehicle_name=n) is False for n in profile.names):
    final={n:{'ground_confirmed':v['landed'],'reported_landed_state':v['reported_landed_state'],'confirmation':v['confirmation'],'velocity':v['velocity'],'api_control':False} for n,v in states.items()};break
   time.sleep(.2)
  assert final is not None,'final ground/API confirmation unavailable'
  (OUT/'final_ground_after_recovery.json').write_text(json.dumps(final,indent=2)+'\n',encoding='utf-8')
  client.simRunConsoleCommand('quit')
finally:client.client.close()

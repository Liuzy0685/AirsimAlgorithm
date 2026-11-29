import json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
from coordination.operator_runtime import OperatorProfile
from control.recovery_landing import RecoveryLanding
OUT=Path(__file__).resolve().parent/'baseline'
assert not (OUT/'explicit_recovery_02.json').exists()
profile=OperatorProfile(ROOT/'configs/acceptance/settings_2.json',ROOT/'configs/acceptance/swarm_2_navigation.yaml',ROOT/'configs/acceptance/formation_2.yaml',ROOT/'configs/operator/flying_example.json',blocks_project=Path(r'D:\30817\Adrone\blocks\Blocks.uproject'),engine_log=OUT/'ue.log',allow_flight=True)
initial=json.loads((OUT/'ownership.json').read_text())['initial_ground']
refs={name:dict(landed_state=0,position_ned_m=[row['local_position_ned_m'][i]+profile.settings['Vehicles'][name].get(k,0.) for i,k in enumerate(('X','Y','Z'))]) for name,row in initial.items()}
AirSimClientAdapter._ensure_airsim_importable();import airsim
client=airsim.MultirotorClient(timeout_value=5)
try:
 result=RecoveryLanding(profile,client,ground_reference=refs,timeout_s=90.).run()
 (OUT/'explicit_recovery_02.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
 print(json.dumps({k:v for k,v in result.items() if k!='observation_trace'}),flush=True)
 if result['cleanup_verified']:
  from scripts.capture_mapping_ground import ground_check
  final=ground_check(client,profile.names)
  (OUT/'final_ground_after_recovery_02.json').write_text(json.dumps(final,indent=2)+'\n',encoding='utf-8')
  client.simRunConsoleCommand('quit')
finally:client.client.close()

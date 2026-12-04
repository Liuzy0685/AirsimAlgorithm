"""Final independent-subscriber trial, deliberately separate from browser AB."""
import hashlib,json,re
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
folder=ROOT/'runs/mapping_final_flight_20261129_04/final_candidate'
summary=json.loads((folder/'flight/summary.json').read_text())
own=json.loads((folder/'ownership.json').read_text())
env=json.loads((folder/'flight/environment.json').read_text())
subscriber=json.loads((folder/'subscriber.json').read_text())
def stats(values):
 return {'count':len(values),'median':float(np.median(values)),'p95':float(np.percentile(values,95)),
         'minimum':min(values),'maximum':max(values)} if values else None
result=dict(scope='single final-source dual-UAV independent WS subscriber validation, not a browser AB trial',
 implementation_commit=own['source_parent'],passed=summary['flight_acceptance_passed'],
 elapsed_s=summary['elapsed_s'],incomplete_frames=summary['incomplete_frames'],
 collision_events=summary['collision_events_excluding_landed_ground'],
 minimum_separation_m=summary['minimum_piecewise_linear_separation_m'],
 cleanup_verified=own['reported_cleanup_verified'],ue_exited=own['ue_exited'],
 subscriber_snapshots=subscriber['snapshots'],
 subscriber_receive_source_age_ms=stats([r['receive_source_age_ms'] for r in subscriber['rows']]),
 source_manifest_sha256=env['source_manifest']['sha256'],vehicles={})
for name in ('Drone1','Drone2'):
 lines=(folder/f'flight/runtime/{name}.log').read_text(encoding='utf-8').splitlines()
 line=next(l for l in reversed(lines) if 'realtime_architecture_summary ' in l)
 arch={}
 for key,value in re.findall(r'(\w+)=([^\s]+)',line):
  try:arch[key]=float(value)
  except ValueError:arch[key]=value
 audit=json.loads((folder/f'dispatch_audit/{name}.dispatch.json').read_text())
 result['vehicles'][name]=dict(architecture=arch,result=summary['vehicle_results'][name],
   audit={k:audit[k] for k in ('total','retained','overwritten','invalid_contexts','summary','server_acknowledged')},
   negative_budget_samples=sum(row[6]<0 for row in audit['samples']),
   submit_raised=sum(row[-1]=='client_submit_raised' for row in audit['samples']))
for name,expected in env['source_manifest']['files'].items():
 assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected,name
result['current_python_sources_verified']=len(env['source_manifest']['files'])
result['limits']=['one trial, no deliberate timestamp fault injection',
 'does not reproduce or prove elimination of every prior runtime failure',
 'no visible browser requirement; source age is at independent receive time',
 'not five-UAV/camera/maze/close-encounter acceptance',
 'client RPC call boundary is not server ACK or physical execution']
(folder.parent/'validation.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k!='vehicles'},indent=2))
print(json.dumps({n:{'hz':r['architecture']['control_hz_mean'],'dt_p95_ms':r['architecture']['dt_p95_ms'],
 'request_age_p95_ms':r['audit']['summary']['lidar_request_age_ms']['p95'],
 'request_age_max_ms':r['audit']['summary']['lidar_request_age_ms']['maximum'],
 'minimum_budget_ms':r['audit']['summary']['budget_after_duration_ms']['minimum']} for n,r in result['vehicles'].items()},indent=2))

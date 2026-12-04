import hashlib,json,re
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent

def fields(line):
 d={}
 for k,v in re.findall(r'(\w+)=([^\s]+)',line):
  try:d[k]=float(v)
  except ValueError:d[k]=v
 return d

def stats(v):return {'count':len(v),'median':float(np.median(v)),'p95':float(np.percentile(v,95)),'max':float(max(v))} if v else None

report={'scope':'one serial off/on dual-UAV pilot, no statistical performance or live-browser guarantee','cases':{}}
for label in ('off','on'):
 folder=ROOT/label
 if not (folder/'flight/summary.json').exists():continue
 summary=json.loads((folder/'flight/summary.json').read_text());env=json.loads((folder/'flight/environment.json').read_text())
 item={'flight_acceptance_passed':summary['flight_acceptance_passed'],'collision_events_excluding_landed_ground':summary['collision_events_excluding_landed_ground'],'minimum_separation_m':summary.get('minimum_piecewise_linear_separation_m'),'source_manifest_sha256':env['source_manifest']['sha256'],'config_sha256':env['config_sha256'],'vehicles':{}}
 for name in ('Drone1','Drone2'):
  lines=(folder/f'flight/runtime/{name}.log').read_text(encoding='utf-8').splitlines()
  architecture=next((fields(l) for l in reversed(lines) if 'realtime_architecture_summary ' in l),{})
  periodic=[fields(l) for l in lines if 'perception_worker_timing ' in l]
  loops=[fields(l) for l in lines if 'loop_exclusive_timing ' in l]
  result=summary['vehicle_results'][name]
  item['vehicles'][name]={'termination_reason':result['termination_reason'],'flight_duration_s':result.get('flight_duration_seconds'),'architecture':architecture,'periodic_lidar_rpc_ms':stats([r['lidar_rpc_ms'] for r in periodic]),'periodic_processing_ms':stats([r['processing_ms'] for r in periodic]),'sampled_control_work_ms':stats([r['work_total_ms'] for r in loops]),'sampled_world_transform_ms':stats([r['world_transform_metrics_ms'] for r in loops if 'world_transform_metrics_ms' in r]),'gateway_rejection_lines':[l for l in lines if 'gateway_dispatch_rejected' in l or 'gateway_freshness ' in l],'cleanup':{k:result.get(k) for k in ('landing_confirmed','disarmed','api_control_released')}}
 if (folder/'map_metrics.json').exists():item['mapping']=json.loads((folder/'map_metrics.json').read_text())
 if (folder/'ownership.json').exists():
  ownership=json.loads((folder/'ownership.json').read_text());item['reported_cleanup_verified']=ownership.get('reported_cleanup_verified');item['ue_exited']=ownership.get('ue_exited')
 report['cases'][label]=item
if set(report['cases'])=={'off','on'}:
 off,on=report['cases']['off'],report['cases']['on'];report['sources_equal']=off['source_manifest_sha256']==on['source_manifest_sha256'];report['configs_equal']=off['config_sha256']==on['config_sha256']
 report['limits']=['one round each, ordered off then on; no randomized repeats','existing ground-replay browser held unchanged; separate local map consumer, no live-browser rendering acceptance','periodic RPC/processing and loop samples are sampled observations, not global per-frame percentiles','perception age summary is not the final safety-gateway dispatch age; success-path final gateway ages are not logged under shared default policy','camera and five-UAV load not tested']
(ROOT/'comparison.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
print(json.dumps({k:{'passed':v['flight_acceptance_passed'],'minimum_separation_m':v['minimum_separation_m'],'vehicles':{n:{'termination':r['termination_reason'],'hz':r['architecture'].get('control_hz_mean'),'dt_p95_ms':r['architecture'].get('dt_p95_ms'),'perception_age_p95_ms':r['architecture'].get('perception_snapshot_age_p95_ms')} for n,r in v['vehicles'].items()},'map_frames':v.get('mapping',{}).get('frames')} for k,v in report['cases'].items()}))

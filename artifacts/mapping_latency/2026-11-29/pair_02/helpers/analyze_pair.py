import json,re,datetime
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent

def values(line):
 result={}
 for key,value in re.findall(r'(\w+)=([^\s]+)',line):
  try:result[key]=float(value)
  except ValueError:result[key]=value
 return result

def stats(items):return {'count':len(items),'median':float(np.median(items)),'p05':float(np.percentile(items,5)),'p95':float(np.percentile(items,95)),'minimum':min(items),'maximum':max(items)} if items else None

result={'scope':'one old/new map backend dual-UAV pair; same controller source tree and existing browser client','cases':{}}
for label in ('baseline','candidate'):
 folder=ROOT/label
 if not (folder/'flight/summary.json').exists() or not (folder/'browser_render.json').exists():continue
 summary=json.loads((folder/'flight/summary.json').read_text());env=json.loads((folder/'flight/environment.json').read_text());ownership=json.loads((folder/'ownership.json').read_text())
 render=json.loads((folder/'browser_render.json').read_text());rows=[row for group in render['reports'].values() for row in group]
 lead_lines=(folder/'flight/runtime/Drone1.log').read_text(encoding='utf-8').splitlines()
 def log_time(line):
  t=datetime.datetime.strptime('2026-11-29 '+line[:8],'%Y-%m-%d %H:%M:%S').replace(tzinfo=datetime.timezone(datetime.timedelta(hours=8)))
  return t.timestamp()*1000
 start=next(log_time(l) for l in lead_lines if 'swarm_runtime ' in l)
 end=next(log_time(l) for l in lead_lines if 'landing_requested ' in l)
 cruise_rows=[row for row in rows if start+1000<=row['received_unix_ms']<=end-1000]
 visible=[row for row in cruise_rows if row['visible'] and row['in_view'] and not row['paused']]
 active=[row for row in visible if row['point_count']>0 and row['server_mapping_state']=='LIVE']
 entry={'backend_sha256':ownership['backend_sha256'],'backend_version':ownership['backend_version'],'browser_client_ids':list(render['reports']), 'passed':summary['flight_acceptance_passed'],'collision_events':summary['collision_events_excluding_landed_ground'],'minimum_separation_m':summary.get('minimum_piecewise_linear_separation_m'),'cleanup_verified':ownership.get('reported_cleanup_verified'),'ue_exited':ownership.get('ue_exited'),'source_manifest_sha256':env['source_manifest']['sha256'],'config_sha256':env['config_sha256'],'vehicles':{},'browser':{'source':'browser_self_report_not_independent_GPU_measurement','reports':len(rows),'cruise_reports':len(cruise_rows),'visible_reports':len(visible),'active_reports':len(active),'visible_fraction':len(visible)/len(cruise_rows) if cruise_rows else None,'fps_windows':stats([r['fps'] for r in active]),'max_point_count':max([r['point_count'] for r in rows],default=0),'applied_revisions':sum(r['applied_revisions'] for r in rows),'source_age_ms':stats([r['source_age_ms'] for r in active])}}
 for name in ('Drone1','Drone2'):
  lines=(folder/f'flight/runtime/{name}.log').read_text(encoding='utf-8').splitlines();audit=json.loads((folder/f'dispatch_audit/{name}.dispatch.json').read_text())
  arch=next((values(line) for line in reversed(lines) if 'realtime_architecture_summary ' in line),{})
  entry['vehicles'][name]={'architecture':arch,'termination_reason':summary['vehicle_results'][name]['termination_reason'],'audit':{k:audit[k] for k in ('total','retained','overwritten','invalid_contexts','summary','scope','server_acknowledged')},'client_submit_raised':sum(r[-1]=='client_submit_raised' for r in audit['samples']),'negative_budget_samples':sum(r[6]<0 for r in audit['samples']),'gateway_rejections':[line for line in lines if 'gateway_dispatch_rejected' in line or 'gateway_freshness ' in line]}
 result['cases'][label]=entry
if len(result['cases'])==2:
 a,b=result['cases']['baseline'],result['cases']['candidate'];result['controller_source_tree_equal']=a['source_manifest_sha256']==b['source_manifest_sha256'];result['configs_equal']=a['config_sha256']==b['config_sha256']
result['limits']=['one real flight per backend; not randomized repeated flight statistics','browser application self-reports rendering loop, not independently measured presentation/GPU frame time','RPC ages measured at client call invocation; async RPC return is not server acknowledgement or actuator execution','not five-UAV/camera/maze/close-encounter acceptance','map backend snapshots intentionally differ; controller source tree equality does not imply backend equality']
(ROOT/'comparison.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps({k:{'passed':v['passed'],'browser':v['browser'],'vehicles':{n:{'hz':r['architecture'].get('control_hz_mean'),'dt_p95_ms':r['architecture'].get('dt_p95_ms'),'scan_age_p95_ms':r['audit']['summary']['lidar_request_age_ms']['p95'],'scan_age_max_ms':r['audit']['summary']['lidar_request_age_ms']['maximum'],'minimum_budget_ms':r['audit']['summary']['budget_after_duration_ms']['minimum'],'audit_errors':r['audit']['invalid_contexts'],'negative_budget_samples':r['negative_budget_samples']} for n,r in v['vehicles'].items()}} for k,v in result['cases'].items()}))

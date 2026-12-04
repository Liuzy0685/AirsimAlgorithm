"""Separate processing reuse cost from source freshness and flight acceptance."""
import hashlib,json,re,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT))
from scripts.analyze_perception_audit import correlate
def read(p):return json.loads(p.read_text(encoding='utf-8'))
def stats(values):return dict(count=len(values),median=float(np.median(values)),p95=float(np.percentile(values,95)),maximum=max(values),sum=sum(values)) if values else None
report=dict(scope='one serial off/on dual-UAV pair; not statistical or causal performance proof',cases={})
for label in ('reuse_off','reuse_on'):
 case=OUT/label
 if not (case/'flight/summary.json').exists():continue
 summary=read(case/'flight/summary.json');own=read(case/'ownership.json');env=read(case/'flight/environment.json')
 item=dict(passed=summary['flight_acceptance_passed'],elapsed_s=summary['elapsed_s'],
    cleanup_verified=own.get('reported_cleanup_verified'),ue_exited=own.get('ue_exited'),
    minimum_separation_m=summary['minimum_piecewise_linear_separation_m'],incomplete_frames=summary['incomplete_frames'],
    collisions=summary['collision_events_excluding_landed_ground'],
    config_hashes=own['config_hashes'],source_manifest_sha256=env['source_manifest']['sha256'],
    backend_sha256=own['backend_sha256'],reuse_enabled=own['perception_reuse_enabled'],vehicles={})
 traces={}
 for name in ('Drone1','Drone2'):
  pp=case/f'perception_audit/{name}.perception.json';dp=case/f'dispatch_audit/{name}.dispatch.json'
  p,d=read(pp),read(dp);joined=correlate(p,d)
  with (case/f'{name}.correlation.json').open('x',encoding='utf-8') as stream:json.dump(joined,stream,indent=2)
  rows=p['rows'];hits=[r for r in rows if r.get('processing_reused')]
  misses=[r for r in rows if not r.get('processing_reused')]
  def times(group):return [(r['processing_done_s']-r['raw_published_s'])*1000 for r in group if r['processing_done_s'] is not None and r['raw_published_s'] is not None]
  lines=(case/f'flight/runtime/{name}.log').read_text(encoding='utf-8').splitlines()
  arch_line=next((s for s in reversed(lines) if 'realtime_architecture_summary ' in s),None)
  arch={}
  if arch_line:
   for k,v in re.findall(r'(\w+)=([^\s]+)',arch_line):
    try:arch[k]=float(v)
    except ValueError:arch[k]=v
  trace_line=next(s for s in lines if 'trajectory_trace_csv  path=' in s)
  path=Path(trace_line.split('path=',1)[1].strip()).resolve()
  assert path.is_relative_to((ROOT/'runs').resolve())
  traces[name]=str(path.relative_to(ROOT))
  negative=sum(s[6]<0 for s in d['samples'])
  item['vehicles'][name]=dict(perception_rows=p['total'],processing_reused=len(hits),
   processing_reuse_fraction=len(hits)/len(rows) if rows else None,processing_ms=stats(times(rows)),
   reuse_ms=stats(times(hits)),compute_ms=stats(times(misses)),
   processed_source_age_ms_at_publication=stats([(r['finished_s']-r['processed_source_received_s'])*1000 for r in rows if r.get('processed_source_received_s') is not None]),
   timestamp_observations=joined['timestamp_observations'],matched=joined['matched'],unmatched=joined['unmatched'],
   perception_errors=sum(bool(r['error']) for r in rows),
   audit_integrity_ok=p['overwritten']==p['invalid_contexts']==d['overwritten']==d['invalid_contexts']==joined['unmatched']==0,
   negative_budget_samples=negative,dispatch_summary=d['summary'],architecture=arch,
   tightest_budget=joined['tightest_budget_samples'][0] if joined['tightest_budget_samples'] else None)
 item['csv_paths']=traces;item['csv_paths_distinct']=len(set(traces.values()))==len(traces)
 for name,expected in env['source_manifest']['files'].items():assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected,name
 item['current_source_verified_files']=len(env['source_manifest']['files'])
 report['cases'][label]=item
if len(report['cases'])==2:
 a,b=report['cases']['reuse_off'],report['cases']['reuse_on']
 report.update(source_equal=a['source_manifest_sha256']==b['source_manifest_sha256'],
   configs_equal=a['config_hashes']==b['config_hashes'],mapping_backend_equal=a['backend_sha256']==b['backend_sha256'])
report['limits']=['single pair, fixed off/on order; user replay workload was retained but not independently controlled',
 'processed snapshot age intentionally retains original observation on reuse; do not compare it as identical freshness semantics',
 'RPC ages are client invocation observations, not server ACK or physical execution',
 'not five-UAV, camera, maze or conflict-encounter acceptance']
with (OUT/'comparison.json').open('x',encoding='utf-8') as stream:json.dump(report,stream,indent=2)
print(json.dumps({label:{'passed':item['passed'],'cleanup_verified':item['cleanup_verified'],
 'vehicles':{n:{k:v[k] for k in ('processing_reused','perception_rows','processing_ms','reuse_ms','compute_ms','matched','unmatched','audit_integrity_ok')} for n,v in item['vehicles'].items()}} for label,item in report['cases'].items()},indent=2))

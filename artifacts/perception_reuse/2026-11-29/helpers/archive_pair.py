"""Archive frozen-source flights plus offline proof; never alters raw results."""
import hashlib,json,re,shutil,zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];RUN=Path(__file__).resolve().parent
UNITS=ROOT/'runs/perception_reuse_20261129';OUT=ROOT/'artifacts/perception_reuse/2026-11-29'
def read(p):return json.loads(p.read_text(encoding='utf-8'))
def copy(p,target):target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
def zip_tree(source,target):
 with zipfile.ZipFile(target,'x',zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
  for p in sorted(source.rglob('*')):
   if p.is_file() and '__pycache__' not in p.parts:archive.write(p,p.relative_to(source).as_posix())
 with zipfile.ZipFile(target) as archive:assert archive.testzip() is None
comparison=read(RUN/'comparison.json')
assert len(comparison['cases'])==2 and comparison['source_equal'] and comparison['configs_equal']
OUT.mkdir(parents=True,exist_ok=False);(OUT/'.gitattributes').write_text('* -text -whitespace\n')
copy(RUN/'comparison.json',OUT/'comparison.json');copy(RUN/'report.json',OUT/'report.json')
copy(RUN/'safe_endpoint.json',OUT/'safe_endpoint.json')
for label in ('reuse_off','reuse_on'):
 source=RUN/label;dest=OUT/label;dest.mkdir()
 own=read(source/'ownership.json');assert own['reported_cleanup_verified'] and own['ue_exited']
 env=read(source/'flight/environment.json')
 for name,expected in env['source_manifest']['files'].items():assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected,name
 for name in ('ownership.json','Drone1.correlation.json','Drone2.correlation.json','subscriber.json'):
  copy(source/name,dest/name)
 for name in ('environment.json','summary.json'):copy(source/'flight'/name,dest/name)
 for folder in ('perception_audit','dispatch_audit'):shutil.copytree(source/folder,dest/folder)
 paths=[]
 for name in ('Drone1','Drone2'):
  log=(source/f'flight/runtime/{name}.log').read_text(encoding='utf-8')
  path=Path(re.search(r'trajectory_trace_csv  path=(.+)',log).group(1).strip()).resolve()
  assert path.is_relative_to((ROOT/'runs').resolve());paths.append(path)
  copy(path,source/f'external_control_traces/{name}.csv')
 assert len(set(paths))==2
 zip_tree(source,dest/'raw_evidence.zip')
for name in ('full_regression.xml','benchmark_final.json'):
 copy(UNITS/name,OUT/name)
zip_tree(UNITS,OUT/'offline_validation.zip')
for p in RUN.glob('*.py'):copy(p,OUT/'helpers'/p.name)
for name in ('perception/scan_reuse.py','control/perception_audit.py','flight_modes/automatic_mode.py'):
 copy(ROOT/name,OUT/'runtime_source'/name)
print(json.dumps(dict(artifact=str(OUT),source_files_verified=len(env['source_manifest']['files']),
                     cases=list(comparison['cases']))))

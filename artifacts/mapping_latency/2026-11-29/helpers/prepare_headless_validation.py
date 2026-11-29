"""Final controller/map integration without claiming absent browser observations."""
import shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
out=ROOT/'runs/mapping_final_flight_20261129_03'
out.mkdir(exist_ok=False)
source=ROOT/'runs/mapping_final_flight_20261129_02'
runner=(source/'run_final.py').read_text(encoding='utf-8')
begin=runner.index('  deadline=time.monotonic()+25')
end=runner.index('  cmd=[sys.executable',begin)
runner=runner[:begin]+'''  deadline=time.monotonic()+15
  while not (folder/'subscriber.ready').exists():
   if mapper.poll() is not None or time.monotonic()>deadline:raise RuntimeError('independent subscriber not ready; no controllers launched')
   time.sleep(.1)
  meta['workload']='independent_websocket_consumer; no new browser rendering evidence'
'''+runner[end:]
begin=runner.index("  with urllib.request.urlopen('http://127.0.0.1:8000/mapping/render-stats'")
end=runner.index('  if not verified:',begin)
runner=runner[:begin]+'''  progress=json.loads((folder/'subscriber.progress.json').read_text())
  meta['independent_subscriber_snapshots']=progress['snapshots']
  if progress['snapshots']<10:raise RuntimeError('insufficient independent subscriber data')
'''+runner[end:]
(out/'run_final.py').write_text(runner,encoding='utf-8')
shutil.copytree(source/'backends',out/'backends',ignore=shutil.ignore_patterns('__pycache__'))
shutil.copy2(Path(__file__).with_name('headless_map_observer.py'),out/'map_observer.py')
print(out)

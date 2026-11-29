"""One validation of paced reads; keep all earlier failures separate."""
import shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
source=ROOT/'runs/mapping_final_flight_20261129_03'
out=ROOT/'runs/mapping_final_flight_20261129_04'
out.mkdir(exist_ok=False)
runner=(source/'run_final.py').read_text(encoding='utf-8').replace(
 'Actual user-opened browser in live mode; browser self-reported rendering observations recorded',
 'Independent WS subscriber workload; browser rendering is not required or claimed')
(out/'run_final.py').write_text(runner,encoding='utf-8')
shutil.copy2(source/'map_observer.py',out/'map_observer.py')
backend=out/'backends/final_candidate/mapping';backend.mkdir(parents=True)
for path in (ROOT/'mapping').glob('*.py'):shutil.copy2(path,backend/path.name)
print(out)

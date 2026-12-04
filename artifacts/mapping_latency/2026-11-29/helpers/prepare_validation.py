"""Prepare one final-source validation; do not change shared flight configs."""
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
source = ROOT / 'runs/mapping_latency_flight_20261129_01'
out = ROOT / 'runs/mapping_final_flight_20261129_02'
out.mkdir(exist_ok=False)
runner = (source / 'run_pair.py').read_text(encoding='utf-8')
runner = runner.replace("for version in ('baseline','candidate'):", "for version in ('final_candidate',):")
runner = runner.replace('serial_live_browser_dual_uav_old_new_mapping_latency_pilot',
                        'single_final_source_dual_uav_validation_after_timestamp_and_gateway_fixes')
(out / 'run_final.py').write_text(runner, encoding='utf-8')
shutil.copy2(source / 'map_observer.py', out / 'map_observer.py')
backend = out / 'backends/final_candidate/mapping'
backend.mkdir(parents=True)
for path in (ROOT / 'mapping').glob('*.py'):
    shutil.copy2(path, backend / path.name)
print(out)

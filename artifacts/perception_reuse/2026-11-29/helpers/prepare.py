"""Serial off/on trials; same source/settings; retain external replay on8000."""
import shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
prior=ROOT/'runs/perception_live_audit_20261129_01'
runner=(prior/'run_trial.py').read_text(encoding='utf-8')
runner=runner.replace("env['UAV_GATEWAY_AUDIT']=str(folder/'dispatch_audit');", 
 "env['UAV_PERCEPTION_REUSE']='1' if version=='reuse_on' else '0';env['UAV_GATEWAY_AUDIT']=str(folder/'dispatch_audit');")
runner=runner.replace("'perception_audit_enabled':True,", "'perception_reuse_enabled':version=='reuse_on','perception_audit_enabled':True,")
runner=runner.replace("('live_audit',)","('reuse_off','reuse_on')")
runner=runner.replace('single_real_dual_uav_perception_and_dispatch_audit_trial','serial_off_on_perception_reuse_dual_uav_exploratory_pair')
(OUT/'run_pair.py').write_text(runner,encoding='utf-8')
shutil.copy2(prior/'map_observer.py',OUT/'map_observer.py')
for version in ('reuse_off','reuse_on'):
 folder=OUT/f'backends/{version}/mapping';folder.mkdir(parents=True,exist_ok=False)
 for path in (ROOT/'mapping').glob('*.py'):shutil.copy2(path,folder/path.name)
 recovery=(prior/'recover_if_required.py').read_text(encoding='utf-8').replace("parent/'live_audit'",f"parent/'{version}'")
 (OUT/f'recover_{version}_if_required.py').write_text(recovery,encoding='utf-8')
print(OUT)

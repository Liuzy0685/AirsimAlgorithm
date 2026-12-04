from pathlib import Path
import json,sys,subprocess,yaml
root=Path('D:/30817/Adrone/AirsimAlgorithm-git')
run=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else root/'runs/five_load_c10_20261204_134014_live'
task=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else root/'runs/five_load_c10_20261204_134014_task'
assert run.is_relative_to(root/'runs') and task.is_relative_to(root/'runs')
summary=json.loads((run/'summary.json').read_text(encoding='utf-8'))
assert not summary['flight_acceptance_passed']
directory=run/'recovery/post_invalid_lidar';directory.mkdir(parents=True,exist_ok=False)
reference=json.loads((task/'runtime_preflight.json').read_text(encoding='utf-8'))
assert reference['valid'] is True
request=dict(settings_json=str(root/'configs/acceptance/settings_5.json'),swarm_config=str(task/'swarm.yaml'),formation_config=str(root/'configs/acceptance/formation_5.yaml'),map_manifest=str(root/'configs/operator/flying_example.json'),blocks_project='D:/30817/Adrone/blocks/Blocks.uproject',engine_log=str(task/'Blocks_owned.log'),mission_id='swarm-mission',request_id='restore-after-quarter-budget-lidar-stall',revision=1,ground_reference=reference['states'],lifecycle_histories={})
config=yaml.safe_load((task/'swarm.yaml').read_text(encoding='utf-8'))
request.update(mission_id=config['state_service']['task_id'],request_id='restore-after-'+run.name,
    mission_mode='independent_goals' if config.get('navigation',{}).get('independent_goals') is True else 'formation')
for name in summary['vehicle_results']:
    request['lifecycle_histories'][name]=[[json.loads(line) for line in (run/'runtime'/f'{name}.lifecycle.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]]
(directory/'request.json').write_text(json.dumps(request),encoding='utf-8')
with (directory/'worker.log').open('w',encoding='utf-8') as stream:
    code=subprocess.call([sys.executable,str(root/'scripts/operator_recovery_runner.py'),'--directory',str(directory)],stdout=stream,stderr=subprocess.STDOUT)
result=json.loads((directory/'result.json').read_text(encoding='utf-8'))
print(json.dumps(dict(cleanup_verified=result['cleanup_verified'],reason=result.get('reason'),vehicles={n:{k:v.get(k) for k in ['landing_confirmed','disarmed','api_control_released','reason']} for n,v in result['vehicle_results'].items()})),flush=True)
raise SystemExit(code)

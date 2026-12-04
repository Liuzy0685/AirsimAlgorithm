from pathlib import Path
import hashlib,json,sys,yaml
root=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(root))
from scripts.check_mission_endpoints import check
out=Path(sys.argv[1]).resolve();assert out.is_relative_to(root/'runs');out.mkdir(parents=True,exist_ok=False)
base=['configs/acceptance/settings_5.json','configs/acceptance/swarm_5_navigation.yaml','configs/acceptance/formation_5.yaml','configs/operator/flying_example.json']
before={p:hashlib.sha256((root/p).read_bytes()).hexdigest() for p in base}
settings=json.loads((root/base[0]).read_text(encoding='utf-8'))
swarm=yaml.safe_load((root/base[1]).read_text(encoding='utf-8'))
swarm['navigation']['independent_goals']=True;swarm['navigation']['adaptive_slots']=False
swarm['state_service']['task_id']='five-exchange-20261204'
goals={}
for m in swarm['drones']:
    name=m['vehicle_name'];origin=settings['Vehicles'][name]
    goal_y={'Drone1':-3.,'Drone2':-6.}.get(name,origin['Y'])
    goals[name]=[origin['X'],goal_y,-2.]
    m.update(goal_x=0.,goal_y=goal_y-origin['Y'],target_z=-2.)
(out/'swarm.yaml').write_text(yaml.safe_dump(swarm),encoding='utf-8')
report=check(root/base[0],out/'swarm.yaml',root/base[2],root/base[3])
(out/'endpoint_report.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
assert report['valid'] and not report['flight_authorized']
assert before=={p:hashlib.sha256((root/p).read_bytes()).hexdigest() for p in base}
body=dict(scope='explicit_five_vehicle_exchange_two_moving_three_stationary',goals_ned_m=goals,base_config_hashes=before,settings_unchanged=True,formation_yaml_unchanged=True,canonical_swarm_unchanged=True,no_B_formation_controller=True,flight_authorized=False,runtime_checks_pending=True,changes=['generated swarm independent_goals=true','generated swarm adaptive_slots=false','generated task ID','generated per-vehicle local XY goals converted from world NED'],display_load='no additional pointcloud or camera subscriptions; shared three UE subwindows retained',perception_reuse=False)
(out/'task.json').write_text(json.dumps(body,indent=2)+'\n',encoding='utf-8')
print(json.dumps(dict(valid=report['valid'],flight_authorized=False,goals=goals)))

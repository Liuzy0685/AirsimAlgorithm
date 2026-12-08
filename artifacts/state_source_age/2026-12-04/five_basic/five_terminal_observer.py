from pathlib import Path
import json,sys,math
repo=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(repo))
from formation.controller import FormationController,load_formation_config
from models.vehicle_state import VehicleState
run=Path(sys.argv[1]);task=Path(sys.argv[2])
goal=json.loads((task/'task.json').read_text(encoding='utf-8-sig'))['leader_goal_ned_m']
config=load_formation_config(repo/'configs/acceptance/formation_5.yaml')
scorer=FormationController(config,task_id='terminal-evidence')
summary=json.loads((run/'summary.json').read_text(encoding='utf-8'))
since=last_at=None;identity=None;count=best_count=0;best_dwell=0.;best_errors=None
near_frames=0
for line in (run/'snapshots.jsonl').read_text(encoding='utf-8').splitlines():
    row=json.loads(line);states=row['states'];t=row['t']
    if not row.get('complete') or row.get('errors'):since=last_at=None;count=0;continue
    lead=states[config.leader];position=lead['position']
    targets=scorer.slot_targets(VehicleState(position_ned_m=position,yaw_rad=0.))
    errors={name:math.dist(states[name]['position'],point) for name,point in targets.items()}
    speeds={name:math.dist(s['velocity'],[0,0,0]) for name,s in states.items()}
    near=math.dist(position[:2],goal[:2])<=1. and abs(position[2]-goal[2])<=.4
    if near:near_frames+=1
    good=near and all(s['landed_state']==1 for s in states.values()) and max(errors.values(),default=0)<=.25 and max(speeds.values())<=.2
    stamp=tuple(states[n]['sim_timestamp_ns'] for n in sorted(states))
    if not good:since=last_at=None;count=0;continue
    if stamp==identity:continue
    identity=stamp
    if last_at is None or t-last_at>=.6:since=t;count=0
    last_at=t;count+=1;dwell=t-since
    if dwell>=best_dwell:best_dwell=dwell;best_count=count;best_errors=errors
result=dict(scope='postflight_terminal_geometry_observer_not_a_new_flight_permission',
    nominal_heading_rad=0.,heading_basis='shared navigation maintain_heading=true, initial yaw=0; snapshot file lacks yaw',
    leader_goal_xy_tolerance_m=1.,altitude_tolerance_m=.4,relative_slot_tolerance_m=.25,
    maximum_speed_mps=.2,required_dwell_s=2.,required_distinct_frames=3,
    longest_verified_dwell_s=best_dwell,distinct_frames=best_count,relative_errors_at_longest_dwell=best_errors,
    leader_near_goal_frames=near_frames,terminal_convergence_observed=best_dwell>=2. and best_count>=3,
    original_harness_passed=summary['flight_acceptance_passed'])
output=run/'terminal_observer.json'
if output.exists():raise RuntimeError('Terminal evidence already exists')
output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps(result))

from pathlib import Path
import json,math,sys
run=Path(sys.argv[1]);task=Path(sys.argv[2])
goals=json.loads((task/'task.json').read_text(encoding='utf-8-sig'))['goals_ned_m']
best=0.;best_frames=0;since=last=None;count=0;identity=None;max_error=None
for line in (run/'snapshots.jsonl').read_text(encoding='utf-8').splitlines():
    row=json.loads(line);states=row['states'];t=row['t']
    if not row.get('complete') or row.get('errors') or set(states)!=set(goals):since=last=None;count=0;continue
    errors={n:math.dist(states[n]['position'],goal) for n,goal in goals.items()}
    good=max(errors.values())<=.25 and all(s['landed_state']==1 and math.dist(s['velocity'],[0,0,0])<=.2 for s in states.values())
    if not good:since=last=None;count=0;continue
    stamp=tuple(states[n]['sim_timestamp_ns'] for n in sorted(goals))
    if stamp==identity:continue
    if last is None or t-last>=.6:since=t;count=0
    count+=1;last=t;identity=stamp
    if t-since>best:best=t-since;best_frames=count;max_error=errors
result=dict(scope='independent_terminal_readonly_trace_review',terminal_convergence_observed=best>=2. and best_frames>=3,longest_verified_dwell_s=best,distinct_timestamp_frames=best_frames,endpoint_errors_m=max_error,goal_tolerance_m=.25,speed_limit_mps=.2,max_observation_gap_s=.6,limitation='Measured snapshot dwell, not a continuous-time collision proof; no claims about B formation recovery')
(run/'terminal_observer.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps(result))

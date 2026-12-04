from pathlib import Path
import json,statistics
root=Path('D:/30817/Adrone/AirsimAlgorithm-git')
names=['five_load_c0_20261204_125411_live','five_load_c2_20261204_130111_live','five_load_c10_20261204_132132_live','five_load_c10_20261204_134014_live']
report=dict(scope='measured_simulation_timestamp_progress_not_cpu_cause',runs={})
for name in names:
    rows=[json.loads(x) for x in (root/'runs'/name/'snapshots.jsonl').read_text(encoding='utf-8').splitlines()]
    vehicles={}
    for n in ['Drone'+str(i) for i in range(1,6)]:
        valid=[r for r in rows if r.get('complete') and n in r['states'] and 30<=r['t']<=60]
        if len(valid)<2:continue
        first,last=valid[0],valid[-1]
        windows=[]
        for a in valid:
            b=next((r for r in valid if r['t']>=a['t']+3),None)
            if b:windows.append((b['states'][n]['sim_timestamp_ns']-a['states'][n]['sim_timestamp_ns'])/1e9/(b['t']-a['t']))
        vehicles[n]=dict(window_wall_s=last['t']-first['t'],sim_elapsed_s=(last['states'][n]['sim_timestamp_ns']-first['states'][n]['sim_timestamp_ns'])/1e9,real_time_factor=(last['states'][n]['sim_timestamp_ns']-first['states'][n]['sim_timestamp_ns'])/1e9/(last['t']-first['t']),minimum_three_second_factor=min(windows,default=None))
    report['runs'][name]=vehicles
print(json.dumps(report,indent=2))
(root/'runs/scan_clock_comparison_20261204.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')

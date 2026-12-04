"""Read-only five-LiDAR ground sampler for matched native-build trials."""
from pathlib import Path
import json,sys,socket,time,threading,concurrent.futures,hashlib,statistics
root=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(root))
from adapters.airsim_client import AirSimClientAdapter
AirSimClientAdapter._ensure_airsim_importable()
import airsim,numpy as np
out=Path(sys.argv[1]);duration=40
settings=json.loads((root/'configs/acceptance/settings_5.json').read_text(encoding='utf-8'))
names=sorted(settings['Vehicles']);sensors={n:next(k for k,v in settings['Vehicles'][n]['Sensors'].items() if v['SensorType']==6) for n in names}
deadline=time.monotonic()+90
while True:
    try:
        with socket.create_connection(('127.0.0.1',41451),timeout=.5):break
    except OSError:
        if time.monotonic()>deadline:raise
        time.sleep(.5)
raw=airsim.MultirotorClient(timeout_value=5)
def guard():
    states={}
    for n in names:
        state=raw.getMultirotorState(vehicle_name=n);v=state.kinematics_estimated.linear_velocity
        api=raw.isApiControlEnabled(vehicle_name=n)
        speed=(v.x_val*v.x_val+v.y_val*v.y_val+v.z_val*v.z_val)**.5
        assert api is False,'Ground-only instance unexpectedly under API control'
        states[n]=dict(landed=int(state.landed_state),speed=speed,api=api)
    return states
deadline=time.monotonic()+20
while True:
    initial=guard()
    if all(s['landed']==0 and s['speed']<=.05 for s in initial.values()):break
    if time.monotonic()>deadline:raise RuntimeError('Spawn did not settle; no control requested')
    time.sleep(.2)
actual=json.loads(raw.getSettingsString())
assert actual['Vehicles']==settings['Vehicles'] and actual['SubWindows']==settings['SubWindows']
assert '/Game/FlyingCPP/Maps/FlyingExampleMap' in (out/'Blocks_owned.log').read_text(encoding='utf-8',errors='replace')
stop=threading.Event()
def sample(n):
    client=airsim.MultirotorClient(timeout_value=5);rows=[]
    try:
        while not stop.is_set():
            start=time.monotonic();scan=client.getLidarData(lidar_name=sensors[n],vehicle_name=n);now=time.monotonic()
            rows.append(dict(at_s=now,stamp=scan.time_stamp,rpc_ms=(now-start)*1000,points=len(scan.point_cloud)//3))
            if len(rows)==1:np.savez_compressed(out/(n+'_first_scan.npz'),points=np.asarray(scan.point_cloud,dtype=np.float32).reshape(-1,3))
            stop.wait(max(0,.1-(time.monotonic()-start)))
    finally:client.client.close()
    return rows
with concurrent.futures.ThreadPoolExecutor(max_workers=5) as pool:
    futures={n:pool.submit(sample,n) for n in names}
    time.sleep(duration);stop.set();rows={n:f.result() for n,f in futures.items()}
final=guard();raw.client.close()
assert all(s['landed']==0 and s['api'] is False and s['speed']<=.05 for s in final.values())
vehicles={}
for n,values in rows.items():
    changed=[values[0]]
    for row in values[1:]:
        assert row['stamp']>=changed[-1]['stamp'],'Sensor timestamp regression'
        if row['stamp']>changed[-1]['stamp']:changed.append(row)
    gaps=[b['at_s']-a['at_s'] for a,b in zip(changed,changed[1:])]
    sim_dt=(changed[-1]['stamp']-changed[0]['stamp'])/1e9
    wall_dt=changed[-1]['at_s']-changed[0]['at_s']
    vehicles[n]=dict(polls=len(values),unique_scans=len(changed),sim_elapsed_s=sim_dt,wall_elapsed_s=wall_dt,sim_to_wall_ratio=sim_dt/wall_dt,change_gap_p95_s=sorted(gaps)[int(.95*(len(gaps)-1))],change_gap_max_s=max(gaps),observed_gaps_over_half_second=sum(g>.5 for g in gaps),new_scan_point_count_median=statistics.median(x['points'] for x in changed),rpc_p95_ms=sorted(x['rpc_ms'] for x in values)[int(.95*(len(values)-1))])
(out/'raw_scan_observations.json').write_text(json.dumps(rows),encoding='utf-8')
report=dict(scope='read_only_ground_native_parameter_trial_not_flight_acceptance',duration_s=duration,initial=initial,final=final,vehicles=vehicles)
(out/'ground_report.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
print(json.dumps(dict(median_sim_to_wall_ratio=statistics.median(v['sim_to_wall_ratio'] for v in vehicles.values()),max_scan_change_gap_s=max(v['change_gap_max_s'] for v in vehicles.values()),gaps_over_half_second=sum(v['observed_gaps_over_half_second'] for v in vehicles.values()))),flush=True)

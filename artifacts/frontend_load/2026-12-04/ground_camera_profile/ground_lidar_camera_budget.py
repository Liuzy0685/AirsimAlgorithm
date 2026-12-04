"""Observe real scan timestamp progression under C image service load, on ground."""
import concurrent.futures,json,subprocess,sys,time,threading,statistics
from pathlib import Path
ROOT=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
AirSimClientAdapter._ensure_airsim_importable()
import airsim
out=Path(sys.argv[1]);out.mkdir(exist_ok=True);duration=40
names=['Drone'+str(i) for i in range(1,6)]
settings=json.loads((ROOT/'configs/acceptance/settings_5.json').read_text(encoding='utf-8'))
lidars={n:next(k for k,v in settings['Vehicles'][n]['Sensors'].items() if v['SensorType']==6 and v.get('Enabled',True)) for n in names}
def guard():
    c=airsim.MultirotorClient(timeout_value=5)
    try:
        for name in names:
            assert c.getMultirotorState(vehicle_name=name).landed_state==0
            assert c.isApiControlEnabled(vehicle_name=name) is False
    finally:c.client.close()
def poll(name,stop):
    c=airsim.MultirotorClient(timeout_value=5);rows=[]
    try:
        while not stop.is_set():
            start=time.monotonic();scan=c.getLidarData(lidar_name=lidars[name],vehicle_name=name)
            rows.append(dict(at_s=time.monotonic(),stamp=scan.time_stamp,rpc_ms=(time.monotonic()-start)*1000,points=len(scan.point_cloud)//3))
            stop.wait(max(0,.1-(time.monotonic()-start)))
    finally:c.client.close()
    return rows
report=dict(scope='ground_only_scan_progression_not_flight_acceptance',duration_per_phase_s=duration,phases=[])
for label,cameras,util in [('no_camera',0,.5),('ten_cameras_half_budget',10,.5),('ten_cameras_quarter_budget',10,.25)]:
    guard();folder=out/label;folder.mkdir()
    console=(folder/'console.txt').open('w',encoding='utf-8')
    observer=subprocess.Popen([sys.executable,str(Path(__file__).with_name('frontend_load_fixture.py')),'--output',str(folder/'observer'),'--spool',str(folder/'missing.scan.json'),'--cameras',str(cameras),'--capture-utilization',str(util)],stdout=console,stderr=subprocess.STDOUT)
    stop=threading.Event()
    try:
        deadline=time.monotonic()+30
        while not (folder/'observer/ready.json').exists():
            if observer.poll() is not None:raise RuntimeError('Observer failed')
            if time.monotonic()>deadline:raise TimeoutError('Observer not ready')
            time.sleep(.2)
        with concurrent.futures.ThreadPoolExecutor(max_workers=5) as pool:
            futures={n:pool.submit(poll,n,stop) for n in names}
            time.sleep(duration);stop.set()
            rows={n:f.result() for n,f in futures.items()}
        summary={}
        for n,values in rows.items():
            changed=[values[0]]
            for row in values[1:]:
                if row['stamp']!=changed[-1]['stamp']:changed.append(row)
            gaps=[b['at_s']-a['at_s'] for a,b in zip(changed,changed[1:])]
            summary[n]=dict(polls=len(values),changed=len(changed),max_observed_change_gap_s=max(gaps,default=0),gaps_over_half_second=sum(g>.5 for g in gaps),rpc_p95_ms=sorted(v['rpc_ms'] for v in values)[int(.95*(len(values)-1))])
        (folder/'scan_samples.json').write_text(json.dumps(rows),encoding='utf-8')
        report['phases'].append(dict(label=label,cameras=cameras,capture_utilization=util,vehicles=summary))
        print(json.dumps(report['phases'][-1]),flush=True)
    finally:
        stop.set()
        (folder/'observer/STOP').touch()
        observer.wait(timeout=20);console.close();guard()
    (out/'ground_budget_report.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')

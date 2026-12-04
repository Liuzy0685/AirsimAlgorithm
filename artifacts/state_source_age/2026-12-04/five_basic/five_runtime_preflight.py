from pathlib import Path
import socket,time,json,sys,yaml
repo=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(repo))
from coordination.operator_runtime import OperatorProfile,AirSimPreflight
folder=Path(sys.argv[1]).resolve();output=folder/(sys.argv[2] if len(sys.argv)>2 else 'runtime_preflight.json')
if output.exists():raise RuntimeError('Runtime preflight evidence already exists')
deadline=time.monotonic()+90
while True:
    try:
        with socket.create_connection(('127.0.0.1',41451),timeout=.5):break
    except OSError:
        if time.monotonic()>deadline:raise
        time.sleep(.5)
swarm=yaml.safe_load((folder/'swarm.yaml').read_text(encoding='utf-8'))
mission_mode='independent_goals' if swarm.get('navigation',{}).get('independent_goals') is True else 'formation'
blocks_project=str(Path(sys.argv[3]).resolve()) if len(sys.argv)>3 else 'D:/30817/Adrone/blocks/Blocks.uproject'
p=OperatorProfile(repo/'configs/acceptance/settings_5.json',folder/'swarm.yaml',repo/'configs/acceptance/formation_5.yaml',
    repo/'configs/operator/flying_example.json',blocks_project=blocks_project,
    engine_log=folder/'Blocks_owned.log',allow_flight=True,mission_mode=mission_mode)
try:
    from adapters.airsim_client import AirSimClientAdapter
    AirSimClientAdapter._ensure_airsim_importable()
    import airsim,math
    raw=airsim.MultirotorClient(timeout_value=3)
    settle_deadline=time.monotonic()+20
    try:
        while True:
            settled=True
            for name in p.names:
                state=raw.getMultirotorState(vehicle_name=name)
                if raw.isApiControlEnabled(vehicle_name=name) is not False:
                    raise RuntimeError('Unexpected active API control; no automatic takeover')
                v=state.kinematics_estimated.linear_velocity
                settled=settled and state.landed_state==0 and math.hypot(v.x_val,v.y_val,v.z_val)<=.05
            if settled:break
            if time.monotonic()>settle_deadline:raise RuntimeError('Owned simulator initial spawn did not settle')
            time.sleep(.2)
    finally:raw.client.close()
    states=AirSimPreflight(p)()
    report=dict(valid=True,scope='readonly_runtime_ground_preflight',states=states,flight_started=False)
except Exception as exc:
    report=dict(valid=False,code=getattr(exc,'code',type(exc).__name__),message=str(exc),flight_started=False)
output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
print(json.dumps(dict(valid=report['valid'],code=report.get('code'),message=report.get('message'),
    grounds={n:s['collision_object_name'] for n,s in report.get('states',{}).items()})),flush=True)
raise SystemExit(0 if report['valid'] else 2)

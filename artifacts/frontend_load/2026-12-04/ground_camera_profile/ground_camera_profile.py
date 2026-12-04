"""Ground-only read/capture diagnostics; never acquires vehicle control."""
import hashlib,json,sys,time,socket
from pathlib import Path
ROOT=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
AirSimClientAdapter._ensure_airsim_importable()
import airsim
out=Path(sys.argv[1]);out.mkdir(exist_ok=True)
client=airsim.MultirotorClient(timeout_value=10)
names=['Drone'+str(i) for i in range(1,6)]
def safety():
    result={}
    for name in names:
        state=client.getMultirotorState(vehicle_name=name)
        api=client.isApiControlEnabled(vehicle_name=name)
        v=state.kinematics_estimated.linear_velocity
        result[name]=dict(landed_state=int(state.landed_state),api_control=api,speed=(v.x_val**2+v.y_val**2+v.z_val**2)**.5)
        assert state.landed_state==0 and api is False,'Ground-only guard failed: '+name
    return result
report=dict(scope='ground_only_no_control_no_flight',initial=safety(),phases=[])
def props(label):
    for prop in ['bCaptureEveryFrame','bCaptureOnMovement','bIsActive']:
        client.simRunConsoleCommand('getall SceneCaptureComponent2D '+prop)
    time.sleep(.5)
    log=(out/'Blocks_owned.log').read_text(encoding='utf-8',errors='replace')
    (out/(label+'_log.txt')).write_text(log,encoding='utf-8')
props('before_requests')
for i,name in enumerate(names,1):
    for view in ['first','third']:
        start=time.perf_counter()
        data=client.simGetImage('0' if view=='first' else name+'Third',airsim.ImageType.Scene,vehicle_name=name if view=='first' else '',external=view=='third')
        assert data and bytes(data).startswith(b'\x89PNG')
        report['phases'].append(dict(vehicle=name,view=view,rpc_ms=(time.perf_counter()-start)*1000,bytes=len(data),sha256=hashlib.sha256(data).hexdigest()))
props('after_ten_requests')
report['final']=safety()
(out/'ground_profile.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
client.client.close()
print(json.dumps(report),flush=True)

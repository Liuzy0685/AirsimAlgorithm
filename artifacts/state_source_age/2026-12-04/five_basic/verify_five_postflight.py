from pathlib import Path
import json,sys,math,time
root=Path("D:/30817/Adrone/AirsimAlgorithm-git")
sys.path.insert(0,str(root))
sys.path.insert(0,"D:/30817/Adrone/airsim/AirSim-main/PythonClient")
from adapters.airsim_client import AirSimClientAdapter
AirSimClientAdapter._ensure_airsim_importable()
import airsim
run=Path(sys.argv[1]).resolve();task=Path(sys.argv[2]).resolve()
assert run.is_relative_to(root/"runs") and task.is_relative_to(root/"runs")
summary=json.loads((run/"summary.json").read_text(encoding="utf-8-sig"))
results=summary["vehicle_results"]
recovery=run/"recovery/post_invalid_lidar/result.json"
if recovery.exists():
 recovered=json.loads(recovery.read_text(encoding="utf-8"))
 assert recovered["cleanup_verified"]
 results=recovered["vehicle_results"]
assert set(results)=={f"Drone{i}" for i in range(1,6)}
assert all(all(v.get(k) is True for k in ("landing_confirmed","disarmed","api_control_released")) for v in results.values())
c=airsim.MultirotorClient(timeout_value=5)
frames=[]
try:
 for _ in range(3):
  frame={}
  for name in sorted(results):
   s=c.getMultirotorState(vehicle_name=name);v=s.kinematics_estimated.linear_velocity
   speed=math.sqrt(v.x_val*v.x_val+v.y_val*v.y_val+v.z_val*v.z_val)
   api=c.isApiControlEnabled(vehicle_name=name)
   assert int(s.landed_state)==0 and speed<=.05 and api is False,(name,s.landed_state,speed,api)
   frame[name]=dict(landed=int(s.landed_state),speed=speed,api=api,timestamp=s.timestamp)
  frames.append(frame);time.sleep(.2)
finally:
 c.client.close()
(task/"postflight_ground_verification.json").write_text(json.dumps(dict(lifecycle_cleanup_verified=True,read_only_frames=frames),indent=2)+"\n",encoding="utf-8")
print("Five landing/disarm/release records and three independent grounded API-off observations verified")

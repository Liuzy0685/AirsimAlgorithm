"""Generate an explicit opt-in scheduling plan from shared settings, without editing them."""
import argparse,hashlib,json
from pathlib import Path

def make_plan(settings):
    names=[]
    for vehicle in settings['Vehicles'].values():
        for name,sensor in vehicle.get('Sensors',{}).items():
            if sensor.get('SensorType')==6 and sensor.get('Enabled',True):names.append(name)
    if not 1<=len(names)<=32:raise ValueError('expected 1..32 enabled LiDAR sensors')
    if len(set(names))!=len(names):raise ValueError('phase plan requires fleet-unique LiDAR sensor names')
    if any(not name or any(c in name for c in '=; \t\r\n') for name in names):
        raise ValueError('unsupported LiDAR sensor name')
    # The supported native source has a fixed 10 Hz LidarSimple update limiter.
    return ';'.join(f'{name}={i*.1/len(names):.9f}' for i,name in enumerate(sorted(names)))

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--settings',required=True);p.add_argument('--output',required=True)
    args=p.parse_args();source=Path(args.settings).read_bytes();plan=make_plan(json.loads(source))
    output=Path(args.output)
    with output.open('x',encoding='utf-8') as f:
        json.dump(dict(environment_variable='AIRSIM_LIDAR_PHASE_OFFSETS',value=plan,
            settings_sha256=hashlib.sha256(source).hexdigest(),experimental=True,flight_accepted=False),f,indent=2)
        f.write('\n')
    print(plan)
if __name__=='__main__':main()

"""Ground-only load probe: five real perception processes + production StateProvider."""
import argparse,json,logging,math,socket,subprocess,sys,time
from pathlib import Path
ROOT=Path('D:/30817/Adrone/AirsimAlgorithm-git');sys.path.insert(0,str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
from coordination.runtime_config import load_config
SETTINGS=ROOT/'configs/acceptance/settings_5.json'
CONFIG=ROOT/'configs/acceptance/swarm_5_navigation.yaml'

def child(folder,name):
    from flight_modes.automatic_mode import PerceptionWorker
    from perception.perception_config import load_perception_config
    from perception.sensor_fov import load_lidar_fov,validate_sector_fov_coverage
    from perception.pointcloud_filter import filter_pointcloud
    from perception.pointcloud_to_sectors import pointcloud_to_directional_distances
    from sensors.lidar_reader import LidarReader
    from dataclasses import asdict
    config,_=load_config(CONFIG);member=next(m for m in config['drones'] if m['vehicle_name']==name)
    pcfg=load_perception_config(ROOT/member['perception_config']);pc=pcfg.pointcloud;sz=pcfg.sectorization
    statuses=validate_sector_fov_coverage(pcfg,load_lidar_fov(str(SETTINGS),name,member['lidar_name']))
    assert all(s.fully_observable for s in statuses)
    obs={sd.name:(sts.fully_observable,1.) for sts in statuses for sd in sz.sectors if sd.legacy_name==sts.legacy_name}
    def perceive(frame):
        if frame is None or not frame.frame_valid:return None,None,None
        filtered=filter_pointcloud(frame.point_cloud_sensor,min_range_m=pc.min_range_m,max_range_m=pc.max_range_m,
            self_exclusion=asdict(pc.self_exclusion),voxel_downsample=pc.voxel_downsample.enabled,voxel_size_m=pc.voxel_downsample.voxel_size_m)
        if not filtered.valid:return filtered,None,None
        directions=pointcloud_to_directional_distances(filtered.filtered_points_sensor,sector_defs=list(sz.sectors),
            default_max_range_m=sz.default_max_range_m,default_min_points=sz.default_min_points,distance_strategy=sz.default_distance_strategy,
            nearest_k=sz.nearest_k,percentile=sz.percentile,frame_valid=True,fov_compatible=True,fov_observability=obs)
        return filtered,directions,directions.to_legacy_ray_distances() if directions.frame_valid else None
    adapter=AirSimClientAdapter(vehicle_name=name,lidar_name=member['lidar_name'],readonly=True)
    adapter.connect();worker=PerceptionWorker(LidarReader(adapter),perceive,poll_hz=10.)
    rows=[];last_stamp=None;first_requested=None
    try:
        worker.start();deadline=time.monotonic()+20
        while worker.get_latest_snapshot() is None:
            if time.monotonic()>deadline:raise TimeoutError('First perception result unavailable')
            time.sleep(.05)
        (folder/'ready.json').write_text('{}')
        while not (folder.parent/'START').exists():
            if (folder.parent/'STOP').exists():return
            time.sleep(.05)
        while not (folder.parent/'STOP').exists():
            now=time.monotonic();frame=worker.get_latest_raw_frame();snapshot=worker.get_latest_snapshot()
            if frame is not None:
                if frame.frame_valid and (last_stamp is None or frame.raw_timestamp_ns>last_stamp):
                    last_stamp=frame.raw_timestamp_ns;first_requested=frame.request_started_monotonic_seconds
                rows.append(dict(at_s=now,raw_valid=frame.frame_valid,raw_reason=frame.invalid_reason,raw_stamp=frame.raw_timestamp_ns,
                    last_valid_scan_age_s=None if first_requested is None else now-first_requested,
                    filtered_valid=bool(snapshot and snapshot.fr and snapshot.fr.valid),processing_ms=worker.processing_ms))
            time.sleep(.05)
    finally:
        worker.shutdown()
        if worker._thread is not None:worker.shutdown()
        stopped=worker._thread is None
        if stopped:adapter.close()
        report=dict(scope='real_filter_sector_worker_no_flight',vehicle=name,worker_stopped=stopped,
            polls=worker.poll_count,worker_errors=worker.error_count,new_scans=worker.new_timestamp_count,repeated_reads=worker.same_timestamp_count,
            invalid_raw_observations=sum(not r['raw_valid'] for r in rows),invalid_filtered_observations=sum(not r['filtered_valid'] for r in rows),
            max_last_valid_scan_age_s=max((r['last_valid_scan_age_s'] for r in rows if r['last_valid_scan_age_s'] is not None),default=None),observations=rows)
        (folder/'result.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
        if not stopped:raise RuntimeError('Read-only worker shutdown unverified')

def main(folder):
    from coordination.coordinate_transform import CoordinateTransformer
    from coordination.state_provider import StateProvider
    config,cfg=load_config(CONFIG);names=[m['vehicle_name'] for m in config['drones']]
    deadline=time.monotonic()+90
    while True:
        try:
            with socket.create_connection(('127.0.0.1',41451),timeout=.5):break
        except OSError:
            if time.monotonic()>deadline:raise
            time.sleep(.5)
    adapter=AirSimClientAdapter(readonly=True);adapter.connect();raw=adapter.get_raw_client()
    expected=json.loads(SETTINGS.read_text(encoding='utf-8'));actual=json.loads(raw.getSettingsString())
    assert actual['Vehicles']==expected['Vehicles'] and actual['SubWindows']==expected['SubWindows']
    def guard():
        results={}
        for n in names:
            s=raw.getMultirotorState(vehicle_name=n);v=s.kinematics_estimated.linear_velocity
            speed=math.sqrt(v.x_val*v.x_val+v.y_val*v.y_val+v.z_val*v.z_val)
            results[n]=dict(landed=int(s.landed_state),speed=speed,api=raw.isApiControlEnabled(vehicle_name=n))
            assert results[n]['api'] is False
        return results
    settle=time.monotonic()+20
    while True:
        initial=guard()
        if all(s['landed']==0 and s['speed']<=.05 for s in initial.values()):break
        if time.monotonic()>settle:raise RuntimeError('Spawn not stationary')
        time.sleep(.2)
    children=[];streams=[];states=[]
    try:
        for n in names:
            child_folder=folder/n;child_folder.mkdir()
            stream=(child_folder/'console.txt').open('w',encoding='utf-8');streams.append(stream)
            children.append(subprocess.Popen([sys.executable,__file__,str(child_folder),'--child',n],cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT))
        deadline=time.monotonic()+40
        while not all((folder/n/'ready.json').exists() for n in names):
            if any(p.poll() is not None for p in children):raise RuntimeError('Perception child startup failed')
            if time.monotonic()>deadline:raise TimeoutError('Perception children not ready')
            time.sleep(.1)
        tf=CoordinateTransformer.from_settings_json(str(SETTINGS),names)
        assert tf.validate(raw).validated
        provider=StateProvider.from_adapter(adapter,names,tf,max_age_s=cfg.snapshot_max_age_s,
            max_skew_s=config['coordination']['max_state_timestamp_skew_s'],allow_legacy_readiness=cfg.allow_legacy_readiness)
        (folder/'START').touch();started=time.monotonic()
        while time.monotonic()-started<40:
            begin=time.monotonic();snap=provider.get_snapshot()
            request_ages=[time.monotonic()-snap.acquired_at[n]+snap.read_duration_s[n] for n in snap.states]
            states.append(dict(at_s=begin,complete=snap.collection_complete,collection_s=snap.collection_duration,
                oldest_state_request_age_s=max(request_ages,default=None),
                age_s=time.monotonic()-snap.timestamp,errors=snap.errors,read_duration_s=snap.read_duration_s,
                sim_stamps={n:s.timestamp for n,s in snap.states.items()}))
            time.sleep(max(0,.05-(time.monotonic()-begin)))
    finally:
        (folder/'STOP').touch()
        for p in children:p.wait(timeout=20)
        for stream in streams:stream.close()
        final=guard();adapter.close()
    assert all(s['landed']==0 and s['speed']<=.05 and s['api'] is False for s in final.values())
    reports={n:json.loads((folder/n/'result.json').read_text(encoding='utf-8')) for n in names}
    assert all(p.returncode==0 for p in children) and all(r['worker_stopped'] for r in reports.values())
    report=dict(scope='ground_five_process_perception_plus_production_state_provider_not_flight',initial=initial,final=final,
        state_frames=len(states),state_incomplete=sum(not s['complete'] for s in states),max_state_collection_s=max(s['collection_s'] for s in states),
        max_state_age_s=max(s['age_s'] for s in states),state_age_semantics='envelope_age_not_oldest_state',
        max_oldest_state_request_age_s=max(s['oldest_state_request_age_s'] for s in states if s['oldest_state_request_age_s'] is not None),
        vehicles={n:{k:v for k,v in r.items() if k!='observations'} for n,r in reports.items()},
        limitations=['No navigation, B formation, flight commands, extra cameras or browser rendering','Worker info logging suppressed; not the complete controller resource budget'])
    (folder/'states.json').write_text(json.dumps(states),encoding='utf-8')
    (folder/'ground_report.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:report[k] for k in ['state_frames','state_incomplete','max_state_collection_s','max_state_age_s','vehicles']}),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('output',type=Path);parser.add_argument('--child')
    a=parser.parse_args();logging.basicConfig(level=logging.WARNING)
    if a.child:child(a.output,a.child)
    else:main(a.output)

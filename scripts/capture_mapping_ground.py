"""Capture real AirSim LiDAR on the ground only; no API acquisition or actuation."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import uuid

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from adapters.airsim_client import AirSimClientAdapter
from coordination.coordinate_transform import CoordinateTransformer
from coordination.operator_common import OperatorMap, atomic_json
from coordination.operator_map_runtime import verify_map
from mapping.pointcloud_stream import MAX_SCAN_POINTS, validate_scan
from sensors.lidar_reader import LidarReader
from transforms.lidar_to_local_ned import sensor_to_local_ned


def vector(value):
    return np.asarray([value.x_val, value.y_val, value.z_val], dtype=float)


def ground_check(client, names):
    rows = {}
    for name in names:
        state = client.getMultirotorState(vehicle_name=name)
        speed = float(np.linalg.norm(vector(state.kinematics_estimated.linear_velocity)))
        api = client.isApiControlEnabled(vehicle_name=name)
        collision = client.simGetCollisionInfo(vehicle_name=name)
        rows[name] = dict(landed=int(state.landed_state), api_control=api, speed_mps=speed,
                          local_position_ned_m=vector(state.kinematics_estimated.position).tolist(),
                          collision_object=collision.object_name, collision_timestamp=str(collision.time_stamp))
        if state.landed_state != 0 or api is not False or not math.isfinite(speed) or speed > .05:
            raise RuntimeError(f'{name}: capture requires landed, stationary, API-released fleet')
    return rows


def scan_to_world(frame, member, state, sequence, stream_id):
    if not frame.frame_valid:
        raise ValueError(f'invalid LiDAR: {frame.invalid_reason}')
    p, q = frame.sensor_pose['position'], frame.sensor_pose['orientation']
    position = np.asarray([p[k] for k in ('x','y','z')])
    quat = [q[k] for k in ('x','y','z','w')]
    if not np.isfinite(quat).all() or abs(np.dot(quat, quat)-1) > .01:
        raise ValueError('invalid measured sensor orientation')
    sensor = next(s for s in member['Sensors'].values() if s.get('SensorType') == 6 and s.get('Enabled'))
    mount = np.asarray([sensor.get(k, 0.) for k in ('X','Y','Z')])
    k = state.kinematics_estimated
    body_q = [getattr(k.orientation, f'{key}_val') for key in ('x','y','z','w')]
    predicted_sensor = sensor_to_local_ned(mount.reshape(1,3), vector(k.position), body_q)[0]
    pose_error = float(np.linalg.norm(position-predicted_sensor))
    if not math.isfinite(pose_error) or pose_error > .15:
        raise ValueError(f'LiDAR pose is not in verified vehicle-local NED: error={pose_error:.3f}m')
    offset = np.asarray([member.get(k, 0.) for k in ('X','Y','Z')])
    stride = max(1, math.ceil(len(frame.point_cloud_sensor)/MAX_SCAN_POINTS))
    world = sensor_to_local_ned(frame.point_cloud_sensor[::stride], position, quat)+offset
    now = time.monotonic()
    age = now-frame.request_started_monotonic_seconds
    if not 0 <= age <= 2:
        raise ValueError('ground scan exceeded display age limit')
    scan = dict(type='mapping.scan', version=1, frame='world_ned', source_kind='live',
                vehicle_name=frame.vehicle_name, stream_id=stream_id, sequence=sequence,
                sim_timestamp_ns=str(frame.raw_timestamp_ns),
                captured_unix_ms=int((time.time()-age)*1000), origin_ned_m=(position+offset).tolist(),
                points_ned_m=world.astype('float32').ravel().tolist())
    validate_scan(scan)
    return scan, dict(point_count=frame.point_count, exported_points=len(world),
                      request_age_ms=age*1000, sensor_local_pose_error_m=pose_error,
                      min_world_ned_m=world.min(axis=0).tolist(), max_world_ned_m=world.max(axis=0).tolist())


def capture(client, settings, profile, *, vehicle, output, spool, report, samples=12):
    result = dict(evidence_type='real_airsim_lidar_read_only_ground', flight_authorized=False,
                  success=False, vehicle_name=vehicle, samples=[], source_kind='live')
    try:
        if set(client.listVehicles()) != set(settings['Vehicles']):
            raise ValueError('runtime fleet mismatch')
        if json.loads(client.getSettingsString())['Vehicles'] != settings['Vehicles']:
            raise ValueError('runtime settings mismatch')
        if client.simIsPause():
            raise ValueError('simulator is paused')
        result['initial_ground'] = ground_check(client, settings['Vehicles'])
        verify_map(profile, client)
        result['active_map_verified'] = True
        result['asset_sha256'] = profile.map.value['asset_sha256']
        offsets = {n: [m.get(k,0.) for k in ('X','Y','Z')] for n,m in settings['Vehicles'].items()}
        transform = CoordinateTransformer(offsets)
        checked = transform.validate(client)
        result['coordinate_validation'] = asdict(checked)
        if not checked.validated:
            raise ValueError('common NED validation failed')
        member = settings['Vehicles'][vehicle]
        sensors = [(n,s) for n,s in member.get('Sensors',{}).items() if s.get('SensorType')==6 and s.get('Enabled')]
        if len(sensors)!=1 or sensors[0][1].get('DataFrame')!='SensorLocalFrame':
            raise ValueError('need one explicit SensorLocalFrame LiDAR')
        if any(abs(float(member.get(k,0.))) > 1e-6 for k in ('Yaw','Pitch','Roll')):
            raise ValueError('ground recorder currently requires parallel home axes')
        reader = LidarReader(SimpleNamespace(get_raw_client=lambda:client), vehicle_name=vehicle, lidar_name=sensors[0][0])
        output.parent.mkdir(parents=True, exist_ok=True)
        stream_id, previous = uuid.uuid4().hex, None
        with output.open('x', encoding='utf-8', newline='\n') as recording:
            for index in range(samples):
                start = time.monotonic()
                ground_check(client, settings['Vehicles'])
                state = client.getMultirotorState(vehicle_name=vehicle)
                frame = reader.read()
                if frame.raw_timestamp_ns == previous:
                    raise ValueError('repeated simulation scan cannot renew data')
                scan, detail = scan_to_world(frame, member, state, index, stream_id)
                previous = frame.raw_timestamp_ns
                # Final guard before publishing; no recovery actions are issued here.
                ground_check(client, settings['Vehicles'])
                atomic_json(spool, scan)
                recording.write(json.dumps(scan, separators=(',', ':'), allow_nan=False)+'\n')
                recording.flush()
                result['samples'].append(detail)
                time.sleep(max(0., .5-(time.monotonic()-start)))
        result['success'] = True
    except Exception as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        try:
            result['final_ground'] = ground_check(client, settings['Vehicles'])
            result['final_ground_released'] = True
        except Exception as exc:
            result['final_ground_released'] = False
            result['cleanup_error'] = str(exc)
            result['success'] = False
        atomic_json(report, result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ('settings-json','map-manifest','blocks-project','engine-log','output','spool','report'):
        parser.add_argument('--'+flag, required=True, type=Path)
    parser.add_argument('--vehicle', default='Drone1')
    parser.add_argument('--samples', type=int, default=12)
    parser.add_argument('--port', type=int, default=41451)
    args = parser.parse_args()
    if not 2<=args.samples<=120 or not 1<=args.port<=65535:
        parser.error('invalid samples or port')
    if args.output.exists() or args.report.exists():
        parser.error('recording/report exists; use new output paths')
    paths = [p.resolve() for p in (args.output,args.spool,args.report,args.settings_json,args.map_manifest)]
    if len(set(paths)) != len(paths):
        parser.error('input/output paths must be distinct')
    settings = json.loads(args.settings_json.read_text(encoding='utf-8'))
    if args.vehicle not in settings['Vehicles']: parser.error('unknown vehicle')
    profile = SimpleNamespace(map=OperatorMap(json.loads(args.map_manifest.read_text(encoding='utf-8'))),
                              blocks_project=args.blocks_project, engine_log=args.engine_log)
    AirSimClientAdapter._ensure_airsim_importable()
    import airsim
    client = airsim.MultirotorClient(port=args.port, timeout_value=5)
    try:
        result = capture(client, settings, profile, vehicle=args.vehicle, output=args.output,
                         spool=args.spool, report=args.report, samples=args.samples)
    finally:
        client.client.close()
    print(json.dumps({key:result.get(key) for key in ('success','error','final_ground_released')}))
    return 0 if result['success'] else 2


if __name__ == '__main__': raise SystemExit(main())

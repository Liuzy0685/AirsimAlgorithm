import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from models.lidar_frame import LidarFrame
from scripts.capture_mapping_ground import ground_check, scan_to_world


def vec(x=0,y=0,z=0): return NS(x_val=x,y_val=y,z_val=z)


def state():
    return NS(landed_state=0,kinematics_estimated=NS(position=vec(0,0,-.1),
        linear_velocity=vec(),orientation=NS(x_val=0,y_val=0,z_val=0,w_val=1)))


@pytest.mark.parametrize('case', ['airborne','api_owned','api_unknown','moving','nonfinite_speed'])
def test_ground_capture_refuses_non_ground_or_unknown_ownership(case):
    value=state(); api=False
    if case=='airborne':value.landed_state=1
    if case=='api_owned':api=True
    if case=='api_unknown':api=None
    if case=='moving':value.kinematics_estimated.linear_velocity=vec(1)
    if case=='nonfinite_speed':value.kinematics_estimated.linear_velocity=vec(float('nan'))
    client=NS(getMultirotorState=lambda **_:value,isApiControlEnabled=lambda **_:api,
              simGetCollisionInfo=lambda **_:NS(object_name='Ground_5',time_stamp=123))
    with pytest.raises(RuntimeError,match='capture requires'):
        ground_check(client,['Drone1'])


def inputs():
    member={'X':.5,'Y':-6.,'Z':0.,'Sensors':{'LidarSensor1':{'SensorType':6,'Enabled':True,'X':.2}}}
    now=time.monotonic()
    frame=LidarFrame(frame_valid=True,vehicle_name='Drone1',raw_timestamp_ns=123,
        point_cloud_sensor=np.array([[1,0,0],[2,0,1]]),point_count=2,
        sensor_pose={'position':dict(x=.2,y=0,z=-.1),'orientation':dict(x=0,y=0,z=0,w=1)},
        received_monotonic_seconds=now,request_started_monotonic_seconds=now-.2)
    return frame,member,state()


def test_scan_common_world_transform_includes_mount_and_spawn_exactly_once():
    f,m,s=inputs()
    scan,info=scan_to_world(f,m,s,0,'ground')
    np.testing.assert_allclose(scan['origin_ned_m'],[.7,-6,-.1])
    np.testing.assert_allclose(np.asarray(scan['points_ned_m']).reshape(-1,3),[[1.7,-6,-.1],[2.7,-6,.9]],atol=1e-6)
    assert info['sensor_local_pose_error_m']==0
    assert info['request_age_ms']>=200
    assert scan['source_kind']=='live'


@pytest.mark.parametrize('case',['already_world_pose','invalid_quaternion','expired','invalid_frame'])
def test_refuse_wrong_frame_and_bad_scan_instead_of_silently_publishing(case):
    f,m,s=inputs()
    if case=='already_world_pose': f.sensor_pose['position']['y']=-6
    if case=='invalid_quaternion': f.sensor_pose['orientation']['w']=0
    if case=='expired': f.request_started_monotonic_seconds-=3
    if case=='invalid_frame': f.frame_valid=False
    with pytest.raises(ValueError): scan_to_world(f,m,s,0,'ground')

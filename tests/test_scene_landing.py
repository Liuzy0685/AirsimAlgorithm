"""City support geometry, guarded relocation and landing lifecycle regressions."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import math
import numpy as np
import pytest
from control.scene_landing import LandingSurfaces, SceneLandingPreparation
from flight_modes.shared_flight_session import SharedFlightSession
from models.vehicle_state import VehicleState
from models.collision_state import CollisionState


def rectangle(name='Road',z=.96,x0=-5,x1=5,y0=-2,y1=2):
    return (name, [100*x0,100*y0,-100*z,100*x1,100*y0,-100*z,
        100*x1,100*y1,-100*z,100*x0,100*y1,-100*z], [0,1,2,0,2,3])


def surfaces():
    result=LandingSurfaces([rectangle(),rectangle('Raised',z=.775,y0=3,y1=7),
        rectangle('Curb',z=.775,y0=1.875,y1=2.125)])
    assert result.calibrate(VehicleState(position_ned_m=[0,0,.61]),CollisionState(object_name='Road'))
    return result


def test_different_height_uses_calibrated_local_support_without_relaxing_tolerance():
    surface=surfaces()
    assert surface.contact([0,4,.425],'Raised',[0,0,-1],0)
    assert not surface.contact([0,4,.61],'Raised',[0,0,-1],0)


@pytest.mark.parametrize('kind',['curb','edge','unknown','wall','depth','nan','wrong_height'])
def test_unverified_or_unsafe_contact_is_rejected(kind):
    p=[0,0,.61];name='Road';n=[0,0,-1];depth=0
    if kind=='curb':p=[0,2,.425];name='Curb'
    if kind=='edge':p=[0,1.9,.61]
    if kind=='unknown':name='Object_351'
    if kind=='wall':n=[1,0,0]
    if kind=='depth':depth=.021
    if kind=='nan':p[0]=float('nan')
    if kind=='wrong_height':p[2]=.9
    assert not surfaces().contact(p,name,n,depth)


def test_mesh_hole_cannot_be_accepted_by_its_bounding_box():
    # Two disconnected strips: the combined AABB covers the gap.
    left=rectangle(x0=-3,x1=-1);right=rectangle(x0=1,x1=3)
    m=LandingSurfaces([('Road',left[1]+right[1],left[2]+[i+4 for i in right[2]])])
    assert m.support((0,0)) is None
    assert m.support((-1.2,0)) is None  # inside a triangle, but too close to gap
    assert m.support((-2,0))


def test_relocation_target_has_support_margin_and_cannot_cross_blocked_corridor():
    m=surfaces()
    target=m.nearest((0,1.99,-2),lambda point,z:True)
    assert target and math.dist((0,1.99),target[0])<=1.25
    assert m.support(target[0],radius=.55)
    assert m.nearest((0,1.99,-2),lambda point,z:False) is None


@pytest.fixture
def landing(monkeypatch):
    import control.scene_landing as module
    from sensors.lidar_reader import LidarReader
    from sensors.state_reader import StateReader
    from control.velocity_controller import VelocityController
    clock=[10.];pos=[0.,1.99,-2.];stamp=[100];sent=[]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(module.time,'sleep',lambda t:clock.__setitem__(0,clock[0]+t))
    session=SharedFlightSession('fake')
    session._adapter=NS(vehicle_name='Drone1',lidar_name='LidarSensor1');session._owns_lock=True;session._startup_floor_ts=10
    collision=NS(has_collided=False,time_stamp=10)
    session._client=NS(simGetCollisionInfo=lambda **k:collision,hoverAsync=Mock(return_value=NS(join=Mock())))
    state=NS(position_ned_m=pos,linear_velocity_ned_mps=[0.,0.,0.],timestamp=100)
    def read():
        stamp[0]+=1;state.timestamp=stamp[0];return state
    frame=NS(frame_valid=True,raw_timestamp_ns=100,request_started_monotonic_seconds=10.,
        sensor_pose=dict(position=dict(x=0.,y=1.99,z=-2.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),
        point_cloud_sensor=np.array([[10.,0.,0.],[-10.,0.,0.],[0.,10.,0.],[0.,-10.,0.]]))
    def scan():
        frame.raw_timestamp_ns=stamp[0]
        frame.request_started_monotonic_seconds=clock[0]
        frame.sensor_pose['position']=dict(zip(('x','y','z'),pos))
        return frame
    monkeypatch.setattr(StateReader,'read',lambda self:read())
    monkeypatch.setattr(LidarReader,'read',lambda self:scan())
    def send(self,vx,vy,vz,*,duration,vehicle_name):
        sent.append((vx,vy,vz,duration));pos[0]+=vx*.12;pos[1]+=vy*.12;pos[2]+=vz*.12
    monkeypatch.setattr(VelocityController,'send_velocity_world_ned',send)
    prep=SceneLandingPreparation(session,surfaces())
    return NS(prep=prep,session=session,frame=frame,collision=collision,state=state,
        clock=clock,pos=pos,sent=sent)


def test_bounded_relocation_moves_off_edge_to_full_support(landing):
    h=landing
    assert h.prep()
    assert h.sent and h.prep.result['status']=='ready'
    assert math.dist(h.pos[:2],(0,1.99))<=1.4
    assert h.prep.surfaces.support(h.pos[:2])
    assert all(math.hypot(x,y)<=.201 and abs(z)<=.101 and d==.2 for x,y,z,d in h.sent)


@pytest.mark.parametrize('kind',['no_lock','empty','new_collision','nan','obstacle','stale','frozen_state','frozen_scan'])
def test_relocation_fault_sends_no_velocity(landing,kind,monkeypatch):
    h=landing
    if kind=='no_lock':h.session._owns_lock=False
    if kind=='empty':h.frame.frame_valid=False
    if kind=='new_collision':h.collision.time_stamp=11
    if kind=='nan':h.frame.point_cloud_sensor[0,0]=float('nan')
    if kind=='obstacle':h.frame.point_cloud_sensor=np.array([[0.,0.,0.]])
    if kind=='stale':
        from sensors.lidar_reader import LidarReader
        def read(self):
            h.clock[0]+=.7
            return h.frame
        monkeypatch.setattr(LidarReader,'read',read)
    if kind=='frozen_state':
        from sensors.state_reader import StateReader
        monkeypatch.setattr(StateReader,'read',lambda self:h.state)
    if kind=='frozen_scan':
        from sensors.lidar_reader import LidarReader
        monkeypatch.setattr(LidarReader,'read',lambda self:h.frame)
    assert not h.prep()
    assert not h.sent
    assert h.prep.result['status']=='rejected'


def vector(x=0,y=0,z=0):return NS(x_val=x,y_val=y,z_val=z)


@pytest.mark.parametrize('kind',['ok','standard_landed','moving','old_collision','normal','depth','curb','frozen','slow_rpc','position_drift','regressed_state','new_wall_event'])
def test_actual_landing_poll_requires_local_support_stability_and_new_event(monkeypatch,kind):
    import flight_modes.shared_flight_session as module
    clock=[10.];stamp=[100]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(module.time,'sleep',lambda t:clock.__setitem__(0,clock[0]+t))
    session=SharedFlightSession('fake');session._scene_landing_surfaces=surfaces();session._startup_floor_ts=10
    st=NS(timestamp=100,landed_state=1,kinematics_estimated=NS(position=vector(0,4,.425),linear_velocity=vector()))
    col=NS(has_collided=False,time_stamp=11,object_name='Raised',normal=vector(0,0,-1),penetration_depth=0.)
    if kind=='standard_landed':st.landed_state=0
    if kind=='moving':st.kinematics_estimated.linear_velocity=vector(.1,0,0)
    if kind=='old_collision':col.time_stamp=10
    if kind=='normal':col.normal=vector(1,0,0)
    if kind=='depth':col.penetration_depth=.021
    if kind=='curb':st.kinematics_estimated.position=vector(0,2,.425);col.object_name='Curb'
    def read(**kwargs):
        if kind!='frozen':stamp[0]+=1
        st.timestamp=stamp[0]
        if kind=='position_drift':st.kinematics_estimated.position.z_val=.425+(.04 if stamp[0]%2 else 0.)
        if kind=='regressed_state' and stamp[0]>=105:st.timestamp=50
        if kind=='new_wall_event' and stamp[0]>=105:col.time_stamp=12;col.object_name='Wall'
        if kind=='slow_rpc':clock[0]+=.7
        return st
    session._client=NS(getMultirotorState=read,simGetCollisionInfo=lambda **k:col)
    assert session._poll_landed_detailed('Drone1',3.,.2) == (kind in ('ok','standard_landed'))


def test_failed_landing_preparation_does_not_land_disarm_or_release():
    from flight_modes.shared_flight_session import SessionPhase
    session=SharedFlightSession('fake');session._adapter=NS(vehicle_name='Drone1')
    session._client=Mock();session._scene_landing_prepare=Mock(return_value=False)
    session.state.phase=SessionPhase.AIRBORNE
    assert not session.land_and_disarm()
    assert session.state.phase==SessionPhase.MANUAL_INTERVENTION_REQUIRED
    session.client.landAsync.assert_not_called()
    session.client.armDisarm.assert_not_called()
    session.client.enableApiControl.assert_not_called()

import copy,json,os,socket,struct,sys
from types import SimpleNamespace as NS
import pytest
from control.ground_reference import capture_ground_reference,valid_ground_reference
from control.local_simulator_identity import _listener_pids,local_simulator_identity
from coordination.operator_common import OperatorError
from coordination.operator_runtime import AirSimPreflight

IDENTITY=dict(port=41451,pid=123,process_start_filetime=456)
def vec(x=0.,y=0.,z=0.):return NS(x_val=x,y_val=y,z_val=z)
def collision(stamp=50):return NS(has_collided=True,time_stamp=stamp,object_name='Ground_5',normal=vec(0,0,-1.),penetration_depth=0.)
def profile():return NS(names=('Drone1','Drone2'),settings={'Vehicles':{'Drone1':{'Y':0.},'Drone2':{'Y':3.}}},
    settings_path='unused',map=NS(revision='r1'),safety_distance=2.,
    service=NS(allow_legacy_readiness=True,host='127.0.0.1',port=12345,snapshot_max_age_s=.6))
def state():return dict(position_ned_m=[0.,0.,1.1],velocity_ned_mps=[0.,0.,0.],sim_timestamp_ns=100,landed_state=0,yaw_rad=0.)


@pytest.mark.parametrize('bad',['velocity','height','collision_time','normal','depth','profile','identity'])
def test_reference_is_bound_and_strictly_validated(bad):
    p=profile();ref=capture_ground_reference(p,'Drone1',state(),collision(),simulator_identity=IDENTITY)
    assert valid_ground_reference(p,'Drone1',ref)
    if bad=='velocity':ref['velocity_ned_mps']=[.1,0.,0.]
    if bad=='height':ref['position_ned_m'][2]=float('nan')
    if bad=='collision_time':ref['collision_timestamp_ns']=True
    if bad=='normal':ref['collision_normal_ned']=[1.,0.,0.]
    if bad=='depth':ref['collision_penetration_depth']=.021
    if bad=='profile':p.map.revision='r2'
    if bad=='identity':ref['reference_simulator_identity']['pid']=False
    assert not valid_ground_reference(p,'Drone1',ref)


@pytest.fixture
def preflight(monkeypatch):
    p=profile()
    class Client:
        def __init__(self):self.stamp=100;self.columns={n:collision() for n in p.names};self.api=False;self.closed=False
        def simIsPause(self):return False
        def listVehicles(self):return list(p.names)
        def getSettingsString(self):return json.dumps(p.settings)
        def isApiControlEnabled(self,vehicle_name):return self.api
        def getMultirotorState(self,vehicle_name):
            self.stamp+=1
            return NS(timestamp=self.stamp,landed_state=0,ready=True,can_arm=True,
                kinematics_estimated=NS(position=vec(0,0,1.1),linear_velocity=vec(),orientation=None))
        def simGetCollisionInfo(self,vehicle_name):return self.columns[vehicle_name]
    c=Client();c.client=NS(close=lambda:setattr(c,'closed',True))
    monkeypatch.setitem(sys.modules,'airsim',NS(MultirotorClient=lambda **kw:c,to_eularian_angles=lambda q:(0,0,0)))
    monkeypatch.setattr('adapters.airsim_client.AirSimClientAdapter._ensure_airsim_importable',lambda:None)
    monkeypatch.setattr('coordination.operator_map_runtime.verify_map',lambda p,c:None)
    tf=NS(validate=lambda c:NS(validated=True),to_common_ned=lambda n,v:[v[0],v[1]+p.settings['Vehicles'][n]['Y'],v[2]])
    monkeypatch.setattr('coordination.coordinate_transform.CoordinateTransformer.from_settings_json',lambda *a:tf)
    monkeypatch.setattr('coordination.operator_runtime.time.sleep',lambda _:None)
    monkeypatch.setattr('coordination.operator_runtime.socket.create_connection',lambda *a,**kw:(_ for _ in ()).throw(ConnectionRefusedError()))
    monkeypatch.setattr('control.local_simulator_identity.local_simulator_identity',lambda:copy.deepcopy(IDENTITY))
    return NS(p=p,c=c,probe=AirSimPreflight(p))


def test_read_only_preflight_captures_real_reference_fields(preflight):
    e=preflight;states=e.probe()
    assert e.c.closed and states['Drone2']['position_ned_m']==[0,3.,1.1]
    assert all(valid_ground_reference(e.p,n,s) for n,s in states.items())
    assert states['Drone1']['collision_timestamp_ns']==50
    assert states['Drone1']['reference_simulator_identity']==IDENTITY


@pytest.mark.parametrize('bad',['wall','normal','depth','unknown_api'])
def test_preflight_rejects_invalid_ground_or_release(preflight,bad):
    e=preflight;c=e.c.columns['Drone1']
    if bad=='wall':c.object_name='GroundWall'
    if bad=='normal':c.normal=vec(1,0,0)
    if bad=='depth':c.penetration_depth=.021
    if bad=='unknown_api':e.c.api=None
    with pytest.raises(OperatorError):e.probe()
    assert e.c.closed


def test_preflight_rejects_new_collision_between_samples(preflight):
    e=preflight;calls={n:0 for n in e.p.names}
    def read(vehicle_name):
        calls[vehicle_name]+=1
        return collision(50+int(calls[vehicle_name]>1))
    e.c.simGetCollisionInfo=read
    with pytest.raises(OperatorError,match='changed during preflight'):e.probe()


def test_preflight_rejects_server_replacement(preflight,monkeypatch):
    values=iter([IDENTITY,dict(IDENTITY,pid=999)])
    monkeypatch.setattr('control.local_simulator_identity.local_simulator_identity',lambda:next(values))
    with pytest.raises(OperatorError,match='listener changed'):preflight.probe()


def test_preflight_duplicate_is_reread_without_renewing_budget(preflight):
    e=preflight;original=e.c.getMultirotorState;count={n:0 for n in e.p.names}
    def read(vehicle_name):
        count[vehicle_name]+=1;s=original(vehicle_name)
        s.timestamp=1000 if count[vehicle_name]<=2 else 1001
        return s
    e.c.getMultirotorState=read
    states=e.probe()
    assert all(s['sim_timestamp_ns']==1001 for s in states.values())
    assert all(c==3 for c in count.values())
    assert all(s['preflight_duplicate_reads']==1 for s in states.values())


@pytest.mark.parametrize('bad',['frozen','regressed','deadline'])
def test_preflight_retries_never_accept_frozen_regressed_or_late_state(preflight,monkeypatch,bad):
    e=preflight;original=e.c.getMultirotorState;count={n:0 for n in e.p.names};clock=NS(now=0.)
    monkeypatch.setattr('coordination.operator_runtime.time.monotonic',lambda:clock.now)
    def read(vehicle_name):
        count[vehicle_name]+=1;s=original(vehicle_name)
        if bad=='frozen':s.timestamp=1000
        elif bad=='regressed':s.timestamp=1000 if count[vehicle_name]==1 else 999
        elif count[vehicle_name]>1:clock.now=1.
        return s
    e.c.getMultirotorState=read
    with pytest.raises(OperatorError):e.probe()
    assert e.c.closed


def test_tcp_table_parser_is_bounded_and_uses_network_port_order():
    row=struct.pack('<IIIIII',2,int.from_bytes(socket.inet_aton('127.0.0.1'),'little'),socket.htons(41451),0,0,123)
    assert _listener_pids(struct.pack('<I',1)+row,41451)=={123}
    assert not _listener_pids(struct.pack('<I',1)+row,8000)
    with pytest.raises(ValueError):_listener_pids(struct.pack('<I',2)+row,41451)


@pytest.mark.skipif(os.name!='nt',reason='Windows native listener identity')
def test_native_owner_matches_current_process_without_any_airsim_server():
    with socket.socket() as listener:
        listener.bind(('127.0.0.1',0));listener.listen(1)
        result=local_simulator_identity(listener.getsockname()[1])
        assert result is not None and result['pid']==os.getpid()


def test_nanosecond_evidence_survives_backend_json_without_float_conversion():
    p=profile();s=state();s['sim_timestamp_ns']=1795960000000000033
    col=collision(1795960000000000001)
    ref=capture_ground_reference(p,'Drone1',s,col,simulator_identity=IDENTITY)
    restored=json.loads(json.dumps(ref))
    assert restored['collision_timestamp_ns']==1795960000000000001
    assert valid_ground_reference(p,'Drone1',restored)

"""Faults must never turn an accepted recovery request into a false cleanup."""
import json
from types import SimpleNamespace as NS
import pytest

from control.recovery_landing import RecoveryLanding


def vec(x=0.,y=0.,z=0.):return NS(x_val=x,y_val=y,z_val=z)


@pytest.fixture
def recovery(monkeypatch):
    clock=NS(now=1.)
    settings={'Vehicles':{'Drone1':dict(X=0.,Y=0.,Z=0.),'Drone2':dict(X=0.,Y=3.,Z=0.)}}
    profile=NS(names=tuple(settings['Vehicles']),settings=settings,settings_path='unused',safety_distance=2.,
               service=NS(host='127.0.0.1',port=12345,snapshot_max_age_s=.6))
    class Client:
        def __init__(self):
            self.calls=[];self.landed={n:1 for n in profile.names};self.api={n:True for n in profile.names}
            self.stamp=100;self.freeze=False;self.collision='Ground_5';self.new_wall=False;self.release_ok=True
        def listVehicles(self):return list(profile.names)
        def getSettingsString(self):return json.dumps(settings)
        def simIsPause(self):return False
        def getMultirotorState(self,vehicle_name):
            if not self.freeze:self.stamp+=1
            return NS(timestamp=self.stamp,landed_state=self.landed[vehicle_name],
                kinematics_estimated=NS(position=vec(0.,0.,1.1 if self.landed[vehicle_name]==0 else -2.),linear_velocity=vec()))
        def simGetCollisionInfo(self,vehicle_name):
            wall=self.new_wall and ('land',vehicle_name) in self.calls
            return NS(has_collided=True,time_stamp=2 if wall else 1,
                      object_name='Wall' if wall else self.collision,normal=vec(0.,0.,-1.),penetration_depth=0.)
        def isApiControlEnabled(self,vehicle_name):return self.api[vehicle_name]
        def enableApiControl(self,enabled,vehicle_name):
            self.calls.append(('api',vehicle_name,enabled))
            if enabled or self.release_ok:self.api[vehicle_name]=enabled
        def landAsync(self,vehicle_name,timeout_sec):
            self.calls.append(('land',vehicle_name));self.landed[vehicle_name]=0
        def armDisarm(self,value,vehicle_name):self.calls.append(('arm',vehicle_name,value));return True
        def cancelLastTask(self,vehicle_name):self.calls.append(('cancel',vehicle_name))
    c=Client();locks=[];released=[]
    def acquire(mode,name):
        lock=NS(closed=False,name=name);locks.append(lock);return lock
    def release(lock):lock.closed=True;released.append(lock.name)
    monkeypatch.setattr('coordination.operator_map_runtime.verify_map',lambda p,c:None)
    monkeypatch.setattr('coordination.coordinate_transform.CoordinateTransformer.from_settings_json',
                        lambda *a:NS(validate=lambda c:NS(validated=True)))
    monkeypatch.setattr('control.recovery_landing.socket.create_connection',
                        lambda *a,**kw:(_ for _ in ()).throw(ConnectionRefusedError()))
    def make(**kw):
        return RecoveryLanding(profile,c,clock=lambda:clock.now,sleep=lambda t:setattr(clock,'now',clock.now+t),
            lock_acquire=kw.pop('lock_acquire',acquire),lock_release=release,timeout_s=kw.pop('timeout_s',2.),**kw)
    return NS(c=c,p=profile,make=make,locks=locks,released=released)


def test_landing_then_disarm_then_release_with_no_takeoff_or_arming(recovery):
    e=recovery;report=e.make().run()
    assert report['cleanup_verified']
    assert set(e.released)==set(e.p.names)
    for n in e.p.names:
        assert e.c.calls.index(('land',n))<e.c.calls.index(('arm',n,False))<e.c.calls.index(('api',n,False))
        assert report['vehicle_results'][n]['landing_confirmed']
    assert not any(c[0]=='arm' and c[2] is True for c in e.c.calls)


def test_all_vehicle_locks_required_before_any_write(recovery):
    e=recovery
    def acquire(mode,name):return None if name=='Drone2' else NS(closed=False,name=name)
    result=e.make(lock_acquire=acquire).run()
    assert not result['cleanup_verified'] and 'controller_busy' in result['reason']
    assert not e.c.calls
    assert e.released==['Drone1']


def test_new_collision_cancels_landing_and_preserves_api_control(recovery):
    e=recovery;e.c.new_wall=True
    result=e.make().run()
    assert not result['cleanup_verified'] and 'recovery_collision' in result['reason']
    assert ('cancel','Drone1') in e.c.calls
    assert not any(c[0]=='arm' for c in e.c.calls)
    assert all(e.c.api.values())


def test_new_collision_timestamp_is_checked_even_after_one_frame_pulse(recovery):
    e=recovery;e.c.new_wall=True;read=e.c.simGetCollisionInfo
    def collision(**kw):
        c=read(**kw)
        if c.object_name=='Wall':c.has_collided=False
        return c
    e.c.simGetCollisionInfo=collision
    assert not e.make().run()['cleanup_verified']
    assert ('cancel','Drone1') in e.c.calls
    assert not any(c[0]=='arm' for c in e.c.calls)


def test_old_wall_contact_prevents_any_control_write(recovery):
    e=recovery;e.c.collision='Wall'
    assert not e.make().run()['cleanup_verified']
    assert not e.c.calls


def test_frozen_state_cannot_confirm_landing(recovery):
    e=recovery;e.c.freeze=True
    result=e.make().run()
    assert not result['cleanup_verified'] and 'stale' in result['reason']
    assert not any(c[0]=='arm' for c in e.c.calls)


def test_failed_api_release_is_not_cleanup_success(recovery):
    e=recovery;e.c.release_ok=False
    result=e.make().run()
    assert not result['cleanup_verified']
    assert result['vehicle_results']['Drone1']['landing_confirmed']
    assert not result['vehicle_results']['Drone1']['api_control_released']


def test_intersecting_descent_columns_are_rejected(recovery):
    e=recovery;e.p.settings['Vehicles']['Drone2']['Y']=1.
    assert 'recovery_separation' in e.make().run()['reason']
    assert not e.c.calls


def test_known_ground_at_rest_can_be_cleaned_without_land_command(recovery):
    e=recovery;e.c.landed={n:0 for n in e.p.names}
    assert e.make().run()['cleanup_verified']
    assert not any(c[0]=='land' for c in e.c.calls)


def test_verified_exact_ground_name_does_not_allow_ground_prefixed_walls(recovery):
    e=recovery;e.c.collision='Ground'
    assert e.make().run()['cleanup_verified']
    e.c.calls.clear();e.c.collision='GroundWall';e.c.api={n:True for n in e.p.names}
    assert not e.make().run()['cleanup_verified']
    assert not e.c.calls


@pytest.mark.parametrize('bad',['wall','normal','depth','height'])
@pytest.mark.parametrize('name',['Ground_2','Ground_3','Ground_4'])
def test_exact_ground3_alias_preserves_contact_checks(recovery,monkeypatch,bad,name):
    e=recovery;refs=startup_refs(e,monkeypatch);preexisting_lagging_ground(e)
    read=e.c.simGetCollisionInfo
    def collision(**kw):
        c=read(**kw);c.object_name=name
        if bad=='wall':c.object_name=name+'_Wall'
        if bad=='normal':c.normal=vec(1,0,0)
        if bad=='depth':c.penetration_depth=.021
        return c
    if bad=='height':refs['Drone1']['position_ned_m'][2]=4.
    e.c.simGetCollisionInfo=collision
    result=e.make(ground_reference=refs).run()
    assert not result['cleanup_verified']
    assert not any(c[0]=='arm' for c in e.c.calls)


@pytest.mark.parametrize('name',['Ground_2','Ground_3','Ground_4'])
def test_exact_verified_ground3_contact_can_confirm_lagging_sdk(recovery,monkeypatch,name):
    e=recovery;refs=startup_refs(e,monkeypatch);preexisting_lagging_ground(e);read=e.c.simGetCollisionInfo
    def collision(**kw):c=read(**kw);c.object_name=name;return c
    e.c.simGetCollisionInfo=collision
    result=e.make(ground_reference=refs,timeout_s=5.).run()
    assert result['cleanup_verified'],result


def test_lost_os_lock_or_revoked_lease_rejects_next_write(recovery):
    e=recovery;worker=e.make()
    original=e.c.landAsync
    def land(**kw):
        original(**kw)
        worker.authority.release('Drone1',worker.controller_id)
    e.c.landAsync=land
    report=worker.run()
    assert not report['cleanup_verified']
    assert not any(c[0]=='arm' for c in e.c.calls)


def test_landing_rechecked_at_the_disarm_boundary(recovery):
    e=recovery;worker=e.make();get_state=e.c.getMultirotorState
    def state(**kw):
        s=get_state(**kw)
        if kw['vehicle_name'] in worker.confirmed:
            s.landed_state=1;s.kinematics_estimated.position=vec(0,0,-2.)
        return s
    e.c.getMultirotorState=state
    assert not worker.run()['cleanup_verified']
    assert not any(c[0]=='arm' for c in e.c.calls)


@pytest.mark.parametrize('pulse',[True,False])
def test_new_ground_contact_waits_for_height_velocity_and_dwell_when_sdk_flag_lags(recovery,pulse):
    e=recovery;original_state=e.c.getMultirotorState;original_collision=e.c.simGetCollisionInfo
    def state(**kw):
        s=original_state(**kw);s.landed_state=1;return s
    def collision(**kw):
        c=original_collision(**kw)
        if e.c.landed[kw['vehicle_name']]==0:c.time_stamp=2;c.has_collided=pulse
        return c
    e.c.getMultirotorState=state;e.c.simGetCollisionInfo=collision
    refs={n:dict(landed_state=0,position_ned_m=[0.,e.p.settings['Vehicles'][n]['Y'],1.1]) for n in e.p.names}
    result=e.make(timeout_s=5.,ground_reference=refs).run()
    assert result['cleanup_verified'],result
    assert all(r['landing_confirmation']=='verified_ground_contact' for r in result['vehicle_results'].values())


@pytest.mark.parametrize('bad',['normal','depth','height','missing_reference'])
def test_lagging_landed_flag_never_hides_bad_new_ground_event(recovery,bad):
    e=recovery;get_state=e.c.getMultirotorState;get_col=e.c.simGetCollisionInfo
    def state(**kw):s=get_state(**kw);s.landed_state=1;return s
    def collision(**kw):
        c=get_col(**kw)
        if e.c.landed[kw['vehicle_name']]==0:
            c.time_stamp=2
            if bad=='normal':c.normal=vec(1.,0.,0.)
            if bad=='depth':c.penetration_depth=.021
        return c
    e.c.getMultirotorState=state;e.c.simGetCollisionInfo=collision
    refs={n:dict(landed_state=0,position_ned_m=[0.,e.p.settings['Vehicles'][n]['Y'],1.1 if bad!='height' else 4.]) for n in e.p.names}
    if bad=='missing_reference':refs={}
    result=e.make(timeout_s=5.,ground_reference=refs).run()
    assert not result['cleanup_verified']
    assert not any(c[0]=='arm' for c in e.c.calls)


def startup_refs(e,monkeypatch):
    from control.ground_reference import capture_ground_reference
    e.p.map=NS(revision='map-r1')
    identity=dict(port=41451,pid=123,process_start_filetime=456)
    monkeypatch.setattr('control.local_simulator_identity.local_simulator_identity',lambda:dict(identity))
    col=NS(has_collided=True,time_stamp=1,object_name='Ground_5',normal=vec(0.,0.,-1.),penetration_depth=0.)
    return {n:capture_ground_reference(e.p,n,dict(landed_state=0,sim_timestamp_ns=99,
        position_ned_m=[0.,e.p.settings['Vehicles'][n]['Y'],1.1],velocity_ned_mps=[0.,0.,0.]),
        col,simulator_identity=identity) for n in e.p.names}


def journal_fixture(e,monkeypatch):
    from control.lifecycle_journal import vehicles_digest
    for member in e.p.settings['Vehicles'].values():member['DefaultVehicleState']='Disarmed'
    refs=startup_refs(e,monkeypatch)
    headers={n:dict(kind='header',version=1,role='flight',task_id='task',vehicle=n,
        vehicles_sha256=vehicles_digest(e.p.settings),simulator_identity=refs[n]['reference_simulator_identity'],
        sim_timestamp_ns=100,initial_released=True) for n in e.p.names}
    return refs,headers


def journal_events(*calls):
    out=[]
    for i,(api,arg,value) in enumerate(calls,1):
        out.extend([dict(kind='intent',sequence=i,api=api,value=arg),dict(kind='receipt',sequence=i,outcome='returned',value=value)])
    return out


def test_mixed_cleaned_and_airborne_vehicles_do_not_repeat_disarm(recovery,monkeypatch):
    e=recovery;refs,h=journal_fixture(e,monkeypatch);e.c.landed['Drone1']=0;e.c.api['Drone1']=False
    hist={'Drone1':[[h['Drone1'],*journal_events(('armDisarm',False,True),('enableApiControl',False,None))]]}
    original=e.c.armDisarm
    def arm(value,vehicle_name):
        assert vehicle_name!='Drone1','already-disarmed vehicle must not repeat disarm'
        return original(value,vehicle_name)
    e.c.armDisarm=arm
    result=e.make(ground_reference=refs,task_id='task',lifecycle_histories=hist).run()
    assert result['cleanup_verified'],result
    assert result['vehicle_results']['Drone1']['disarm_confirmation']=='disarm_receipt'
    assert not any(c[1]=='Drone1' for c in e.c.calls)
    assert ('land','Drone2') in e.c.calls


def test_never_submitted_and_already_disarmed_with_residual_api(recovery,monkeypatch):
    e=recovery;refs,h=journal_fixture(e,monkeypatch);e.c.landed={n:0 for n in e.p.names};e.c.api['Drone2']=False
    hist={'Drone1':[[h['Drone1'],*journal_events(('armDisarm',False,True))]],'Drone2':[[h['Drone2']]]}
    e.c.armDisarm=lambda *a,**kw:pytest.fail('no repeated disarm or arming allowed')
    result=e.make(ground_reference=refs,task_id='task',lifecycle_histories=hist).run()
    assert result['cleanup_verified'],result
    assert e.c.calls==[('api','Drone1',False)]
    assert result['vehicle_results']['Drone2']['disarm_confirmation']=='never_submitted'


@pytest.mark.parametrize('bad',['wrong_task','pending','false_receipt','later_rearm','instance','future'])
def test_untrusted_or_incomplete_journal_cannot_make_false_disarm_succeed(recovery,monkeypatch,bad):
    e=recovery;refs,h=journal_fixture(e,monkeypatch);e.c.landed={n:0 for n in e.p.names}
    rows=[h['Drone1'],*journal_events(('armDisarm',False,True))]
    if bad=='wrong_task':h['Drone1']['task_id']='other'
    if bad=='pending':rows.append(dict(kind='intent',sequence=2,api='armDisarm',value=True))
    if bad=='false_receipt':rows[-1]['value']=False
    if bad=='later_rearm':rows+= [dict(kind='intent',sequence=2,api='armDisarm',value=True),dict(kind='receipt',sequence=2,outcome='returned',value=True)]
    if bad=='instance':h['Drone1']['simulator_identity']=dict(port=41451,pid=999,process_start_filetime=456)
    if bad=='future':h['Drone1']['sim_timestamp_ns']=999999
    e.c.armDisarm=lambda *a,**kw:False
    result=e.make(ground_reference=refs,task_id='task',lifecycle_histories={'Drone1':[rows]}).run()
    assert not result['cleanup_verified']
    assert not result['vehicle_results']['Drone1']['disarmed']
    assert not any(c==('api','Drone1',False) for c in e.c.calls)


def test_recovery_header_alone_cannot_prove_never_armed(recovery,monkeypatch):
    e=recovery;refs,h=journal_fixture(e,monkeypatch);h['Drone1']['role']='recovery'
    e.c.armDisarm=lambda *a,**kw:False
    result=e.make(ground_reference=refs,task_id='task',lifecycle_histories={'Drone1':[[h['Drone1']]]}).run()
    assert not result['cleanup_verified']


def test_completed_recovery_receipt_after_original_unconfirmed_flight(recovery,monkeypatch):
    e=recovery;refs,h=journal_fixture(e,monkeypatch);e.c.landed={n:0 for n in e.p.names}
    import copy
    recovery_header=copy.deepcopy(h['Drone1']);recovery_header.update(role='recovery',initial_released=False)
    history=[[h['Drone1'],*journal_events(('armDisarm',True,True))],
             [recovery_header,*journal_events(('armDisarm',False,True))]]
    result=e.make(ground_reference=refs,task_id='task',lifecycle_histories={'Drone1':history}).run()
    assert result['cleanup_verified'],result
    assert not any(c[0]=='arm' and c[1]=='Drone1' for c in e.c.calls)


def preexisting_lagging_ground(e,pulse=False):
    e.c.landed={n:0 for n in e.p.names}
    get_state=e.c.getMultirotorState
    def state(**kw):
        s=get_state(**kw);s.landed_state=1;return s
    def col(**kw):return NS(has_collided=pulse,time_stamp=2,object_name='Ground',normal=vec(0.,0.,-1.),penetration_depth=0.)
    e.c.getMultirotorState=state;e.c.simGetCollisionInfo=col


@pytest.mark.parametrize('pulse',[True,False])
def test_preexisting_touchdown_uses_original_preflight_history_without_seeding_worker_baseline(recovery,monkeypatch,pulse):
    e=recovery;refs=startup_refs(e,monkeypatch);preexisting_lagging_ground(e,pulse)
    worker=e.make(timeout_s=5.,ground_reference=refs);result=worker.run()
    assert result['cleanup_verified'],result
    assert worker.baselines=={n:2 for n in e.p.names}  # takeover baseline was not rewritten to preflight1
    assert all(v['landing_confirmation']=='verified_ground_contact' for v in result['vehicle_results'].values())
    assert any(r['historical_contact'] and r['confirmed'] for r in result['observation_trace'])
    assert all(('arm',n,False) in e.c.calls and ('api',n,False) in e.c.calls for n in e.p.names)


@pytest.mark.parametrize('bad',['missing_history','unknown_identity','new_process','reused_pid','profile','reference_ahead',
                              'normal','depth','height','speed','frozen'])
def test_preexisting_sdk_lag_never_cleans_up_without_all_evidence(recovery,monkeypatch,bad):
    e=recovery;refs=startup_refs(e,monkeypatch);preexisting_lagging_ground(e)
    if bad=='missing_history':refs={n:{k:v for k,v in r.items() if not k.startswith('reference_') and not k.startswith('collision_')} for n,r in refs.items()}
    if bad=='unknown_identity':
        for r in refs.values():r['reference_simulator_identity']=None
    if bad=='new_process':monkeypatch.setattr('control.local_simulator_identity.local_simulator_identity',lambda:dict(port=41451,pid=999,process_start_filetime=456))
    if bad=='reused_pid':monkeypatch.setattr('control.local_simulator_identity.local_simulator_identity',lambda:dict(port=41451,pid=123,process_start_filetime=999))
    if bad=='profile':e.p.map.revision='different-map'
    if bad=='reference_ahead':
        for r in refs.values():r['sim_timestamp_ns']=10000
    if bad in ('normal','depth'):
        original=e.c.simGetCollisionInfo
        def col(**kw):
            value=original(**kw)
            if bad=='normal':value.normal=vec(1.,0.,0.)
            else:value.penetration_depth=.021
            return value
        e.c.simGetCollisionInfo=col
    if bad=='height':
        for r in refs.values():r['position_ned_m'][2]=2.
    if bad=='speed':
        original=e.c.getMultirotorState
        def state(**kw):s=original(**kw);s.kinematics_estimated.linear_velocity=vec(0.,0.,.06);return s
        e.c.getMultirotorState=state
    if bad=='frozen':e.c.freeze=True
    result=e.make(timeout_s=5.,ground_reference=refs).run()
    assert not result['cleanup_verified'],bad
    assert not any(c[0]=='arm' or c[0]=='api' and c[2] is False for c in e.c.calls)


def test_latched_wall_without_collision_pulse_is_rejected_before_api_write(recovery):
    e=recovery;e.c.collision='Wall';original=e.c.simGetCollisionInfo
    def col(**kw):value=original(**kw);value.has_collided=False;return value
    e.c.simGetCollisionInfo=col
    assert 'recovery_collision' in e.make().run()['reason']
    assert not e.c.calls


def test_new_wall_during_historical_recovery_cancels_landing(recovery,monkeypatch):
    e=recovery;refs=startup_refs(e,monkeypatch);preexisting_lagging_ground(e);original=e.c.simGetCollisionInfo
    def col(vehicle_name):
        value=original(vehicle_name=vehicle_name)
        if ('land',vehicle_name) in e.c.calls:value.time_stamp=3;value.object_name='Wall'
        return value
    e.c.simGetCollisionInfo=col
    result=e.make(timeout_s=5.,ground_reference=refs).run()
    assert not result['cleanup_verified']
    assert ('cancel','Drone1') in e.c.calls
    assert not any(c[0]=='arm' or c[0]=='api' and c[2] is False for c in e.c.calls)


def test_regressed_collision_timestamp_cannot_be_rebased(recovery):
    e=recovery;reads={n:0 for n in e.p.names}
    def col(vehicle_name):
        reads[vehicle_name]+=1
        return NS(has_collided=False,time_stamp=2 if reads[vehicle_name]==1 else 1,
                  object_name='Ground_5',normal=vec(0.,0.,-1.),penetration_depth=0.)
    e.c.simGetCollisionInfo=col
    result=e.make().run()
    assert 'collision_timestamp_regressed' in result['reason']
    assert not e.c.calls


@pytest.mark.parametrize('touchdown',[False,True])
def test_early_sdk_landed_flag_keeps_historical_floor_but_never_disarms_in_air(recovery,monkeypatch,touchdown):
    e=recovery;refs=startup_refs(e,monkeypatch)
    original=e.c.getMultirotorState
    reads={n:0 for n in e.p.names}
    def state(vehicle_name):
        s=original(vehicle_name=vehicle_name);reads[vehicle_name]+=1
        landing=('land',vehicle_name) in e.c.calls
        s.landed_state=0 if landing else 1
        reached=touchdown and reads[vehicle_name]>12
        s.kinematics_estimated.position=vec(0,0,1.1 if reached else -2.)
        return s
    def collision(vehicle_name):
        return NS(has_collided=False,time_stamp=1,object_name='Ground_5',normal=vec(0,0,-1),penetration_depth=0.)
    e.c.getMultirotorState=state;e.c.simGetCollisionInfo=collision
    report=e.make(timeout_s=5.,ground_reference=refs).run()
    assert report['cleanup_verified']==touchdown,report
    assert any(r['reported_landed_state']==0 and r['position'][2]<0 and not r['confirmed']
        for r in report['observation_trace'])
    if not touchdown:
        assert not any(c[0]=='arm' or c[0]=='api' and c[2] is False for c in e.c.calls)

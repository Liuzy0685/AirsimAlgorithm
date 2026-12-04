"""Startup coordination waits only before control, never renews stale frames."""
from types import SimpleNamespace as NS
import pytest
import os
from coordination.controller_link import ControllerLink
from coordination.runtime_config import ServiceConfig
from coordination.startup_barrier import StartupBarrier
from control.swarm_flight_bridge import SwarmFlightBridge
from control.velocity_controller import VelocityCommandRejected

@pytest.mark.parametrize('failure,reason',[('disconnected','disconnected'),('missing','missing'),('incomplete','incomplete'),('errors','collection_errors'),('fleet','fleet_mismatch'),('expired','expired'),('future','invalid_age'),('nan','invalid_age')])
def test_snapshot_diagnostic_does_not_refresh(failure,reason):
    link=ControllerLink(ServiceConfig(),'Drone1',['Drone1'],clock=lambda:10.)
    link._connected=failure!='disconnected'
    s=NS(timestamp=10.,sequence_id=3,collection_complete=True,errors={},states={'Drone1':NS()})
    link._snapshot=s
    if failure=='missing':link._snapshot=None
    if failure=='incomplete':s.collection_complete=False
    if failure=='errors':s.errors={'Drone1':'timestamp did not advance'}
    if failure=='fleet':s.states={}
    if failure=='expired':s.timestamp=9.39
    if failure=='future':s.timestamp=11.
    if failure=='nan':s.timestamp=float('nan')
    assert link.snapshot_diagnostic()['reason']==reason
    assert link.snapshot() is None
    assert link.snapshot_with_diagnostic()[0] is None
    assert link.snapshot_with_diagnostic()[1]['reason']==reason
    if failure!='nan':assert s.timestamp==({'expired':9.39,'future':11.}.get(failure,10.))

def fake_bridge(monkeypatch,available):
    clock=NS(now=0.)
    monkeypatch.setattr('control.swarm_flight_bridge.time.monotonic',lambda:clock.now)
    monkeypatch.setattr('control.swarm_flight_bridge.time.sleep',lambda t:setattr(clock,'now',clock.now+t))
    b=SwarmFlightBridge.__new__(SwarmFlightBridge);b.session=NS(_owns_lock=True);b.name='Drone1'
    b.cfg=NS(startup_timeout_s=.2);b.startup_barrier=None;b._initial_acquire_checked=False
    b.link=NS(snapshot=lambda:NS() if available(clock.now) else None,
        snapshot_diagnostic=lambda:dict(reason='ready' if available(clock.now) else 'incomplete',sequence_id=1))
    b.link.snapshot_with_diagnostic=lambda:(b.link.snapshot(),b.link.snapshot_diagnostic())
    b.fail=lambda reason:(_ for _ in ()).throw(VelocityCommandRejected(reason))
    return b,clock

def test_first_acquisition_waits_for_new_valid_state(monkeypatch):
    b,c=fake_bridge(monkeypatch,lambda now:now>=.1)
    b.guard_lifecycle('enableApiControl',(True,),{})
    assert .1<=c.now<.2 and b._initial_acquire_checked

def test_permanent_invalid_state_times_out_without_first_acquisition(monkeypatch):
    b,c=fake_bridge(monkeypatch,lambda now:False)
    with pytest.raises(VelocityCommandRejected,match='startup_authoritative_state_timeout'):b.guard_lifecycle('enableApiControl',(True,),{})
    assert not b._initial_acquire_checked

def test_after_acquisition_stale_state_is_rejected_immediately(monkeypatch):
    b,c=fake_bridge(monkeypatch,lambda now:False);b._initial_acquire_checked=True
    with pytest.raises(VelocityCommandRejected,match='authoritative_snapshot_unavailable'):b.guard_lifecycle('armDisarm',(True,),{})
    assert c.now==0.

def test_stop_during_startup_never_acquires_control(monkeypatch,tmp_path):
    b,c=fake_bridge(monkeypatch,lambda now:False);b.session.stop_file=tmp_path/'stop';b.session.stop_file.touch()
    with pytest.raises(VelocityCommandRejected,match='startup_cancelled'):b.guard_lifecycle('enableApiControl',(True,),{})
    assert c.now==0.

def test_five_members_must_all_pass_preflight_and_abort_is_global(monkeypatch,tmp_path):
    monkeypatch.setattr('coordination.startup_barrier.local_simulator_identity',lambda:dict(pid=1))
    names=[f'Drone{i}' for i in range(1,6)]
    barriers=[StartupBarrier(tmp_path,'task',names,n,15.) for n in names]
    for b in barriers[:-1]:b.publish()
    assert not barriers[0].ready()
    barriers[-1].publish();assert all(b.ready() for b in barriers)
    barriers[2].abort()
    with pytest.raises(RuntimeError,match='aborted'):barriers[0].ready()

def test_barrier_rejects_wrong_task_and_duplicate_ready(monkeypatch,tmp_path):
    monkeypatch.setattr('coordination.startup_barrier.local_simulator_identity',lambda:None)
    a=StartupBarrier(tmp_path,'old',['Drone1'],'Drone1',15.);a.publish()
    b=StartupBarrier(tmp_path,'new',['Drone1'],'Drone1',15.)
    with pytest.raises(RuntimeError,match='mismatched'):b.ready()
    with pytest.raises(RuntimeError,match='duplicate'):b.publish()


def test_marker_published_during_file_read_is_not_misclassified_as_future(monkeypatch,tmp_path):
    from pathlib import Path
    import coordination.startup_barrier as module
    clock=NS(now=10.)
    monkeypatch.setattr(module,'local_simulator_identity',lambda:dict(pid=1))
    monkeypatch.setattr(module.time,'monotonic',lambda:clock.now)
    a=StartupBarrier(tmp_path,'task',['Drone1','Drone2'],'Drone1',15.)
    b=StartupBarrier(tmp_path,'task',['Drone1','Drone2'],'Drone2',15.)
    a.publish();original=Path.read_text
    def read(path,*args,**kwargs):
        if path.name=='Drone2.json' and not path.exists():
            clock.now+=.001;b.publish();clock.now+=.001
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'read_text',read)
    assert a.ready()


@pytest.mark.parametrize('interleaving',['expires','aborts'])
def test_marker_expiry_or_abort_during_file_reads_still_rejects(monkeypatch,tmp_path,interleaving):
    from pathlib import Path
    import coordination.startup_barrier as module
    clock=NS(now=10.)
    monkeypatch.setattr(module,'local_simulator_identity',lambda:dict(pid=1))
    monkeypatch.setattr(module.time,'monotonic',lambda:clock.now)
    a=StartupBarrier(tmp_path,'task',['Drone1','Drone2'],'Drone1',15.)
    b=StartupBarrier(tmp_path,'task',['Drone1','Drone2'],'Drone2',15.)
    a.publish();b.publish();original=Path.read_text
    def read(path,*args,**kwargs):
        value=original(path,*args,**kwargs)
        if path.name=='Drone2.json':
            if interleaving=='expires':clock.now+=15.
            else:b.abort()
        return value
    monkeypatch.setattr(Path,'read_text',read)
    with pytest.raises(RuntimeError,match='expired' if interleaving=='expires' else 'aborted'):a.ready()


@pytest.mark.parametrize('stamp',[11.,-6.,float('nan'),float('inf'),True,'10'])
def test_genuinely_future_expired_or_invalid_marker_still_rejects(monkeypatch,tmp_path,stamp):
    import json
    import coordination.startup_barrier as module
    monkeypatch.setattr(module,'local_simulator_identity',lambda:dict(pid=1))
    monkeypatch.setattr(module.time,'monotonic',lambda:10.)
    a=StartupBarrier(tmp_path,'task',['Drone1'],'Drone1',15.);a.publish()
    path=tmp_path/'Drone1.json';value=json.loads(path.read_text());value['ready_at']=stamp
    path.write_text(json.dumps(value))
    with pytest.raises(RuntimeError,match='vehicle=Drone1 reason='):a.ready()


def test_temporarily_unreadable_marker_waits_without_claiming_ready(monkeypatch,tmp_path):
    from pathlib import Path
    import coordination.startup_barrier as module
    monkeypatch.setattr(module,'local_simulator_identity',lambda:dict(pid=1))
    a=StartupBarrier(tmp_path,'task',['Drone1'],'Drone1',15.);a.publish()
    original=Path.read_text;calls=[]
    def read(path,*args,**kwargs):
        calls.append(1)
        if len(calls)==1:raise PermissionError(13,'temporarily unreadable')
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'read_text',read)
    assert not a.ready()
    assert a.diagnostic['reason']=='marker_unreadable'
    assert a.diagnostic['vehicle']=='Drone1'
    assert a.ready() and a.diagnostic==dict(reason='ready',read_error_count=1)


def test_read_retry_does_not_renew_original_marker_deadline(monkeypatch,tmp_path):
    from pathlib import Path
    import coordination.startup_barrier as module
    clock=NS(now=10.)
    monkeypatch.setattr(module,'local_simulator_identity',lambda:dict(pid=1))
    monkeypatch.setattr(module.time,'monotonic',lambda:clock.now)
    a=StartupBarrier(tmp_path,'task',['Drone1'],'Drone1',15.);a.publish()
    original=Path.read_text;calls=[]
    def read(path,*args,**kwargs):
        calls.append(1)
        if len(calls)==1:raise PermissionError(13,'temporarily unreadable')
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'read_text',read)
    assert not a.ready()
    clock.now=26.
    with pytest.raises(RuntimeError,match='reason=expired'):a.ready()


def test_persistent_marker_read_failure_times_out_without_acquisition(monkeypatch):
    b,c=fake_bridge(monkeypatch,lambda now:True)
    b.startup_barrier=NS(ready=lambda:False,diagnostic=dict(reason='marker_unreadable',vehicle='Drone2'))
    with pytest.raises(VelocityCommandRejected,match='startup_barrier_timeout'):
        b.guard_lifecycle('enableApiControl',(True,),{})
    assert not b._initial_acquire_checked and c.now>=.2


@pytest.mark.skipif(os.name!='nt',reason='Native Windows file sharing semantics')
def test_native_windows_sharing_denial_is_not_ready_until_handle_released(monkeypatch,tmp_path):
    import ctypes
    from ctypes import wintypes
    import coordination.startup_barrier as module
    monkeypatch.setattr(module,'local_simulator_identity',lambda:dict(pid=1))
    a=StartupBarrier(tmp_path,'task',['Drone1'],'Drone1',15.);a.publish()
    kernel=ctypes.WinDLL('kernel32',use_last_error=True)
    kernel.CreateFileW.argtypes=[wintypes.LPCWSTR,wintypes.DWORD,wintypes.DWORD,ctypes.c_void_p,wintypes.DWORD,wintypes.DWORD,wintypes.HANDLE]
    kernel.CreateFileW.restype=wintypes.HANDLE
    kernel.CloseHandle.argtypes=[wintypes.HANDLE];kernel.CloseHandle.restype=wintypes.BOOL
    handle=kernel.CreateFileW(str(tmp_path/'Drone1.json'),0x80000000,0,None,3,0x80,None)
    assert handle!=ctypes.c_void_p(-1).value,ctypes.get_last_error()
    try:
        assert not a.ready()
        assert a.diagnostic['reason']=='marker_unreadable'
        assert a.diagnostic['errno']==13
        assert a.diagnostic['winerror'] in (None,5,32,33)
    finally:
        assert kernel.CloseHandle(handle)
    assert a.ready()

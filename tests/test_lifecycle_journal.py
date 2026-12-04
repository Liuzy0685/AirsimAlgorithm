"""Only durable, matched receipts may avoid repeating a completed disarm."""
import json
from types import SimpleNamespace as NS
import pytest
from control.lifecycle_journal import LifecycleJournal,disarm_proof,read_journals
from control.command_authority import CommandAuthority
from control.vehicle_command_gateway import VehicleCommandGateway

@pytest.fixture
def journal(tmp_path,monkeypatch):
    identity=dict(port=41451,pid=123,process_start_filetime=456)
    monkeypatch.setattr('control.lifecycle_journal.local_simulator_identity',lambda:identity.copy())
    v=NS(x_val=0.,y_val=0.,z_val=0.)
    class Raw:
        def __init__(self):self.calls=[]
        def getMultirotorState(self,vehicle_name):return NS(timestamp=101,landed_state=0,kinematics_estimated=NS(linear_velocity=v))
        def isApiControlEnabled(self,vehicle_name):return False
        def armDisarm(self,value,vehicle_name):self.calls.append((value,vehicle_name));return True
    raw=Raw();settings={'Vehicles':{'Drone1':{'DefaultVehicleState':'Disarmed'}}};path=tmp_path/'Drone1.lifecycle.jsonl'
    j=LifecycleJournal(path,task_id='task',name='Drone1',settings=settings,raw=raw)
    authority=CommandAuthority();authority.acquire('Drone1','controller')
    gateway=VehicleCommandGateway(authority,dispatcher=NS(send_velocity_world_ned=lambda *a,**kw:None))
    proxy=gateway.bind_raw_client(raw,vehicle_name='Drone1',controller_id='controller');proxy.lifecycle_journal=j
    def proof():return disarm_proof(read_journals(tmp_path,['Drone1'])['Drone1'],task_id='task',name='Drone1',settings=settings,
        reference=dict(reference_simulator_identity=identity,sim_timestamp_ns=100))
    return NS(j=j,raw=raw,proxy=proxy,path=path,proof=proof,authority=authority)

def test_no_write_header_then_successful_disarm_receipt(journal):
    e=journal;assert e.proof()=='never_submitted'
    assert e.proxy.armDisarm(False,vehicle_name='Drone1') is True
    assert e.proof()=='disarm_receipt'
    rows=[json.loads(s) for s in e.path.read_text().splitlines()]
    assert [r['kind'] for r in rows]==['header','intent','receipt']

def test_durable_intent_precedes_actual_rpc(journal):
    e=journal
    def arm(*a,**kw):
        assert json.loads(e.path.read_text().splitlines()[-1])['kind']=='intent'
        assert e.proof() is None
        return True
    e.raw.armDisarm=arm;e.proxy.armDisarm(False,vehicle_name='Drone1')
    assert e.proof()=='disarm_receipt'

def test_write_ahead_failure_prevents_rpc(journal,monkeypatch):
    e=journal;monkeypatch.setattr(e.j,'begin',lambda *a,**kw:(_ for _ in ()).throw(OSError('disk full')))
    with pytest.raises(OSError):e.proxy.armDisarm(True,vehicle_name='Drone1')
    assert not e.raw.calls

def test_unknown_receipt_after_rpc_is_not_proof(journal,monkeypatch):
    e=journal;monkeypatch.setattr(e.j,'finish',lambda *a,**kw:(_ for _ in ()).throw(OSError('disk full')))
    with pytest.raises(OSError):e.proxy.armDisarm(False,vehicle_name='Drone1')
    assert e.raw.calls and e.proof() is None

def test_recheck_after_journal_fsync_cannot_bypass_safety(journal):
    e=journal;calls=[]
    def guard(*a):
        calls.append(1)
        if len(calls)==2:raise PermissionError('newly stale')
    e.proxy.lifecycle_guard=guard
    with pytest.raises(PermissionError):e.proxy.armDisarm(True,vehicle_name='Drone1')
    assert not e.raw.calls and e.proof() is None

def test_rearming_invalidates_prior_disarm(journal):
    e=journal;e.proxy.armDisarm(False,vehicle_name='Drone1');assert e.proof()=='disarm_receipt'
    e.proxy.armDisarm(True,vehicle_name='Drone1');assert e.proof() is None

def test_false_return_does_not_create_disarm_confirmation(journal):
    e=journal;e.raw.armDisarm=lambda *a,**kw:False
    assert e.proxy.armDisarm(False,vehicle_name='Drone1') is False
    assert e.proof() is None

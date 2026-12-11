"""Spawn application cannot seize an unmanaged process or restart an airborne fleet."""
import sys
from types import SimpleNamespace as NS
import pytest

from coordination.operator_common import OperatorError,atomic_json
from coordination.spawn_simulator import ManagedSpawnSimulator


@pytest.fixture
def environment(tmp_path,monkeypatch):
    editor=tmp_path/'editor.exe';editor.touch()
    project=tmp_path/'Blocks.uproject';project.touch()
    backend=ManagedSpawnSimulator(editor,project,tmp_path/'runtime')
    old=NS(settings_path=tmp_path/'old.json')
    profile=NS(binding_id='new',settings_path=tmp_path/'new.json',map=NS(asset_path='/Game/FlyingCPP/Maps/FlyingExampleMap'))
    identity=dict(pid=123,port=41451,process_start_filetime=456)
    atomic_json(backend.directory/'owned_simulator.json',dict(identity=identity,spawn_configuration_id='old',settings_json=str(old.settings_path)))
    manager=NS(data={'spawn_configurations':{'old':{}}},_profile=lambda _:old)
    monkeypatch.setattr('coordination.spawn_simulator.local_simulator_identity',lambda:identity)
    monkeypatch.setattr(backend,'listening',lambda:True)
    return backend,old,profile,identity,manager


@pytest.mark.parametrize('change',['pid','process_start_filetime'])
def test_unowned_or_reused_pid_never_quits_or_launches(environment,monkeypatch,change):
    backend,old,p,identity,m=environment
    other=dict(identity);other[change]+=1
    monkeypatch.setattr('coordination.spawn_simulator.local_simulator_identity',lambda:other)
    def forbidden(*a,**k):pytest.fail('No simulator write or launch allowed')
    monkeypatch.setattr('coordination.spawn_simulator.subprocess.Popen',forbidden)
    with pytest.raises(OperatorError) as exc:backend.apply(p,backend.directory,m)
    assert exc.value.code=='unmanaged_simulator'


def test_owned_instance_must_pass_old_profile_ground_checks_before_restart(environment,monkeypatch):
    backend,old,p,identity,m=environment
    def reject(profile):
        assert profile is old
        raise OperatorError('vehicle_not_released','airborne or owned',409)
    monkeypatch.setattr('coordination.operator_runtime.AirSimPreflight',lambda profile:lambda:reject(profile))
    monkeypatch.setattr('coordination.spawn_simulator.subprocess.Popen',lambda *a,**k:pytest.fail('Must not launch'))
    with pytest.raises(OperatorError) as exc:backend.apply(p,backend.directory,m)
    assert exc.value.code=='vehicle_not_released'


def test_listener_change_after_ground_check_prevents_quit(environment,monkeypatch):
    backend,old,p,identity,m=environment
    sequence=iter([identity,dict(identity,process_start_filetime=999)])
    monkeypatch.setattr('coordination.spawn_simulator.local_simulator_identity',lambda:next(sequence))
    monkeypatch.setattr('coordination.operator_runtime.AirSimPreflight',lambda profile:lambda:{})
    with pytest.raises(OperatorError) as exc:backend.apply(p,backend.directory,m)
    assert exc.value.code=='simulator_identity_changed'

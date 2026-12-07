from contextlib import nullcontext
from dataclasses import dataclass
from types import SimpleNamespace as NS
from unittest.mock import Mock
import json
import pytest
from scripts import run_scene_trajectory as runner


@dataclass
class FlightResult:
    success: bool = True
    termination_reason: str = 'mission_complete'


@pytest.fixture
def harness(monkeypatch,tmp_path):
    session=NS(state=NS(phase=NS(name='INITIALIZED')),initialize=Mock(),cleanup=Mock(),client=object())
    mission=NS(radius=110,verify=Mock(return_value=dict(goal_xy=[72.1,-61.9],ground_names=frozenset({'Object_38'}),bounds=(-12,163,-89,45))))
    params=NS(geofence_radius_m=110,target_z_ned=-2,takeoff_timeout_s=20,max_vertical_speed_mps=.5)
    constructor=Mock(return_value=session);constructor.acquire_lock=Mock(return_value=object())
    auto=Mock(return_value=NS(run=Mock(return_value=FlightResult())))
    monkeypatch.setattr(runner,'SharedFlightSession',constructor)
    monkeypatch.setattr(runner.SceneMission,'load',Mock(return_value=mission))
    monkeypatch.setattr(runner.AutomaticModeParams,'from_yaml',Mock(return_value=params))
    monkeypatch.setattr(runner,'AutomaticMode',auto)
    monkeypatch.setattr(runner,'_configure_logging',Mock())
    monkeypatch.setattr(runner.socket,'create_connection',Mock(return_value=nullcontext()))
    output=tmp_path/'result.json'
    argv=['--settings-json','settings','--mission-profile','profile','--blocks-project','project','--flight-config','flight','--result-json',str(output)]
    return NS(session=session,mission=mission,constructor=constructor,auto=auto,output=output,argv=argv)


def test_readonly_admission_never_constructs_flight_controller(harness):
    h=harness
    assert runner.main(h.argv)==0
    h.constructor.acquire_lock.assert_called_once_with('city-trajectory','Drone1')
    h.auto.assert_not_called();h.session.cleanup.assert_called_once()
    assert json.loads(h.output.read_text())['termination_reason']=='scene_preflight_passed_no_flight'


def test_failed_admission_never_starts_flight(harness):
    h=harness;h.mission.verify.side_effect=ValueError('scene_marker_or_origin_mismatch')
    assert runner.main(h.argv+['--fly','--confirm-simulation-clearance'])==1
    h.auto.assert_not_called();h.session.cleanup.assert_called_once()
    result=json.loads(h.output.read_text())
    assert not result['success'] and result['error']=='scene_marker_or_origin_mismatch'


def test_stop_during_admission_cancels_before_controller(harness,tmp_path):
    h=harness
    stop=tmp_path/'stop.requested'
    def admitted(client):
        stop.touch()
        return dict(goal_xy=[72.1,-61.9],ground_names=frozenset({'Object_38'}),bounds=(-12,163,-89,45))
    h.mission.verify.side_effect=admitted
    lifecycle=tmp_path/'lifecycle.json'
    assert runner.main(h.argv+['--fly','--confirm-simulation-clearance','--stop-file',str(stop),
        '--lifecycle-json',str(lifecycle)]) == 1
    h.auto.assert_not_called()
    h.session.cleanup.assert_called_once()
    result=json.loads(h.output.read_text())
    assert result['control_never_acquired'] and result['cleanup_verified']
    assert result['landing_required'] is False
    assert json.loads(lifecycle.read_text())['phase']=='CLEANING_UP'


@pytest.mark.parametrize('phase,exit_code',[('CONTROL_RELEASED',0),('MANUAL_INTERVENTION_REQUIRED',1)])
def test_flight_success_requires_verified_cleanup(harness,phase,exit_code):
    h=harness;h.session.cleanup.side_effect=lambda:setattr(h.session.state.phase,'name',phase)
    assert runner.main(h.argv+['--fly','--confirm-simulation-clearance'])==exit_code
    cli=h.auto.call_args.kwargs['cli_overrides']
    assert cli['local_navigation_mode']=='trajectory' and cli['goal_x']==72.1
    result=json.loads(h.output.read_text())
    assert result['cleanup_verified']==(phase=='CONTROL_RELEASED')
    assert result['success']==(exit_code==0)

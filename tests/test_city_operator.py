import copy
import http.client
import json
from pathlib import Path
import threading
from types import SimpleNamespace

import pytest

from coordination.city_operator import CityProfile, CityMissionManager, CityPreflight, measured_map
from coordination import city_operator
from coordination.operator_common import OperatorError, OperatorMap, atomic_json
from coordination.operator_http import OperatorHTTPServer
from scripts.city_mission_runner import summarize
from scripts import city_mission_runner


@pytest.fixture
def setup_city(tmp_path):
    profile = CityProfile.__new__(CityProfile)
    profile.names = ['Drone1']
    profile.allow_flight = True
    profile.goal = [72.1,-61.9,-2.]
    profile.params = SimpleNamespace(target_z_ned=-2., max_flight_duration_s=480.)
    profile.mission = SimpleNamespace(radius=110.)
    profile.unchanged = lambda: None
    profile.map = OperatorMap(dict(map_id='modular_low_poly_city',asset_path='/Game/CityMaps/ModularLowPolyCity',
        frame='world_ned',units='m',bounds_xy_m=[-12.4,163.6,-89.2,45.3],obstacles=[],coverage='partial'))
    class Backend:
        code = None
        calls = 0
        def launch(self, mission, directory, url):
            self.calls += 1
            return SimpleNamespace(pid=123,poll=lambda: self.code)
    backend = Backend()
    states = {'Drone1':dict(position_ned_m=[0.,0.,.7],velocity_ned_mps=[0.,0.,0.],landed_state=0)}
    manager = CityMissionManager(profile,tmp_path,lambda: copy.deepcopy(states),backend)
    body = dict(request_id='create1',map_id=profile.map.value['map_id'],map_revision=profile.map.revision,
        vehicle_names=['Drone1'],leader='Drone1',leader_goal_ned_m=profile.goal,
        formation=dict(shape='single',spacing_m=0.))
    return manager,backend,body


def result(**changes):
    value = dict(success=True,termination_reason='mission_complete',takeoff_completed=True,cleanup_verified=True,
        landing_confirmed=True,disarmed=True,api_control_released=True,final_airborne=False,final_phase='CONTROL_RELEASED')
    value.update(changes)
    return value


def test_city_create_launch_stop_idempotent(setup_city):
    manager,backend,body = setup_city
    checked = manager.validate(body)
    assert checked['actual_start']['Drone1']['landed_state'] == 0
    created = manager.create(body)
    assert manager.create(body) == created
    mid = created['mission']['mission_id']
    start = dict(request_id='start1',expected_revision=1)
    assert manager.start(mid,start) == manager.start(mid,start)
    assert backend.calls == 1
    stop = dict(request_id='stop1')
    assert manager.stop(mid,stop) == manager.stop(mid,stop)
    assert (manager.directory/mid/'stop.requested').exists()
    atomic_json(manager.directory/mid/'runner.result.json',summarize(result(success=False,termination_reason='coordinated_stop'),1))
    backend.code = 1
    manager.tick()
    done = manager.get(mid)
    assert done['state'] == 'STOPPED'
    assert done['vehicle_results']['Drone1']['api_control_released'] is True
    assert not done['manual_intervention_required']


def test_city_completed_and_restart_does_not_relaunch(setup_city):
    manager,backend,body = setup_city
    mid = manager.create(body)['mission']['mission_id']
    manager.start(mid,dict(request_id='start1',expected_revision=1))
    atomic_json(manager.directory/mid/'runner.result.json',summarize(result(),0))
    backend.code = 0
    manager.tick()
    restored = CityMissionManager(manager.profile,manager.directory,manager.probe,backend)
    assert restored.get(mid)['state'] == 'COMPLETED'
    assert backend.calls == 1


def test_city_cleanup_progress_and_interrupted_guard(setup_city):
    manager,backend,body = setup_city
    mid = manager.create(body)['mission']['mission_id']
    manager.start(mid,dict(request_id='start1',expected_revision=1))
    atomic_json(manager.directory/mid/'lifecycle.json',dict(phase='CLEANING_UP'))
    manager.tick()
    assert manager.get(mid)['state'] == 'LANDING'
    restored = CityMissionManager(manager.profile,manager.directory,manager.probe,backend)
    assert restored.get(mid)['state'] == 'INTERRUPTED'
    assert restored.get(mid)['manual_intervention_required']
    assert backend.calls == 1


def test_cancel_before_takeoff_requires_explicit_no_control_evidence():
    value = dict(termination_reason='coordinated_stop',cleanup_verified=True,control_never_acquired=True,
        landing_required=False,scene_preflight_passed=True,final_phase='INITIALIZED')
    assert summarize(value,1)['coordinated_stop_verified']
    assert not summarize(dict(value,scene_preflight_passed=False),1)['cleanup_verified']
    assert not summarize(dict(value,final_phase='ARM_REQUESTED'),1)['cleanup_verified']


@pytest.mark.parametrize('verified', [True,False])
def test_city_worker_reuses_scene_controller_and_preserves_pause_until_verified(tmp_path,monkeypatch,verified):
    directory=tmp_path/'job'
    directory.mkdir()
    spool=tmp_path/'spool'
    atomic_json(directory/'mission.json',dict(mission_id='job1',project='project',spool=str(spool),config_digests={}))
    calls=[]
    class Child:
        def wait(self,timeout):
            atomic_json(directory/'scene.result.json',result(disarmed=verified))
            return 0
        def poll(self): return 0
    def launch(command,**kwargs):
        calls.append(command)
        assert (spool/'flight.active').exists()
        assert kwargs['env']['UAV_MAPPING_SPOOL'] == str(spool)
        return Child()
    monkeypatch.setattr(city_mission_runner.subprocess,'Popen',launch)
    monkeypatch.setattr(city_mission_runner.threading,'Thread',lambda **kwargs: SimpleNamespace(start=lambda:None,join=lambda **kw:None))
    assert city_mission_runner.main(['--job-dir',str(directory)]) == 0
    assert len(calls) == 1 and calls[0][1].endswith('run_scene_trajectory.py')
    assert '--fly' in calls[0] and '--stop-file' in calls[0]
    report=json.loads((directory/'runner.result.json').read_text(encoding='utf-8'))
    assert report['cleanup_verified'] == verified
    assert (spool/'flight.active').exists() != verified


def test_city_worker_prelaunch_stop_never_starts_controller(tmp_path,monkeypatch):
    atomic_json(tmp_path/'mission.json',dict(mission_id='job1',project='project',spool=str(tmp_path/'spool'),config_digests={}))
    (tmp_path/'stop.requested').touch()
    from unittest.mock import Mock
    launch=Mock()
    monkeypatch.setattr(city_mission_runner.subprocess,'Popen',launch)
    assert city_mission_runner.main(['--job-dir',str(tmp_path)]) == 0
    launch.assert_not_called()
    report=json.loads((tmp_path/'runner.result.json').read_text(encoding='utf-8'))
    assert report['coordinated_stop_verified'] and report['vehicle_results']['Drone1']['control_never_acquired']


@pytest.mark.parametrize('change', [dict(disarmed=False),dict(api_control_released=False),dict(landing_confirmed=False),
    dict(cleanup_verified=False),dict(final_phase='MANUAL_INTERVENTION_REQUIRED'),dict(final_airborne=True)])
def test_city_missing_cleanup_blocks_restart_and_readonly_recovery(setup_city,change):
    manager,backend,body = setup_city
    mid = manager.create(body)['mission']['mission_id']
    manager.start(mid,dict(request_id='start1',expected_revision=1))
    report = summarize(result(**change),0)
    assert not report['cleanup_verified']
    atomic_json(manager.directory/mid/'runner.result.json',report)
    backend.code = 0
    manager.tick()
    assert manager.get(mid)['manual_intervention_required']
    with pytest.raises(OperatorError,match='Ground/API-off'):
        manager.verify_recovery(dict(request_id='recovery1'))
    another = manager.create(dict(body,request_id='create2'))['mission']['mission_id']
    with pytest.raises(OperatorError,match='Previous flight cleanup'):
        manager.start(another,dict(request_id='start2',expected_revision=1))


@pytest.mark.parametrize('change,code',[
    (dict(leader_goal_ned_m=[20.,20.,-2.]),'fixed_city_goal'),
    (dict(leader_goal_ned_m=[72.1,-61.9,-3.]),'fixed_city_goal'),
    (dict(vehicle_names=['Drone1','Drone2']),'fleet_mismatch'),
    (dict(map_revision='old'),'map_revision_conflict'),
    (dict(formation=dict(shape='vee',spacing_m=3.)),'unsupported_formation')])
def test_city_rejects_unexecuted_frontend_options(setup_city,change,code):
    manager,_,body = setup_city
    with pytest.raises(OperatorError) as error:
        manager.validate(dict(body,**change))
    assert error.value.code == code


def test_measured_city_map_axes_units_indices_and_ground_filter():
    mission = SimpleNamespace(value=dict(map_asset='/Game/CityMaps/ModularLowPolyCity',asset_sha256='sha',
        bounds_xy_m=[-10,100,-100,100],spawn_origin_ue_cm=[1340,9020,100]))
    meshes = [SimpleNamespace(name='building', vertices=[100,200,100,200,200,300,100,300,300,99999,99999,99999],indices=[0,1,2]),
        SimpleNamespace(name='ground',vertices=[0,0,-70,100,0,-70,0,100,-70],indices=[0,1,2])]
    m = measured_map(mission,meshes,-2.)
    assert m.value['obstacles'] == [dict(id='building',shape='aabb',min_ned_m=[1.,2.,-3.],max_ned_m=[2.,3.,-1.])]
    assert measured_map(mission,list(reversed(meshes)),-2.).revision == m.revision
    assert m.public()['collision_certified'] is False


@pytest.mark.parametrize('elapsed,expected',[(.1,None),(.61,'city_state_expired')])
def test_city_preflight_final_state_keeps_point_six_budget(setup_city,monkeypatch,elapsed,expected):
    manager,_,_=setup_city
    profile=manager.profile
    profile.mission=SimpleNamespace(verify=lambda raw:None)
    zero=SimpleNamespace(x_val=0.,y_val=0.,z_val=0.)
    raw=SimpleNamespace(simGetMeshPositionVertexBuffers=lambda:[],
        getMultirotorState=lambda **kw:SimpleNamespace(landed_state=0,kinematics_estimated=SimpleNamespace(position=zero,linear_velocity=zero)),
        isApiControlEnabled=lambda **kw:False)
    from adapters import airsim_client
    monkeypatch.setattr(airsim_client,'AirSimClientAdapter',lambda **kw:SimpleNamespace(connect=lambda:None,get_raw_client=lambda:raw,close=lambda:None))
    monkeypatch.setattr(city_operator,'measured_map',lambda *args:profile.map)
    stamps=iter([0.,elapsed])
    monkeypatch.setattr(city_operator.time,'monotonic',lambda:next(stamps))
    if expected:
        with pytest.raises(OperatorError) as error:
            CityPreflight(profile)()
        assert error.value.code == expected
    else:
        assert CityPreflight(profile)()['Drone1']['landed_state'] == 0


def test_city_http_contract_auth_origin_and_no_auto_launch(setup_city):
    manager,backend,body = setup_city
    server = OperatorHTTPServer(('127.0.0.1',0),manager,'x'*40,['http://127.0.0.1:8000'])
    threading.Thread(target=server.serve_forever,daemon=True).start()
    def request(method,path,payload=None,auth=True,origin=None):
        conn = http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=5)
        headers = {'Content-Type':'application/json'}
        if auth: headers['Authorization'] = 'Bearer '+'x'*40
        if origin: headers['Origin'] = origin
        conn.request(method,'/api/v1'+path,json.dumps(payload) if payload is not None else None,headers)
        response = conn.getresponse()
        code, value = response.status,json.loads(response.read())
        conn.close()
        return code,value
    try:
        assert request('GET','/capabilities',auth=False)[0] == 401
        assert request('GET','/capabilities',origin='https://evil.example')[0] == 403
        code,caps = request('GET','/capabilities')
        assert code == 200 and caps['mission_mode'] == 'city_single'
        assert caps['supports']['initial_formation'] is False
        assert request('GET','/maps/current')[1]['map_revision'] == manager.profile.map.revision
        assert request('POST','/missions/validate',body)[0] == 200
        assert request('POST','/missions',body)[0] == 201
        assert backend.calls == 0
    finally:
        server.shutdown()
        server.server_close()

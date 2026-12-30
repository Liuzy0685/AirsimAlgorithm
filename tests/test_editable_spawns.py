import copy
import http.client
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest

from common.constants import OPERATOR_FORMATION_SHAPES

from coordination.editable_spawns import (EditableSpawnProfile,EditableSpawnManager,ROOT,
    validate_positions,inspect_spawn_geometry)
from coordination.operator_common import OperatorError,atomic_json
from coordination.operator_http import OperatorHTTPServer


class Simulator:
    def __init__(self):self.calls=0;self.error=None
    def apply(self,profile,directory,manager):
        self.calls+=1
        if self.error:raise self.error
        return directory/'Blocks.log'


class Probe:
    fail=None;geometry='geometry1'
    def __init__(self,profile):self.p=profile;self.geometry_revision=self.geometry
    def __call__(self):
        if self.fail:raise OperatorError(self.fail,'physical verification rejected',409)
        return {n:dict(position_ned_m=[self.p.settings['Vehicles'][n]['X'],self.p.settings['Vehicles'][n]['Y'],.7],
            velocity_ned_mps=[0.,0.,0.],yaw_rad=0.,landed_state=0) for n in self.p.names}


@pytest.fixture
def setup(tmp_path):
    Probe.fail=None;Probe.geometry='geometry1'
    p=EditableSpawnProfile(ROOT/'configs/acceptance/settings_5.json',ROOT/'configs/acceptance/swarm_5_navigation.yaml',
        ROOT/'configs/acceptance/formation_5.yaml',blocks_project=tmp_path/'Blocks.uproject',allow_flight=True)
    simulator=Simulator();manager=EditableSpawnManager(p,tmp_path/'runtime',simulator,probe_factory=Probe)
    body=dict(request_id='create_spawn',map_id=p.map.value['map_id'],map_revision=p.map.revision,
        vehicle_starts=manager.spawn_current()['default_vehicle_starts'])
    return manager,simulator,body


def applied(setup):
    m,s,body=setup
    created=m.spawn_create(body)['spawn_configuration'];sid=created['spawn_configuration_id']
    m.spawn_apply(sid,dict(request_id='apply1',expected_revision=1));m.worker.join(5)
    item=m.spawn_get(sid)
    assert item['state']=='VERIFIED',item
    return item


def mission_body(m,item,rid='mission1'):
    return dict(request_id=rid,map_id=m.profile.map.value['map_id'],map_revision=m.profile.map.revision,
        vehicle_names=list(m.profile.names),leader='Drone1',leader_goal_ned_m=[12.5,-6.,-2.],
        formation=dict(shape='vee',spacing_m=3.),spawn_configuration_id=item['spawn_configuration_id'],spawn_revision=item['revision'])


def test_default_five_starts_are_candidates_until_real_apply(setup):
    m,s,body=setup
    checked=m.spawn_validate(body)
    assert checked['valid'] and not checked['runtime_verified'] and not checked['flight_authorized']
    assert not m.profile.capabilities()['spawn_verified'] and s.calls==0
    with pytest.raises(OperatorError) as error:m.validate(mission_body(m,dict(spawn_configuration_id='none',revision=1)))
    assert error.value.code=='spawn_not_verified'


def test_recovery_before_spawn_application_reports_state_without_probing(setup):
    m, simulator, _ = setup
    with pytest.raises(OperatorError) as error:
        m.verify_recovery({'request_id': 'recovery_without_applied_spawn'})
    assert error.value.code == 'spawn_not_applied'
    assert error.value.status == 409
    assert simulator.calls == 0
    assert not m.data['receipts']
    assert not m.data['spawn_configurations']


@pytest.mark.parametrize('kind,code',[
    ('bounds','start_outside_spawn_region'),('separation','initial_separation'),('height','unsupported_spawn_pose'),
    ('yaw','unsupported_spawn_pose'),('nan','invalid_number'),('bool','invalid_number'),('missing','unsupported_fleet'),
    ('map','map_revision_mismatch')])
def test_rejects_bad_starts_without_generating_settings(setup,kind,code):
    m,s,body=setup;body=copy.deepcopy(body)
    if kind=='bounds':body['vehicle_starts']['Drone3']['position_ned_m'][0]=22.
    if kind=='separation':body['vehicle_starts']['Drone3']=body['vehicle_starts']['Drone2']
    if kind=='height':body['vehicle_starts']['Drone3']['position_ned_m'][2]=-2.
    if kind=='yaw':body['vehicle_starts']['Drone3']['yaw_deg']=90.
    if kind=='nan':body['vehicle_starts']['Drone3']['position_ned_m'][0]=float('nan')
    if kind=='bool':body['vehicle_starts']['Drone3']['position_ned_m'][0]=True
    if kind=='missing':body['vehicle_starts'].pop('Drone5')
    if kind=='map':body['map_revision']='old'
    with pytest.raises(OperatorError) as error:m.spawn_validate(body)
    assert error.value.code==code
    assert not m.data['spawn_configurations'] and s.calls==0


def test_create_apply_and_task_binding_are_idempotent_and_keep_public_settings(setup):
    m,s,body=setup;original=m.template.settings_path.read_bytes()
    created=m.spawn_create(body)
    assert m.spawn_create(body)==created
    sid=created['spawn_configuration']['spawn_configuration_id']
    action=dict(request_id='apply1',expected_revision=1)
    response=m.spawn_apply(sid,action);m.worker.join(5)
    assert m.spawn_apply(sid,action)==response and s.calls==1
    item=m.spawn_get(sid)
    assert m.profile.verified and item['runtime_verified'] and item['state']=='VERIFIED'
    assert not item['takeoff_verified']
    assert m.template.settings_path.read_bytes()==original
    result=m.create(mission_body(m,item))
    assert result['mission']['state']=='READY'
    assert result['mission']['config']['spawn_revision']==item['revision']
    with pytest.raises(OperatorError) as error:m.validate(dict(mission_body(m,item),spawn_revision=1))
    assert error.value.code=='spawn_revision_conflict'



def test_editable_profile_publishes_operator_shapes_and_rejects_unpublished_ones(setup):
    m,s,body=setup
    assert m.profile.capabilities()['shapes']==list(OPERATOR_FORMATION_SHAPES)
    item=applied(setup)
    assert m.profile.capabilities()['shapes']==list(OPERATOR_FORMATION_SHAPES)
    for shape in ('diamond','ring'):
        with pytest.raises(OperatorError) as error:
            m.validate(dict(mission_body(m,item,'shape-'+shape),
                            formation=dict(shape=shape,spacing_m=3.)))
        assert error.value.code=='invalid_formation'
    for shape in OPERATOR_FORMATION_SHAPES:
        checked=m.validate(dict(mission_body(m,item,'allowed-'+shape),
                                formation=dict(shape=shape,spacing_m=3.)))
        assert checked['config']['formation']['shape']==shape


def test_editable_profile_capabilities_follow_shared_publication(setup, monkeypatch):
    from common import constants
    m,_,_=setup
    monkeypatch.setattr(constants,'OPERATOR_FORMATION_SHAPES',
                        (*constants.OPERATOR_FORMATION_SHAPES,'diamond'))
    assert m.profile.capabilities()['shapes']==['line','column','vee','diamond']


def test_modified_bundle_is_rejected_before_apply_and_before_start(setup):
    m,s,body=setup
    item=m.spawn_create(body)['spawn_configuration'];path=Path(item['bundle']['settings_json']);path.write_text('{}',encoding='utf-8')
    with pytest.raises(OperatorError) as error:m.spawn_apply(item['spawn_configuration_id'],dict(request_id='a',expected_revision=1))
    assert error.value.code=='spawn_bundle_changed' and s.calls==0


def test_unmanaged_simulator_reports_restart_required_and_no_task_can_start(setup):
    m,s,body=setup;s.error=OperatorError('unmanaged_simulator','manual restart needed',409)
    item=m.spawn_create(body)['spawn_configuration'];sid=item['spawn_configuration_id']
    m.spawn_apply(sid,dict(request_id='a',expected_revision=1));m.worker.join(5)
    assert m.spawn_get(sid)['state']=='AWAITING_RESTART'
    assert m.operation('a')['state']=='REQUIRES_ACTION'
    assert not m.profile.verified and m.data['active_spawn_configuration_id'] is None
    s.error=None
    m.spawn_verify(sid,dict(request_id='verify',expected_revision=m.spawn_get(sid)['revision']));m.worker.join(5)
    assert m.spawn_get(sid)['state']=='VERIFIED' and s.calls==1


def test_cleanup_guard_blocks_all_spawn_edits(setup):
    m,s,body=setup;item=applied(setup)
    mid=m.create(mission_body(m,item))['mission']['mission_id']
    m.data['missions'][mid].update(state='FAILED',manual_intervention_required=True)
    with pytest.raises(OperatorError) as error:m.spawn_create(dict(body,request_id='new'))
    assert error.value.code=='spawn_edit_blocked'


def test_restart_never_replays_apply_or_treats_old_verification_as_current(setup):
    m,s,body=setup;item=applied(setup)
    restored=EditableSpawnManager(m.template,m.directory,s,probe_factory=Probe)
    assert not restored.profile.verified
    assert restored.spawn_current()['active']['state']=='NEEDS_RECHECK'
    assert not restored.spawn_current()['active']['runtime_verified'] and s.calls==1


def test_start_rechecks_geometry_and_finishes_with_spawn_operations_present(setup):
    m,s,body=setup;item=applied(setup)
    mid=m.create(mission_body(m,item))['mission']['mission_id']
    class Backend:
        calls=0;code=None
        def launch(self,*args):self.calls+=1;return NS(pid=123,poll=lambda:self.code)
    backend=Backend();m.backend=backend
    Probe.geometry='changed'
    m.start(mid,dict(request_id='start1',expected_revision=1))
    assert m.get(mid)['state']=='FAILED' and backend.calls==0
    Probe.geometry='geometry1'
    # A mismatch invalidates the old evidence even if geometry later returns to its prior value.
    m.spawn_verify(item['spawn_configuration_id'],dict(request_id='explicit-recheck-after-start-rejection',expected_revision=item['revision']))
    m.worker.join(5)
    item=m.spawn_get(item['spawn_configuration_id'])
    assert item['state']=='VERIFIED'
    mid=m.create(mission_body(m,item,'mission2'))['mission']['mission_id']
    m.start(mid,dict(request_id='start2',expected_revision=1));assert backend.calls==1
    with pytest.raises(OperatorError):m.spawn_create(dict(body,request_id='during_flight'))
    atomic_json(m.directory/mid/'runner.result.json',dict(vehicle_results={},cleanup_verified=True,mission_completed=True,reason='complete'))
    backend.code=0;m.tick()
    assert m.get(mid)['state']=='COMPLETED'


def geometry(p):
    refs=[*p.map.value['obstacles'],*[dict(id=r['id'],**r['ground_bounds_ned_m'])
        for r in p.map.value['reference_objects'] if 'ground_bounds_ned_m' in r]]
    origin=np.asarray(p.map.value['unreal_origin_cm'])
    meshes=[]
    for ref in refs:
        a,b=ref['min_ned_m'],ref['max_ned_m']
        verts=np.array([[a[0],a[1],a[2]],[b[0],b[1],b[2]],[a[0],b[1],a[2]]])*np.array([100,100,-100])+origin
        meshes.append(NS(name=ref['id'],vertices=verts.ravel().tolist(),indices=[0,1,2]))
    return meshes


def test_full_mesh_blocks_unknown_obstacle_and_validates_origin(setup):
    m,_,_=setup;p=m.profile;meshes=geometry(p)
    assert inspect_spawn_geometry(p,meshes)
    extra=NS(name='unlisted_pole',vertices=[-10,-610,0,110,-490,300,-10,-490,300],indices=[0,1,2])
    with pytest.raises(OperatorError) as error:inspect_spawn_geometry(p,[*meshes,extra])
    assert error.value.code=='runtime_takeoff_obstructed'
    with pytest.raises(OperatorError):inspect_spawn_geometry(p,meshes[:-1])


def test_floor_geometry_cannot_be_ignored_by_name(setup):
    m,_,_=setup;p=m.profile;meshes=geometry(p)
    floor=next(x for x in meshes if x.name=='Ground')
    floor.vertices[2]+=100.
    with pytest.raises(OperatorError) as exc:inspect_spawn_geometry(p,meshes)
    assert exc.value.code=='spawn_ground_geometry_changed'


@pytest.mark.parametrize('camera',[False,True])
def test_only_validated_own_body_or_registered_camera_is_excluded(setup,camera):
    m,_,_=setup;p=m.profile;meshes=geometry(p)
    name='BP_PIPCamera_C_17' if camera else 'Drone1'
    body=NS(name=name,vertices=[0,-650,-10,100,-550,-10,0,-550,-50],indices=[0,1,2],position=NS(x_val=50,y_val=-600,z_val=0))
    poses={'Drone1':[[.5,-6,0]]} if camera else None
    assert inspect_spawn_geometry(p,[*meshes,body],camera_poses=poses)
    if camera:
        with pytest.raises(OperatorError):inspect_spawn_geometry(p,[*meshes,body])
    p.settings['Vehicles']['Drone2']['Y']=-5.
    with pytest.raises(OperatorError) as exc:inspect_spawn_geometry(p,[*meshes,body],camera_poses=poses)
    assert exc.value.code=='runtime_takeoff_obstructed'


def test_verified_bundle_tamper_and_new_spawn_invalidate_old_tasks(setup):
    m,_,body=setup;item=applied(setup);old=mission_body(m,item)
    new=m.spawn_create(dict(body,request_id='second'))['spawn_configuration']
    m.spawn_apply(new['spawn_configuration_id'],dict(request_id='second_apply',expected_revision=1));m.worker.join(5)
    with pytest.raises(OperatorError) as exc:m.validate(old)
    assert exc.value.code=='spawn_revision_conflict'
    active=m.spawn_get(new['spawn_configuration_id'])
    Path(active['bundle']['settings_json']).write_text('{}',encoding='utf-8')
    with pytest.raises(OperatorError):m.validate(mission_body(m,active))


def test_geometry_fingerprint_is_independent_of_duplicate_mesh_return_order(setup):
    m,_,_=setup;p=m.profile;meshes=geometry(p)
    a=NS(name='distant_parts',vertices=[4000,1200,-400,4100,1200,-400,4000,1300,-500],indices=[0,1,2])
    b=NS(name='distant_parts',vertices=[4000,1200,-400,4200,1200,-400,4000,1300,-500],indices=[0,1,2])
    assert inspect_spawn_geometry(p,[*meshes,a,b])==inspect_spawn_geometry(p,[b,a,*meshes])


def test_geometry_mismatch_invalidates_verified_starts_until_explicit_recheck(setup):
    m, simulator, _ = setup
    item=applied(setup)
    Probe.geometry='changed-real-geometry'
    with pytest.raises(OperatorError) as error:
        m.create(mission_body(m,item))
    assert error.value.code=='spawn_geometry_changed'
    assert m.profile.verified is False
    current=m.spawn_current()['active']
    assert current['state']=='NEEDS_RECHECK'
    assert current['runtime_verified'] is False
    assert current['observed_geometry_revision']=='changed-real-geometry'
    assert not m.data['missions']
    calls=simulator.calls
    m.spawn_verify(current['spawn_configuration_id'],dict(request_id='explicit-geometry-recheck',expected_revision=current['revision']))
    m.worker.join(5)
    checked=m.spawn_current()['active']
    assert m.profile.verified and checked['state']=='VERIFIED'
    assert checked['geometry_revision']=='changed-real-geometry'
    assert simulator.calls==calls
    assert not m.data['missions']


def test_geometry_snapshot_is_diagnostic_and_does_not_change_fingerprint(setup):
    m,_,_=setup
    rows=[]
    expected=inspect_spawn_geometry(m.profile,geometry(m.profile))
    actual=inspect_spawn_geometry(m.profile,geometry(m.profile),snapshot=rows)
    assert actual==expected and rows
    assert all(set(row)=={'name','min_ned_m','max_ned_m'} for row in rows)


def test_spectator_camera_motion_does_not_change_static_geometry_fingerprint(setup):
    m,_,_=setup;p=m.profile;meshes=geometry(p)
    camera=NS(name='ExternalCamera',vertices=[-400,0,150,-300,0,150,-400,100,100],indices=[0,1,2])
    before=inspect_spawn_geometry(p,[*meshes,camera])
    camera.vertices=[-400,0,160,-300,0,160,-400,100,110]
    assert inspect_spawn_geometry(p,[*meshes,camera])==before
    camera.name='unregistered_obstacle'
    assert inspect_spawn_geometry(p,[*meshes,camera])!=before


def test_spectator_camera_still_blocks_a_takeoff_column(setup):
    m,_,_=setup;p=m.profile
    camera=NS(name='ExternalCamera',vertices=[0,-650,-10,100,-550,-10,0,-550,-50],indices=[0,1,2])
    with pytest.raises(OperatorError) as error:
        inspect_spawn_geometry(p,[*geometry(p),camera])
    assert error.value.code=='runtime_takeoff_obstructed'


def test_http_spawn_contract_requires_auth_and_never_autoflies(setup):
    m,s,body=setup;server=OperatorHTTPServer(('127.0.0.1',0),m,'x'*40,['http://127.0.0.1:8000'])
    threading.Thread(target=server.serve_forever,daemon=True).start()
    def request(method,path,payload=None,auth=True):
        conn=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=5)
        headers={'Content-Type':'application/json'}
        if auth:headers['Authorization']='Bearer '+'x'*40
        conn.request(method,'/api/v1'+path,json.dumps(payload) if payload else None,headers)
        response=conn.getresponse();status=response.status;data=json.loads(response.read());conn.close();return status,data
    try:
        assert request('GET','/spawn-configurations/current',auth=False)[0]==401
        assert request('GET','/capabilities')[1]['supports']['spawn_edit']
        assert request('GET','/maps/current')[1]['spawn_rules']['regions']
        assert request('POST','/spawn-configurations/validate',body)[1]['runtime_verified'] is False
        status,data=request('POST','/spawn-configurations',body);assert status==201
        sid=data['spawn_configuration']['spawn_configuration_id']
        assert request('GET','/spawn-configurations/'+sid)[1]['state']=='CANDIDATE'
        assert s.calls==0 and not m.processes
    finally:server.shutdown();server.server_close()


class BlockingProbe(Probe):
    def __call__(self):
        # Signal that the reader actually entered the call before hanging.
        self.p.settings_path.with_suffix('.entered').touch()
        threading.Event().wait()


def test_http_stalled_preflight_fails_and_releases_pending(setup, monkeypatch):
    import multiprocessing
    import time
    from coordination import editable_spawns

    m, simulator, body = setup
    m.probe_factory = BlockingProbe
    monkeypatch.setattr(editable_spawns, 'SPAWN_PREFLIGHT_TIMEOUT_S', 3.)
    item = m.spawn_create(body)['spawn_configuration']
    sid = item['spawn_configuration_id']
    marker = Path(item['bundle']['settings_json']).with_suffix('.entered')
    before = {p.pid for p in multiprocessing.active_children()}
    server = OperatorHTTPServer(('127.0.0.1', 0), m, 'x'*40, ['http://127.0.0.1:8000'])
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def request(path, data=None):
        conn = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=2)
        try:
            conn.request('POST' if data else 'GET', '/api/v1/'+path, json.dumps(data) if data else None,
                         {'Authorization': 'Bearer '+'x'*40, 'Content-Type': 'application/json'})
            response = conn.getresponse()
            assert response.status == (202 if data else 200)
            return json.loads(response.read())
        finally:
            conn.close()

    try:
        path = 'spawn-configurations/'+sid
        started = time.monotonic()
        request(path+'/apply', dict(request_id='stuck', expected_revision=1))
        assert request(path)['state'] == 'APPLYING'
        assert request('operations/stuck')['state'] == 'RUNNING'
        m.worker.join(6)
        assert marker.is_file() and not m.worker.is_alive()
        assert time.monotonic()-started < 6
        operation, item = request('operations/stuck'), request(path)
        assert operation['state'] == item['state'] == 'FAILED'
        assert operation['error'] == item['error'] == 'spawn_preflight_timeout'
        assert 'during probe' in operation['reason']
        assert not item['runtime_verified'] and not m.profile.verified
        current = request('spawn-configurations/current')
        assert current['pending_spawn_configuration_id'] is None and current['active'] is None
        assert not m.data['missions'] and simulator.calls == 1
        assert {p.pid for p in multiprocessing.active_children()} <= before
        m.probe_factory = Probe
        request(path+'/verify', dict(request_id='retry', expected_revision=item['revision']))
        m.worker.join(5)
        assert request(path)['state'] == 'VERIFIED'
        assert request('operations/stuck') == operation
    finally:
        server.shutdown()
        server.server_close()


class FailedReader(Probe):
    def __call__(self):
        raise TimeoutError('Request timed out')


def test_rpc_error_has_phase_and_never_verifies(setup):
    m, _, body = setup
    m.probe_factory = FailedReader
    sid = m.spawn_create(body)['spawn_configuration']['spawn_configuration_id']
    m.spawn_apply(sid, dict(request_id='rpc_timeout', expected_revision=1))
    m.worker.join(5)
    op = m.operation('rpc_timeout')
    assert op['state'] == 'FAILED' and op['error'] == 'spawn_probe_failed'
    assert 'probe: TimeoutError: Request timed out' in op['reason']
    assert not m.spawn_get(sid)['runtime_verified']
    assert m.spawn_current()['pending_spawn_configuration_id'] is None

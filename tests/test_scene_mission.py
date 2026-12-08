import copy,hashlib,json
from dataclasses import replace
from types import SimpleNamespace as NS
import pytest
from control.scene_mission import SceneMission
from control.ground_contact import is_stationary_ground_contact
from models.collision_state import CollisionState
from models.vehicle_state import VehicleState
from flight_modes.automatic_mode import AutomaticModeParams

@pytest.fixture
def scene(tmp_path):
    project=tmp_path/'City';project.mkdir();(project/'Blocks.uproject').write_text('{}')
    asset=project/'Content/CityMaps/ModularLowPolyCity.umap';asset.parent.mkdir(parents=True);asset.write_bytes(b'verified test map')
    settings={'Vehicles':{'Drone1':{'DefaultVehicleState':'Disarmed'}}}
    settings_path=tmp_path/'settings.json';settings_path.write_text(json.dumps(settings))
    value=dict(version=1,map_asset='/Game/CityMaps/ModularLowPolyCity',asset_relative_path='Content/CityMaps/ModularLowPolyCity.umap',asset_sha256=hashlib.sha256(asset.read_bytes()).hexdigest(),
        spawn_origin_ue_cm=[0,0,100],markers_ue_cm={'PlayerStart':[0,0,100],'MissionEnd':[9000,0,0]},
        geofence_radius_m=110,bounds_xy_m=[-10,120,-30,30],ground_candidates=[dict(name='Object_30',center_cm=[500,0,2],extent_cm=[10000,10000,2])])
    path=tmp_path/'mission.json';path.write_text(json.dumps(value))
    return NS(project=project/'Blocks.uproject',asset=asset,settings=settings,settings_path=settings_path,value=value,path=path)

def load(s,value=None):
    if value is not None:s.path.write_text(json.dumps(value))
    return SceneMission.load(s.path,s.project,s.settings_path)

def client(scene):
    zero=NS(x_val=0.,y_val=0.,z_val=0.)
    pose=lambda x,y,z:NS(position=NS(x_val=x,y_val=y,z_val=z))
    state=NS(timestamp=100,landed_state=0,kinematics_estimated=NS(linear_velocity=zero))
    c=NS(object_name='Object_30',time_stamp=10,normal=NS(x_val=0.,y_val=0.,z_val=-1.),penetration_depth=0.)
    mesh=NS(name='object_30',vertices=[-9500,-10000,-100,10500,-10000,-100,10500,10000,-96,-9500,10000,-96],indices=[0,1,2,0,2,3])
    def read(**kwargs):state.timestamp+=1;return state
    return NS(listVehicles=lambda:['Drone1'],getSettingsString=lambda:json.dumps(scene.settings),simIsPause=lambda:False,
        simGetObjectPose=lambda n:pose(90,0,1) if n=='MissionEnd' else pose(0,0,0),simGetMeshPositionVertexBuffers=lambda:[mesh],
        getMultirotorState=read,simGetCollisionInfo=lambda **k:c,isApiControlEnabled=lambda **k:False,state=state,collision=c,mesh=mesh)

def fake_time(monkeypatch):
    import control.scene_mission as module
    clock=[1.];monkeypatch.setattr(module.time,'monotonic',lambda:clock[0]);monkeypatch.setattr(module.time,'sleep',lambda t:clock.__setitem__(0,clock[0]+t))

def test_map_bound_long_mission_passes_readonly_admission(scene,monkeypatch):
    fake_time(monkeypatch);checked=load(scene).verify(client(scene))
    assert checked['goal_xy']==[90,0] and checked['ground_names']==frozenset({'Object_30'})
    assert len(checked['observations'])>=5


def test_city_runtime_external_camera_must_match_shared_settings(scene):
    mission=load(scene)
    c=client(scene)
    c.getSettingsString=lambda:json.dumps(dict(scene.settings,ExternalCameras={'Drone1Third':{'X':-4}}))
    with pytest.raises(ValueError,match='scene_runtime_camera_settings_mismatch'):
        mission.verify(c)

@pytest.mark.parametrize('mutate',[lambda v:v.update(geofence_radius_m=126),lambda v:v.update(geofence_radius_m=float('nan')),
    lambda v:v['ground_candidates'][0].update(name='Object_*'),lambda v:v['ground_candidates'][0].update(center_cm=[0,0,500]),
    lambda v:v['ground_candidates'][0].update(extent_cm=[100,100,50]),lambda v:v.update(asset_relative_path='../outside.umap')])
def test_unbounded_or_unverified_profile_rejected(scene,mutate):
    v=copy.deepcopy(scene.value);mutate(v)
    with pytest.raises(ValueError):load(scene,v)

def test_changed_saved_map_rejected(scene):
    scene.asset.write_bytes(b'changed')
    with pytest.raises(ValueError,match='scene_asset_changed'):load(scene)

def test_multiple_or_armed_startup_configuration_rejected(scene):
    scene.settings['Vehicles']['Drone1']['DefaultVehicleState']='Armed';scene.settings_path.write_text(json.dumps(scene.settings))
    with pytest.raises(ValueError,match='Disarmed'):load(scene)

@pytest.mark.parametrize('kind',['extra_vehicle','wrong_marker','wrong_spawn','mesh_changed','wall_normal','depth','moving','frozen','api_owned','airborne'])
def test_runtime_mismatch_and_unsafe_ground_never_admitted(scene,monkeypatch,kind):
    fake_time(monkeypatch);c=client(scene)
    if kind=='extra_vehicle':c.listVehicles=lambda:['Drone1','Drone2']
    if kind in ('wrong_marker','wrong_spawn'):
        original=c.simGetObjectPose
        c.simGetObjectPose=lambda n:NS(position=NS(x_val=20,y_val=0,z_val=0)) if n==('Drone1' if kind=='wrong_spawn' else 'PlayerStart') else original(n)
    if kind=='mesh_changed':c.mesh.vertices[2]=500
    if kind=='wall_normal':c.collision.normal=NS(x_val=1,y_val=0,z_val=0)
    if kind=='depth':c.collision.penetration_depth=.03
    if kind=='moving':c.state.kinematics_estimated.linear_velocity=NS(x_val=.1,y_val=0,z_val=0)
    if kind=='frozen':c.getMultirotorState=lambda **k:c.state
    if kind=='api_owned':c.isApiControlEnabled=lambda **k:True
    if kind=='airborne':c.state.landed_state=1
    with pytest.raises(ValueError):load(scene).verify(c)

def test_scoped_ground_does_not_change_global_allowlist():
    c=CollisionState(object_name='Object_30',raw_timestamp=1,normal_ned=[0,0,-1]);s=VehicleState(landed_state=0)
    assert not is_stationary_ground_contact(c,s)
    assert is_stationary_ground_contact(c,s,allowed_names=frozenset({'Object_30'}))
    assert not is_stationary_ground_contact(replace(c,penetration_depth=.03),s,allowed_names={'Object_30'})
    assert not is_stationary_ground_contact(replace(c,normal_ned=[1,0,0]),s,allowed_names={'Object_30'})
    assert not is_stationary_ground_contact(c,replace(s,landed_state=1),allowed_names={'Object_30'})

def test_original_flight_geofence_cap_unchanged(tmp_path):
    from pathlib import Path
    path=tmp_path/'flight.yaml';text=(Path(__file__).resolve().parents[1]/'configs/trajectory_flight.yaml').read_text(encoding='utf-8');path.write_text(text.replace('geofence_radius_m: 50.0','geofence_radius_m: 110.0'),encoding='utf-8')
    with pytest.raises(ValueError):AutomaticModeParams.from_yaml(path)
    assert AutomaticModeParams.from_yaml(path,geofence_limit_m=110).geofence_radius_m==110
    with pytest.raises(ValueError):AutomaticModeParams.from_yaml(path,geofence_limit_m=1000)

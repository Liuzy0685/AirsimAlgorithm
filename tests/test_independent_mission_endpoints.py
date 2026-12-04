import asyncio,copy,hashlib,json,socket
from pathlib import Path
from types import SimpleNamespace as NS
import pytest,yaml
from coordination.operator_common import OperatorError
from coordination.operator_runtime import OperatorProfile
from scripts.check_mission_endpoints import check

ROOT=Path(__file__).resolve().parents[1]
SETTINGS='configs/acceptance/settings_5.json'
FORMATION='configs/acceptance/formation_5.yaml'
MAP='configs/operator/flying_example.json'

def independent(tmp_path,changes=None):
    value=yaml.safe_load((ROOT/'configs/acceptance/swarm_5_navigation.yaml').read_text(encoding='utf-8'))
    settings=json.loads((ROOT/SETTINGS).read_text(encoding='utf-8'))
    value['navigation']['independent_goals']=True
    value['navigation']['adaptive_slots']=False
    for m in value['drones']:
        n=m['vehicle_name'];spawn=settings['Vehicles'][n]
        y={'Drone1':-3.,'Drone2':-6.}.get(n,spawn['Y'])
        m.update(goal_x=0.,goal_y=y-spawn['Y'],target_z=-2.)
    if changes:changes(value)
    path=tmp_path/'independent.yaml';path.write_text(yaml.safe_dump(value),encoding='utf-8')
    return path

def test_independent_crossing_uses_common_offsets_without_rpc_or_shared_config_edits(tmp_path,monkeypatch):
    paths=[ROOT/SETTINGS,ROOT/FORMATION,ROOT/'configs/acceptance/swarm_5_navigation.yaml']
    before={p:p.read_bytes() for p in paths}
    cfg=independent(tmp_path)
    monkeypatch.setattr(socket,'create_connection',lambda *a,**kw:pytest.fail('Offline endpoint checks cannot use RPC'))
    report=check(SETTINGS,cfg,FORMATION,MAP)
    assert report['valid'] and report['mission_mode']=='independent_goals'
    assert report['terminal_targets']['Drone1']==[.5,-3.,-2.]
    assert report['terminal_targets']['Drone2']==[.5,-6.,-2.]
    assert report['terminal_targets']['Drone5']==[.5,-12.,-2.]
    assert report['flight_authorized'] is False and report['runtime_map_verified'] is False
    assert all(p.read_bytes()==data for p,data in before.items())

@pytest.mark.parametrize('case,reason',[
    ('known_cube','goal_near_known_obstacle'),('bounds','goal_out_of_bounds'),
    ('overlap','terminal_separation'),('too_close','terminal_separation'),
    ('geofence','goal_outside_geofence')])
def test_independent_bad_endpoints_are_rejected(tmp_path,case,reason):
    def change(v):
        m=v['drones'][0]
        if case=='known_cube':m.update(goal_x=30.,goal_y=0.)
        elif case=='bounds':m.update(goal_x=50.)
        elif case=='overlap':m.update(goal_y=0.)
        elif case=='too_close':m.update(goal_y=.5)
        else:
            flight=yaml.safe_load((ROOT/'configs/acceptance/flight_5_navigation.yaml').read_text(encoding='utf-8'))
            flight['minimal_flight']['geofence_radius_m']=1.
            p=tmp_path/'short_geofence.yaml';p.write_text(yaml.safe_dump(flight),encoding='utf-8');m['flight_config']=str(p)
    report=check(SETTINGS,independent(tmp_path,change),FORMATION,MAP)
    assert report['valid'] is False and report['reason']==reason
    assert report['flight_authorized'] is False

def test_frontend_profile_still_refuses_independent_task_and_formation_body(tmp_path):
    cfg=independent(tmp_path)
    with pytest.raises(OperatorError,match='formation tasks cannot use independent'):
        OperatorProfile(SETTINGS,cfg,FORMATION,MAP)
    profile=OperatorProfile(SETTINGS,cfg,FORMATION,MAP,mission_mode='independent_goals')
    with pytest.raises(OperatorError,match='formation requests cannot use an independent'):
        profile.validate_config({})
    with pytest.raises(OperatorError,match='requires navigation.independent_goals'):
        OperatorProfile(SETTINGS,'configs/acceptance/swarm_5_navigation.yaml',FORMATION,MAP,mission_mode='independent_goals')

def test_independent_invalid_goal_rejected_before_acceptance_connects(tmp_path,monkeypatch):
    from scripts import run_swarm_acceptance as observer
    cfg=independent(tmp_path,lambda v:v['drones'][0].update(goal_x=30.,goal_y=0.))
    args=NS(settings_json=SETTINGS,swarm_config=cfg,formation_config=FORMATION,map_manifest=MAP)
    monkeypatch.setattr(observer.AirSimClientAdapter,'connect',lambda *_:pytest.fail('Must reject before any simulator connection'))
    with pytest.raises(RuntimeError,match='goal_near_known_obstacle'):asyncio.run(observer.run(args))

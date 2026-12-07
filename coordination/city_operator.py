"""Map-bound single-city tasks, using the existing durable operator supervisor."""
from __future__ import annotations

import copy
import hashlib
import math
from pathlib import Path
import subprocess
import sys
import threading
import time

from coordination.operator_common import OperatorError, OperatorMap, atomic_json, canonical, identifier, number, read_json, require
from coordination.operator_manager import MissionManager, ACTIVE
from control.scene_mission import SceneMission
from flight_modes.automatic_mode import AutomaticModeParams

ROOT = Path(__file__).resolve().parents[1]
CITY = ROOT / 'configs/city/modular_low_poly_city'


def measured_map(mission, meshes, cruise_z):
    """Render AABBs are partial observations, never collision-free route evidence.

    AirSim mesh vertices already use its global origin, in UE centimetres.
    Only indexed vertices count; convert axes/units exactly once.
    """
    import numpy as np
    obstacles = []
    for mesh in meshes:
        vertices = np.asarray(mesh.vertices, dtype=float)
        indices = np.asarray(mesh.indices, dtype=int)
        require(vertices.size % 3 == 0 and indices.size % 3 == 0,
                'invalid_mesh', 'Malformed city mesh', 409)
        vertices = vertices.reshape(-1, 3)
        if not indices.size:
            continue
        require(indices.min() >= 0 and indices.max() < len(vertices), 'invalid_mesh', 'Invalid mesh indices', 409)
        used = vertices[np.unique(indices)] * np.array([.01, .01, -.01])
        require(bool(np.isfinite(used).all()), 'invalid_mesh', 'Nonfinite mesh', 409)
        lo, hi = used.min(axis=0), used.max(axis=0)
        if lo[2] - .8 <= cruise_z <= hi[2] + .8:
            obstacles.append(dict(id=str(mesh.name), shape='aabb',
                min_ned_m=[round(float(v), 3) for v in lo], max_ned_m=[round(float(v), 3) for v in hi]))
    obstacles.sort(key=lambda o: (o['id'], o['min_ned_m'], o['max_ned_m']))
    return OperatorMap(dict(map_id='modular_low_poly_city', asset_path=mission.value['map_asset'],
        asset_sha256=mission.value['asset_sha256'], frame='world_ned', units='m',
        bounds_xy_m=mission.value['bounds_xy_m'], obstacles=obstacles,
        coverage='partial_render_aabbs_at_cruise_height_not_free_space',
        spawn_origin_ue_cm=mission.value['spawn_origin_ue_cm']))


class CityProfile:
    def __init__(self, project, *, allow_flight=False):
        self.blocks_project = Path(project).resolve()
        self.settings_path = CITY / 'settings_1.json'
        self.mission_path = CITY / 'mission.json'
        self.flight_path = CITY / 'flight_1.yaml'
        self.mission = SceneMission.load(self.mission_path, self.blocks_project, self.settings_path)
        self.params = AutomaticModeParams.from_yaml(str(self.flight_path), geofence_limit_m=self.mission.radius)
        require(self.params.geofence_radius_m == self.mission.radius, 'invalid_geofence', 'City fence mismatch')
        self.names = ['Drone1']
        self.allow_flight = allow_flight
        self.goal = [*self.mission.expected_marker('MissionEnd')[:2], self.params.target_z_ned]
        self.map = None
        self._digests = self.digests()

    def digests(self):
        paths = [self.settings_path, self.mission_path, self.flight_path, CITY / 'trajectory_1.yaml', ROOT / 'configs/perception.yaml']
        return {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}

    def unchanged(self):
        require(self.digests() == self._digests, 'city_config_changed', 'Restart API after reviewing changed city configuration', 409)
        SceneMission.load(self.mission_path, self.blocks_project, self.settings_path)

    def capabilities(self):
        return dict(api_version=1, mission_mode='city_single', flight_enabled=self.allow_flight,
            vehicle_names=self.names, leader='Drone1', shapes=['single'], spacing_m=dict(min=0., max=0.),
            safety_distance_m=.8, cruise_z_ned_m=self.params.target_z_ned, default_goal_ned_m=self.goal,
            supports=dict(initial_formation=False, runtime_formation=False, pause_resume=False,
                spawn_edit=False, goal_edit=False, inflight_goal_edit=False, fleet_edit=False,
                speed_altitude_edit=False, recovery_land=False),
            flight_limits={'Drone1':dict(geofence_radius_m=self.mission.radius,
                max_flight_duration_s=self.params.max_flight_duration_s)}, state_service_url=None)

    def validate_config(self, body):
        require(isinstance(body, dict) and set(body) == {'request_id','map_id','map_revision',
            'vehicle_names','leader','leader_goal_ned_m','formation'}, 'invalid_fields', 'Unexpected city task fields')
        identifier(body['request_id'])
        self.unchanged()
        require(self.map is not None and body['map_id'] == self.map.value['map_id']
            and body['map_revision'] == self.map.revision, 'map_revision_conflict', 'Reload city map', 409)
        require(body['vehicle_names'] == self.names and body['leader'] == 'Drone1', 'fleet_mismatch', 'Only Drone1 admitted')
        goal = body['leader_goal_ned_m']
        require(isinstance(goal, list) and len(goal) == 3, 'invalid_goal', 'Need XYZ')
        goal = [number(v, 'goal') for v in goal]
        require(math.dist(goal, self.goal) <= .015, 'fixed_city_goal', 'Use the verified MissionEnd and cruise altitude', 422)
        formation = body['formation']
        require(isinstance(formation,dict) and formation == dict(shape='single', spacing_m=0.)
            and type(formation.get('spacing_m')) in (int,float), 'unsupported_formation', 'Single city task has no formation')
        config = copy.deepcopy(body)
        config.pop('request_id')
        config['leader_goal_ned_m'] = list(self.goal)
        self.map.check_point(self.goal, .8)
        return config, {'Drone1':list(self.goal)}


class CityPreflight:
    def __init__(self, profile):
        self.profile = profile
        self.lock = threading.Lock()

    def __call__(self):
        require(self.lock.acquire(blocking=False), 'preflight_busy', 'Another city preflight is running', 409)
        adapter = None
        try:
            from adapters.airsim_client import AirSimClientAdapter
            self.profile.unchanged()
            adapter = AirSimClientAdapter(readonly=True)
            adapter.connect()
            raw = adapter.get_raw_client()
            self.profile.mission.verify(raw)
            actual = measured_map(self.profile.mission, raw.simGetMeshPositionVertexBuffers(), self.profile.params.target_z_ned)
            if self.profile.map is not None:
                require(actual.revision == self.profile.map.revision, 'city_geometry_changed', 'Reload API after geometry review', 409)
            else:
                self.profile.map = actual
            sampled_at = time.monotonic()
            state = raw.getMultirotorState(vehicle_name='Drone1')
            p, v = state.kinematics_estimated.position, state.kinematics_estimated.linear_velocity
            api_enabled = raw.isApiControlEnabled(vehicle_name='Drone1')
            require(time.monotonic()-sampled_at <= .6, 'city_state_expired', 'Final city state RPC exceeded 0.6 seconds', 409)
            require(state.landed_state == 0 and api_enabled is False,
                'city_not_grounded', 'City preflight requires landed and API released', 409)
            require(all(math.isfinite(x) for x in (p.x_val,p.y_val,p.z_val,v.x_val,v.y_val,v.z_val))
                and math.hypot(v.x_val,v.y_val,v.z_val) <= .05, 'city_not_stationary', 'City must be stationary', 409)
            return {'Drone1':dict(position_ned_m=[p.x_val,p.y_val,p.z_val], velocity_ned_mps=[v.x_val,v.y_val,v.z_val],
                landed_state=int(state.landed_state), yaw_rad=0., valid=True, api_control_enabled=False)}
        except OperatorError:
            raise
        except Exception as exc:
            raise OperatorError('city_preflight_rejected', str(exc), 409) from exc
        finally:
            if adapter is not None:
                adapter.close()
            self.lock.release()


class CityMissionManager(MissionManager):
    def tick(self):
        super().tick()
        with self.lock:
            for mid in self.processes:
                m = self._mission(mid)
                try:
                    lifecycle = read_json(self.directory/mid/'lifecycle.json')
                except (OSError, ValueError):
                    continue
                if m['state'] in ACTIVE and m['state'] != 'LANDING' and lifecycle.get('phase') == 'CLEANING_UP':
                    m['state'] = 'LANDING'
                    self._event(m)

    def public(self, mission):
        result = {k:copy.deepcopy(v) for k,v in mission.items() if not k.startswith('_')}
        try:
            runtime = read_json(self.directory / mission['mission_id'] / 'runtime.json')
            runtime['stale'] = not 0 <= int(time.time()*1000)-runtime['timestamp_unix_ms'] < 2000
        except (OSError, ValueError, KeyError):
            runtime = dict(stale=True, vehicles={}, coordination={})
        result.update(runtime=runtime, b_control_online=False, formation_runtime_stale=True,
                      formation_convergence=dict(state='NOT_APPLICABLE'))
        return result

    def validate(self, body):
        with self.lock:
            require(not self.processes and not any(m['state'] in ACTIVE and m['state'] != 'STARTING'
                for m in self.data['missions'].values()), 'mission_active', 'Cannot ground-preflight an active city flight', 409)
        config, preview = self.profile.validate_config(body)
        states = self.probe()
        return dict(valid=True, config=config, actual_start=states, terminal_slots_preview=preview,
            initial_slots_preview={}, preview_semantics='nominal_only_not_a_collision_free_route',
            map_coverage=self.profile.map.value['coverage'],
            warnings=['Fixed PlayerStart -> MissionEnd; partial render AABBs do not prove a safe route. Real LiDAR, collision and cleanup gates remain active.'])

    def configure(self, mid, body):
        raise OperatorError('unsupported_formation', 'City single flight has no formation', 422)

    def recovery_land(self, mid, body):
        raise OperatorError('recovery_unavailable', 'Unverified city cleanup requires independent lifecycle verification', 409)

    def verify_recovery(self, body):
        with self.lock:
            require(not any(m.get('manual_intervention_required') for m in self.data['missions'].values()),
                'manual_intervention_required', 'Ground/API-off alone cannot prove disarm or termination of an interrupted controller', 409)
        return super().verify_recovery(body)


class CityBackend:
    def __init__(self, profile, spool):
        self.profile, self.spool = profile, Path(spool).resolve()

    def launch(self, mission, directory, operator_url):
        self.profile.unchanged()
        atomic_json(directory / 'mission.json', dict(mission_id=mission['mission_id'], config=mission['config'],
            project=str(self.profile.blocks_project), config_digests=self.profile._digests, spool=str(self.spool)))
        args = [sys.executable, str(ROOT/'scripts/city_mission_runner.py'), '--job-dir', str(directory)]
        with (directory/'supervisor.log').open('ab') as log:
            return subprocess.Popen(args, cwd=ROOT, stdout=log, stderr=log,
                creationflags=getattr(subprocess, 'CREATE_NEW_PROCESS_GROUP', 0))

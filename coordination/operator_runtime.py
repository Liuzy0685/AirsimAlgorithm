"""Trusted profile, read-only preflight and subprocess lifecycle for the operator API."""
from __future__ import annotations

import copy
from dataclasses import asdict, replace
import hashlib
import itertools
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time

import yaml

from common import constants as common_constants
from coordination.operator_common import OperatorError, OperatorMap, atomic_json, read_json, require
from coordination.runtime_config import load_config
from formation.controller import FormationController, load_formation_config
from models.vehicle_state import VehicleState

ROOT = Path(__file__).resolve().parents[1]


class OperatorProfile:
    def __init__(self, settings_json, swarm_config, formation_config, map_manifest,
                 *, blocks_project=None, allow_flight=False, engine_log=None, mission_mode='formation'):
        require(mission_mode in ('formation','independent_goals'),
                'unsupported_profile','Unknown mission mode')
        self.mission_mode=mission_mode
        self.settings_path = Path(settings_json).resolve()
        self.swarm_path = Path(swarm_config).resolve()
        self.formation_path = Path(formation_config).resolve()
        self.map_path = Path(map_manifest).resolve()
        self.settings = read_json(self.settings_path)
        require(type(self.settings.get('ApiServerPort',41451)) is int
                and self.settings.get('ApiServerPort',41451)==41451,
                'unsupported_profile','Operator v1 uses the local AirSim SDK endpoint on port41451')
        self.swarm, self.service = load_config(swarm_config)
        self.swarm = copy.deepcopy(self.swarm)
        independent=self.swarm.get('navigation', {}).get('independent_goals', False)
        require(mission_mode=='independent_goals' or not independent,
                'unsupported_profile', 'Operator formation tasks cannot use independent-goal profiles')
        require(mission_mode!='independent_goals' or independent is True,
                'unsupported_profile','Independent mode requires navigation.independent_goals=true')
        self.formation = load_formation_config(formation_config)
        self.map = OperatorMap(read_json(map_manifest))
        self.blocks_project = Path(blocks_project).resolve() if blocks_project else None
        self.engine_log = Path(engine_log).resolve() if engine_log else None
        self.allow_flight = allow_flight
        self.names = tuple(m['vehicle_name'] for m in self.swarm['drones'])
        require(self.service.enabled and len(self.names) >= 2, 'invalid_profile', 'Need A service and 2..5 vehicles')
        require(set(self.names) == set(self.formation.vehicle_names)
                and self.service.leader == self.formation.leader, 'invalid_profile', 'Fleet/leader mismatch')
        require(set(self.names) == set(self.settings['Vehicles']), 'invalid_profile', 'Settings fleet mismatch')
        require(not any(m.get('start_actor') for m in self.swarm['drones']),
                'unsupported_profile', 'Operator v1 requires settings-based coordinate origins')
        self.clearance = 0.
        self.flight_limits = {}
        for member in self.swarm['drones']:
            for key, default in (('flight_config', 'configs/trajectory_flight.yaml'),
                                 ('perception_config', 'configs/perception.yaml'),
                                 ('trajectory_config', 'configs/trajectory_planner.yaml')):
                path = Path(member.get(key, default))
                member[key] = str((ROOT / path).resolve() if not path.is_absolute() else path.resolve())
            trajectory = yaml.safe_load(Path(member['trajectory_config']).read_text(encoding='utf-8'))
            self.clearance = max(self.clearance, find_hard_clearance(trajectory))
            self.flight_limits[member['vehicle_name']] = yaml.safe_load(
                Path(member['flight_config']).read_text(encoding='utf-8'))['minimal_flight']
        require(self.clearance > 0, 'invalid_profile', 'Missing trajectory hard clearance')
        self.safety_distance = self.swarm['coordination']['safety_distance_m']

    def validate_config(self, body):
        require(self.mission_mode=='formation','unsupported_profile',
                'Operator formation requests cannot use an independent-goal profile')
        from coordination.operator_common import identifier, number
        required = {'request_id', 'map_id', 'map_revision', 'vehicle_names', 'leader',
                    'leader_goal_ned_m', 'formation'}
        require(isinstance(body, dict) and set(body) == required, 'invalid_fields', 'Unexpected mission fields')
        identifier(body['request_id'])
        require(body['map_id'] == self.map.value['map_id'] and body['map_revision'] == self.map.revision,
                'map_revision_mismatch', 'Reload the current map before submitting', 409)
        require(body['vehicle_names'] == list(self.names) and body['leader'] == self.service.leader,
                'unsupported_fleet', 'V1 uses exactly the configured fleet and leader', 422)
        goal = body['leader_goal_ned_m']
        require(isinstance(goal, list) and len(goal) == 3, 'invalid_goal', 'Need World NED XYZ')
        goal = [number(v, 'goal') for v in goal]
        formation = body['formation']
        require(isinstance(formation, dict) and set(formation) == {'shape', 'spacing_m'},
                'invalid_formation', 'Need shape and spacing_m')
        require(isinstance(formation['shape'], str) and formation['shape'] in common_constants.OPERATOR_FORMATION_SHAPES,
                'invalid_formation', 'Formation shape is not published for operator missions', 422)
        spacing = number(formation['spacing_m'], 'spacing_m', minimum=self.safety_distance + .7, maximum=8.)
        try:
            fc = replace(self.formation, shape=formation['shape'], spacing_m=spacing)
        except ValueError as exc:
            raise OperatorError('invalid_formation', str(exc), 422) from exc
        for member in self.swarm['drones']:
            z = self.settings['Vehicles'][member['vehicle_name']].get('Z', 0.) + member['target_z']
            require(abs(goal[2] - z) < 1e-6, 'unsupported_altitude',
                    'V1 keeps the configured common cruise altitude', 422)
        planner = FormationController(fc, task_id='operator-preview')
        terminal = dict(planner.slot_targets(VehicleState(position_ned_m=goal, yaw_rad=0.)),
                        **{fc.leader: tuple(goal)})
        for point in terminal.values():
            self.map.check_point(point, self.clearance)
        return dict(map_id=body['map_id'], map_revision=self.map.revision,
                    vehicle_names=list(self.names), leader=fc.leader,
                    leader_goal_ned_m=goal, formation={'shape': fc.shape, 'spacing_m': spacing}), terminal


def find_hard_clearance(value):
    if isinstance(value, dict):
        if 'hard_clearance_m' in value:
            return float(value['hard_clearance_m'])
        for item in value.values():
            found = find_hard_clearance(item)
            if found:
                return found
    return 0.


class AirSimPreflight:
    """Create/use/close RPC on the caller thread; never acquire flight control."""
    def __init__(self, profile):
        self.profile = profile

    def __call__(self):
        from adapters.airsim_client import AirSimClientAdapter
        from coordination.coordinate_transform import CoordinateTransformer
        from scripts.validate_blocks_maps import active_map
        p = self.profile
        AirSimClientAdapter._ensure_airsim_importable()
        import airsim
        client = airsim.MultirotorClient(timeout_value=3)
        try:
            require(not client.simIsPause(), 'simulation_paused', 'Resume simulation before starting', 409)
            require(set(client.listVehicles()) == set(p.names), 'runtime_fleet_mismatch', 'Runtime fleet differs', 409)
            require(json.loads(client.getSettingsString()).get('Vehicles') == p.settings['Vehicles'],
                    'runtime_settings_mismatch', 'Runtime vehicle settings differ', 409)
            from coordination.operator_map_runtime import verify_map
            verify_map(p, client)
            tf = CoordinateTransformer.from_settings_json(str(p.settings_path), p.names)
            require(tf.validate(client).validated, 'coordinate_validation_failed', 'Coordinate validation failed', 409)
            from control.ground_reference import capture_ground_reference
            from control.local_simulator_identity import local_simulator_identity
            identity=local_simulator_identity()  # These SDK clients use local port41451.
            def observe_ground(n):
                raw=client.getMultirotorState(vehicle_name=n)
                kin=raw.kinematics_estimated
                pos=tf.to_common_ned(n,[kin.position.x_val,kin.position.y_val,kin.position.z_val])
                vel=[kin.linear_velocity.x_val,kin.linear_velocity.y_val,kin.linear_velocity.z_val]
                require(type(raw.timestamp) is int and raw.timestamp>0 and raw.landed_state==0
                        and math.dist(vel,[0,0,0])<.05 and client.isApiControlEnabled(vehicle_name=n) is False,
                        'vehicle_not_released',f'{n} must be landed, stationary and API released',409)
                state=dict(position_ned_m=pos,velocity_ned_mps=vel,
                    yaw_rad=airsim.to_eularian_angles(kin.orientation)[2],
                    sim_timestamp_ns=raw.timestamp,landed_state=raw.landed_state)
                try:return raw,capture_ground_reference(p,n,state,client.simGetCollisionInfo(vehicle_name=n),simulator_identity=identity)
                except ValueError as exc:raise OperatorError('preflight_ground_collision',str(exc),409) from exc
            observation_started=time.monotonic()
            first = {n:observe_ground(n)[1] for n in p.names}
            time.sleep(.12)
            states = {}
            for n in p.names:
                raw,state=observe_ground(n)
                duplicate_reads=0
                for delay in (.005,.01,.02,.04):
                    if raw.timestamp!=first[n]['sim_timestamp_ns']:break
                    require(time.monotonic()-observation_started+delay<p.service.snapshot_max_age_s,
                            'preflight_state_stale','Ground observation exceeded the original state budget',409)
                    time.sleep(delay)
                    raw,state=observe_ground(n)
                    duplicate_reads+=1
                require(raw.timestamp > first[n]['sim_timestamp_ns'], 'state_not_advancing', 'Simulator timestamps are not advancing', 409)
                require(state['collision_timestamp_ns']==first[n]['collision_timestamp_ns']
                        and state['collision_object_name']==first[n]['collision_object_name'],
                        'preflight_new_collision','Ground collision changed during preflight',409)
                require(p.service.allow_legacy_readiness or (vars(raw).get('ready') is True
                        and vars(raw).get('can_arm') is True), 'vehicle_not_ready', f'{n} is not ready', 409)
                require(math.isfinite(state['yaw_rad']),'invalid_state','Nonfinite heading',409)
                states[n] = dict(state,preflight_duplicate_reads=duplicate_reads)
            for a, b in itertools.combinations(p.names, 2):
                require(math.dist(states[a]['position_ned_m'], states[b]['position_ned_m']) > p.safety_distance,
                        'initial_separation', 'Initial fleet separation is insufficient', 409)
            require(identity==local_simulator_identity(),'preflight_simulator_changed',
                    'Simulator listener changed during preflight',409)
            # Existing A/controller processes must not be displaced by a new job.
            try:
                with socket.create_connection((p.service.host, p.service.port), timeout=.2):
                    raise OperatorError('state_service_in_use', 'An A service already owns the flight profile', 409)
            except (ConnectionRefusedError, TimeoutError, OSError):
                pass
            require(time.monotonic()-observation_started<p.service.snapshot_max_age_s,
                    'preflight_state_stale','Ground observation exceeded the original state budget',409)
            return states
        except OperatorError:
            raise
        except Exception as exc:
            raise OperatorError('simulator_unavailable', f'Read-only preflight failed: {type(exc).__name__}', 503) from exc
        finally:
            client.client.close()


class SubprocessMissionBackend:
    def __init__(self, profile):
        self.profile = profile

    def launch_recovery(self, mission, directory, request_id):
        p = self.profile
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=False)
        from control.lifecycle_journal import read_journals
        job=directory.parent.parent
        histories={n:[] for n in p.names}
        for folder in [job/'runtime',*sorted(job.glob('recovery/*'),key=lambda path:path.stat().st_mtime_ns)]:
            for name,rows in read_journals(folder,p.names).items():histories[name].append(rows)
        atomic_json(directory/'request.json', dict(mission_id=mission['mission_id'],request_id=request_id,
            revision=mission['revision'],settings_json=str(p.settings_path),swarm_config=str(p.swarm_path),
            formation_config=str(p.formation_path),map_manifest=str(p.map_path),
            blocks_project=str(p.blocks_project) if p.blocks_project else None,
            engine_log=str(p.engine_log) if p.engine_log else None,
            ground_reference=mission.get('_ground_reference',{}),lifecycle_histories=histories,
            mission_mode=self.profile.mission_mode))
        with (directory/'worker.log').open('w',encoding='utf-8') as log:
            return subprocess.Popen([sys.executable,str(ROOT/'scripts/operator_recovery_runner.py'),
                '--directory',str(directory)],cwd=ROOT,stdout=log,stderr=log,
                creationflags=subprocess.CREATE_NEW_PROCESS_GROUP if sys.platform=='win32' else 0)

    def launch(self, mission, directory, operator_url):
        directory = Path(directory)
        p = self.profile
        config = copy.deepcopy(p.swarm)
        config['state_service']['task_id'] = mission['mission_id']
        config['operator_api'] = dict(version=1, base_url=operator_url,
            mission_id=mission['mission_id'], initial_revision=mission['revision'],bearer_token=mission['_b_token'])
        goal = mission['config']['leader_goal_ned_m']
        for member in config['drones']:
            spawn = p.settings['Vehicles'][member['vehicle_name']]
            member.pop('goal_actor', None)
            member['goal_x'], member['goal_y'] = goal[0] - spawn.get('X', 0.), goal[1] - spawn.get('Y', 0.)
        fc = replace(p.formation, **mission['config']['formation'])
        (directory / 'swarm.yaml').write_text(yaml.safe_dump(config, allow_unicode=True), encoding='utf-8')
        form = asdict(fc)
        form['followers'] = list(fc.followers)
        (directory / 'formation.yaml').write_text(yaml.safe_dump({'formation': form}), encoding='utf-8')
        atomic_json(directory / 'mission.json', mission)
        command = [sys.executable, str(ROOT / 'scripts/operator_mission_runner.py'),
                   '--job-dir', str(directory), '--settings-json', str(p.settings_path)]
        handle = (directory / 'supervisor.log').open('w', encoding='utf-8')
        try:
            return subprocess.Popen(command, cwd=ROOT, stdout=handle, stderr=handle,
                creationflags=subprocess.CREATE_NEW_PROCESS_GROUP if sys.platform == 'win32' else 0)
        finally:
            handle.close()

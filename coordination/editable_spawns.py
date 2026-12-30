"""Five-aircraft spawn configuration lifecycle; no teleport or control bypass."""
from __future__ import annotations
import copy
import hashlib
import json
import logging
import math
import multiprocessing
from pathlib import Path
import threading
import time
import uuid

from common import constants as common_constants
from coordination.operator_common import OperatorError, atomic_json, canonical, identifier, number, read_json, require
from coordination.operator_runtime import OperatorProfile, AirSimPreflight, SubprocessMissionBackend
from coordination.operator_manager import MissionManager, ACTIVE

ROOT=Path(__file__).resolve().parents[1]
OPEN_MAP=ROOT/'configs/operator/flying_example_open_5.json'
SPAWN_BUSY={'APPLYING','VERIFYING'}


class EditableSpawnProfile(OperatorProfile):
    def __init__(self,settings_json,swarm_config,formation_config,map_manifest=OPEN_MAP,**kwargs):
        super().__init__(settings_json,swarm_config,formation_config,map_manifest,**kwargs)
        require(self.names==tuple(f'Drone{i}' for i in range(1,6)), 'invalid_spawn_profile','Editable profile requires Drone1..Drone5')
        self.rules=copy.deepcopy(self.map.value['spawn_rules'])
        require(self.rules['version']==1 and self.rules['frame']=='world_ned','invalid_spawn_profile','Unsupported spawn rules')
        self.binding_id=None;self.binding_revision=None;self.verified=False
        paths=[self.settings_path,self.swarm_path,self.formation_path,self.map_path,
            *(m[k] for m in self.swarm['drones'] for k in ('flight_config','perception_config','trajectory_config'))]
        self.source_sha256={str(path):hashlib.sha256(Path(path).read_bytes()).hexdigest() for path in paths}

    def check_sources(self):
        require(all(hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest for path,digest in self.source_sha256.items()),
            'spawn_source_changed','Trusted spawn/flight configuration changed; restart the API after review',409)

    def capabilities(self):
        return dict(api_version=1,mission_mode='formation',flight_enabled=self.allow_flight,
            vehicle_names=list(self.names),leader=self.service.leader,shapes=list(common_constants.OPERATOR_FORMATION_SHAPES),
            spacing_m=dict(min=self.safety_distance+.7,max=8.),safety_distance_m=self.safety_distance,
            cruise_z_ned_m=self.rules['cruise_z_ned_m'],default_goal_ned_m=self.rules['default_goal_ned_m'],
            supports=dict(initial_formation=True,runtime_formation='requires_B_heartbeat',pause_resume=False,
                spawn_edit=True,spawn_apply=True,spawn_edit_inflight=False,spawn_z_edit=False,
                inflight_goal_edit=False,fleet_edit=False,speed_altitude_edit=False,recovery_land=True),
            flight_limits=self.flight_limits,state_service_url=self.service.url,
            spawn_configuration_id=self.binding_id,spawn_revision=self.binding_revision,
            spawn_verified=self.verified,spawn_contract_version=1)

    def validate_config(self,body):
        self.check_sources()
        require(isinstance(body,dict),'invalid_body','JSON object required')
        require(self.verified and self.binding_id is not None,'spawn_not_verified','Apply and verify a spawn configuration first',409)
        require(body.get('spawn_configuration_id')==self.binding_id and type(body.get('spawn_revision')) is int
            and body['spawn_revision']==self.binding_revision,'spawn_revision_conflict','Reload the applied spawn configuration and recreate the task',409)
        data=copy.deepcopy(body);data.pop('spawn_configuration_id',None);data.pop('spawn_revision',None)
        config,preview=super().validate_config(data)
        config.update(spawn_configuration_id=self.binding_id,spawn_revision=self.binding_revision)
        return config,preview


def validate_positions(profile,body):
    require(isinstance(body,dict) and set(body)=={'request_id','map_id','map_revision','vehicle_starts'},'invalid_fields','Need map version and exact vehicle_starts')
    identifier(body['request_id'])
    require(body['map_id']==profile.map.value['map_id'] and body['map_revision']==profile.map.revision,
        'map_revision_mismatch','Reload current map',409)
    starts=body['vehicle_starts'];rules=profile.rules
    require(isinstance(starts,dict) and set(starts)==set(profile.names),'unsupported_fleet','Supply exactly Drone1..Drone5',422)
    margin=max(profile.clearance,rules['takeoff_clearance_m'])
    normalized={}
    for name in profile.names:
        item=starts[name]
        require(isinstance(item,dict) and set(item)=={'position_ned_m','yaw_deg'},'invalid_start',f'{name}: need position_ned_m and yaw_deg')
        point=item['position_ned_m']
        require(isinstance(point,list) and len(point)==3,'invalid_start',f'{name}: need XYZ')
        point=[number(v,f'{name} start') for v in point];yaw=number(item['yaw_deg'],f'{name} yaw')
        require(point[2]==rules['spawn_z_ned_m'] and yaw==0.,'unsupported_spawn_pose',f'{name}: only XY editing is supported',422)
        require(any(r['bounds_xy_m'][0]+margin<=point[0]<=r['bounds_xy_m'][1]-margin and
            r['bounds_xy_m'][2]+margin<=point[1]<=r['bounds_xy_m'][3]-margin for r in rules['regions']),
            'start_outside_spawn_region',f'{name}: start or clearance disk is outside the editable spawn region',422)
        profile.map.check_point([point[0],point[1],rules['cruise_z_ned_m']],margin)
        lo,hi=rules['takeoff_column_z_ned_m']
        for obstacle in profile.map.value.get('obstacles',[]):
            a,b=obstacle['min_ned_m'],obstacle['max_ned_m']
            if a[2]<=hi and b[2]>=lo:
                distance=math.hypot(max(a[0]-point[0],0.,point[0]-b[0]),max(a[1]-point[1],0.,point[1]-b[1]))
                require(distance>=margin,'start_takeoff_obstructed',f'{name}: takeoff column intersects {obstacle["id"]}',422)
        normalized[name]=dict(position_ned_m=point,yaw_deg=0.)
    for index,name in enumerate(profile.names):
        for other in profile.names[index+1:]:
            require(math.dist(normalized[name]['position_ned_m'],normalized[other]['position_ned_m'])>=rules['minimum_separation_m'],
                'initial_separation',f'{name}/{other}: insufficient start separation',422)
    return normalized


def inspect_spawn_geometry(profile,meshes,*,camera_poses=None,snapshot=None):
    """Reject takeoff columns obstructed by any returned non-ground render mesh.

    Indexed UE-centimetre vertices are relative to the common AirSim origin.
    Check that convention against the manifest before using the full collection.
    Render coverage is still not a complete collision certificate.
    """
    import numpy as np
    require(0<len(meshes)<=4000,'spawn_geometry_unavailable','Missing or oversized runtime mesh collection',409)
    floors={o['id'].casefold():o for o in profile.map.value.get('reference_objects',[]) if o['id']=='Ground' or o['id'].startswith('Ground_')}
    known={o['id'].casefold():o for o in profile.map.value['obstacles']}
    origin=np.asarray(profile.map.value.get('unreal_origin_cm'),dtype=float)
    require(origin.shape==(3,) and bool(np.isfinite(origin).all()),'spawn_mesh_frame_mismatch','Manifest lacks a measured UE origin',409)
    seen=set();seen_floors=set();rows=[]
    for mesh in meshes:
        v=np.asarray(mesh.vertices,dtype=float);idx=np.asarray(mesh.indices)
        require(v.size%3==0 and idx.ndim==1 and idx.size%3==0,'invalid_spawn_mesh','Malformed mesh',409)
        v=v.reshape(-1,3)
        if not len(idx):continue
        require(np.issubdtype(idx.dtype,np.integer) and idx.min()>=0 and idx.max()<len(v),'invalid_spawn_mesh','Invalid indices',409)
        used=(v[np.unique(idx)]-origin)*np.array([.01,.01,-.01])
        require(bool(np.isfinite(used).all()),'invalid_spawn_mesh','Nonfinite mesh vertices',409)
        a,b=used.min(axis=0),used.max(axis=0);name=mesh.name.casefold()
        if name in known:
            ref=known[name]
            require(np.max(np.abs(a-np.asarray(ref['min_ned_m'])))<.05 and np.max(np.abs(b-np.asarray(ref['max_ned_m'])))<.05,
                'spawn_mesh_frame_mismatch',f'{mesh.name}: runtime mesh/origin differs',409)
            seen.add(name)
        vehicle_owner=next((n for n in profile.names if n.casefold()==name),None)
        if vehicle_owner is None and name.startswith('bp_pipcamera_c_') and camera_poses:
            pos=np.array([mesh.position.x_val,mesh.position.y_val,mesh.position.z_val])
            pos=(pos-origin)*np.array([.01,.01,-.01])
            matches=[n for n,poses in camera_poses.items() if any(math.dist(pos,p)<.25 for p in poses)]
            if len(matches)==1:vehicle_owner=matches[0]
        if vehicle_owner:
            spawn=profile.settings['Vehicles'][vehicle_owner]
            require(a[0]>=spawn['X']-1. and b[0]<=spawn['X']+1. and a[1]>=spawn['Y']-1. and b[1]<=spawn['Y']+1.
                and a[2]>=spawn['Z']-.5 and b[2]<=spawn['Z']+1.5,'spawn_vehicle_geometry_mismatch',f'{vehicle_owner}: render body differs from spawn',409)
        elif name != 'externalcamera':
            # AirSim's spectator camera moves with the viewing direction and is not static map geometry.
            # Only omit it from the persistent fingerprint: the takeoff-column checks below still
            # evaluate every returned camera mesh, so this does not exempt its current bounds.
            rows.append(dict(name=name,min_ned_m=[round(float(x),4) for x in a],max_ned_m=[round(float(x),4) for x in b]))
        if name in floors:
            seen_floors.add(name)
            expected=floors[name].get('ground_bounds_ned_m')
            require(isinstance(expected,dict) and np.max(np.abs(a-np.asarray(expected['min_ned_m'])))<.05
                and np.max(np.abs(b-np.asarray(expected['max_ned_m'])))<.05,
                'spawn_ground_geometry_changed',f'{mesh.name}: ground render bounds changed',409)
            require(a[2]>.8 and b[2]>=a[2],'spawn_ground_geometry_changed','Ground support intrudes above the permitted surface',409)
            continue
        lo,hi=profile.rules['takeoff_column_z_ned_m'];margin=max(profile.clearance,profile.rules['takeoff_clearance_m'])
        if a[2]>hi or b[2]<lo:continue
        for vehicle in profile.names:
            if vehicle==vehicle_owner:continue  # Only this aircraft's validated body; peers remain obstacles.
            p=profile.settings['Vehicles'][vehicle]
            distance=math.hypot(max(a[0]-p['X'],0.,p['X']-b[0]),max(a[1]-p['Y'],0.,p['Y']-b[1]))
            require(distance>=margin,'runtime_takeoff_obstructed',f'{vehicle}: runtime mesh {mesh.name} obstructs takeoff',409)
    require(seen==set(known),'spawn_geometry_incomplete','Some manifest meshes were not returned',409)
    require(seen_floors==set(floors),'spawn_geometry_incomplete','Measured ground support meshes were not returned',409)
    ordered=sorted(rows,key=lambda r:(r['name'],r['min_ned_m'],r['max_ned_m']))
    if snapshot is not None:snapshot.extend(copy.deepcopy(ordered))
    return hashlib.sha256(canonical(ordered).encode()).hexdigest()


LOG = logging.getLogger(__name__)
SPAWN_PREFLIGHT_TIMEOUT_S = 60.0


def _run_probe(probe, output):
    """Only this disposable reader touches AirSim. Never pass the manager or UE process."""
    with output:
        def phase(name):
            output.send(('phase', name))

        try:
            phase('probe')
            if isinstance(probe, SpawnPreflight):
                probe.phase = phase
            states = probe()
            output.send(('result', states, probe.geometry_revision, getattr(probe, 'geometry_snapshot', None)))
        except OperatorError as exc:
            output.send(('error', exc.code, str(exc), exc.status))
        except Exception as exc:
            output.send(('error', 'spawn_probe_failed', f'{type(exc).__name__}: {exc}', 503))


def _bounded_probe(probe, deadline, rid):
    # SDK timeouts depend on the RPC event loop. Supervise the whole call,
    # including CPU-bound decoding/validation, from outside that process.
    ctx = multiprocessing.get_context('spawn')
    reader, writer = ctx.Pipe(duplex=False)
    worker = ctx.Process(target=_run_probe, args=(probe, writer), daemon=True)
    phase = 'reader_start'
    started = time.monotonic()
    LOG.info('spawn request=%s phase=%s', rid, phase)
    try:
        worker.start()
        writer.close()
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not reader.poll(remaining):
                raise OperatorError('spawn_preflight_timeout', f'Preflight deadline exceeded during {phase}', 504)
            try:
                message = reader.recv()
            except (EOFError, OSError) as exc:
                raise OperatorError('spawn_probe_exited', f'Reader disconnected during {phase}', 503) from exc
            now = time.monotonic()
            LOG.info('spawn request=%s phase=%s elapsed=%.3fs', rid, phase, now - started)
            if now >= deadline:
                raise OperatorError('spawn_preflight_timeout', f'Preflight deadline exceeded during {phase}', 504)
            if message[0] == 'error':
                _, code, reason, status = message
                if code == 'spawn_probe_failed':
                    reason = f'{phase}: {reason}'
                raise OperatorError(code, reason, status)
            if message[0] == 'result':
                _, states, revision, snapshot = message
                return states, revision, snapshot
            phase, started = message[1], now
            LOG.info('spawn request=%s phase=%s', rid, phase)
    finally:
        reader.close()
        writer.close()
        if worker.pid is not None:
            worker.join(timeout=min(.1, max(0., deadline-time.monotonic())))
            if worker.is_alive():
                worker.terminate()
                worker.join(timeout=1.)
            if not worker.is_alive():
                worker.close()


class SpawnPreflight:
    def phase(self, name):
        # The apply reader overrides this hook to report across the pipe.
        LOG.info('spawn sid=%s phase=%s', self.profile.binding_id, name)

    def __init__(self,profile):self.profile=profile;self.geometry_revision=None;self.geometry_snapshot=[]
    def __call__(self):
        p=self.profile
        # Reuse every existing normal/depth/new-collision/readiness/freshness gate.
        self.phase('initial_state')
        states=AirSimPreflight(p)()
        from adapters.airsim_client import AirSimClientAdapter
        AirSimClientAdapter._ensure_airsim_importable()
        import airsim
        client=airsim.MultirotorClient(timeout_value=3)
        from control.local_simulator_identity import local_simulator_identity
        try:
            identity=local_simulator_identity()
            require(identity is not None and all(s['reference_simulator_identity']==identity for s in states.values()),
                'preflight_simulator_changed','Simulator identity changed',409)
            self.phase('camera_poses')
            camera_poses={}
            for name in p.names:
                spawn=p.settings['Vehicles'][name];camera_poses[name]=[]
                # Only registered attached cameras may share this aircraft's
                # own body envelope; other vehicles/cameras remain obstacles.
                for camera in dict.fromkeys(['0','1','2','3','4',*spawn.get('Cameras',{})]):
                    pose=client.simGetCameraInfo(camera,vehicle_name=name).pose.position
                    camera_poses[name].append([pose.x_val+spawn['X'],pose.y_val+spawn['Y'],pose.z_val+spawn['Z']])
            self.phase('mesh_read')
            meshes=client.simGetMeshPositionVertexBuffers()
            self.phase('mesh_validation')
            self.geometry_revision=inspect_spawn_geometry(p,meshes,camera_poses=camera_poses,snapshot=self.geometry_snapshot)
            # Recollect through the original bounded preflight after slow mesh
            # RPCs. Never present the earlier observations as newly fresh.
            del meshes
            self.phase('fresh_state')
            first=states;states=AirSimPreflight(p)()
            for name,state in states.items():
                expected=p.settings['Vehicles'][name];point=state['position_ned_m']
                require(math.hypot(point[0]-expected['X'],point[1]-expected['Y'])<.15
                    and expected['Z']-.25<=point[2]<=expected['Z']+1.5,'actual_start_mismatch',f'{name}: actual start differs from requested spawn',409)
                require(abs(state['yaw_rad'])<.03,'actual_yaw_mismatch',f'{name}: heading differs',409)
                require(state['collision_timestamp_ns']==first[name]['collision_timestamp_ns']
                    and state['collision_object_name']==first[name]['collision_object_name'],
                    'spawn_changed_during_check',f'{name}: new collision during geometry verification',409)
            require(local_simulator_identity()==identity,'preflight_simulator_changed','Simulator changed during geometry checks',409)
            return states
        finally:client.client.close()


class DynamicSpawnBackend:
    def __init__(self):self.manager=None
    def launch(self,*args):
        self.manager._profile(self.manager.data['spawn_configurations'][self.manager.profile.binding_id])
        return SubprocessMissionBackend(self.manager.profile).launch(*args)
    def launch_recovery(self,*args):return SubprocessMissionBackend(self.manager.profile).launch_recovery(*args)


class EditableSpawnManager(MissionManager):
    def __init__(self,profile,directory,simulator,*,probe_factory=SpawnPreflight):
        self.template=profile;self.simulator=simulator;self.probe_factory=probe_factory
        self.spawn_lock=threading.RLock();self.worker=None
        backend=DynamicSpawnBackend()
        super().__init__(profile,directory,self._probe,backend)
        backend.manager=self
        self.data.setdefault('spawn_configurations',{});self.data.setdefault('active_spawn_configuration_id',None)
        self.data.setdefault('pending_spawn_configuration_id',None)
        for item in self.data['spawn_configurations'].values():
            if item['state'] in SPAWN_BUSY:item.update(state='INTERRUPTED',reason='API restarted during spawn application')
        active=self.data['active_spawn_configuration_id']
        if active:
            self.profile=self._profile(self.data['spawn_configurations'][active])
            self.data['spawn_configurations'][active].update(state='NEEDS_RECHECK',runtime_verified=False,reason='Fresh physical verification required after API restart')
        self.data['pending_spawn_configuration_id']=None
        self._save()

    def _profile(self,item):
        paths=item['bundle']
        for path,digest in item['bundle_sha256'].items():
            require(hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest,'spawn_bundle_changed','Generated spawn bundle changed',409)
        p=EditableSpawnProfile(paths['settings_json'],paths['swarm_config'],paths['formation_config'],paths['map_manifest'],
            blocks_project=self.template.blocks_project,allow_flight=self.template.allow_flight,engine_log=item.get('engine_log'))
        p.binding_id=item['spawn_configuration_id'];p.binding_revision=item['revision']
        require(p.map.revision==item['map_revision'],'spawn_bundle_changed','Map revision in bundle changed',409)
        return p

    def _probe(self):
        require(self.profile.binding_id is not None and self.profile.binding_id in self.data['spawn_configurations'],
            'spawn_not_applied','No applied spawn configuration is available for physical recovery checks. Apply and verify starts first.',409)
        self._profile(self.data['spawn_configurations'][self.profile.binding_id])
        probe=self.probe_factory(self.profile);states=probe()
        item=self.data['spawn_configurations'][self.profile.binding_id]
        if probe.geometry_revision!=item.get('geometry_revision'):
            # Invalidate stale physical evidence. Only a new explicit Verify may establish a new baseline.
            self.profile.verified=False
            item.update(state='NEEDS_RECHECK',runtime_verified=False,error='spawn_geometry_changed',
                reason='Runtime geometry differs from the verified baseline. Explicitly recheck the existing simulator before creating or starting a task.',
                observed_geometry_revision=probe.geometry_revision)
            self._save()
            raise OperatorError('spawn_geometry_changed',item['reason'],409)
        return states

    def _idle_for_start(self):
        super()._idle_for_start()
        require(not self.data.get('pending_spawn_configuration_id'),'spawn_application_busy','Wait for spawn application',409)
        require(self.profile.verified and self.data.get('active_spawn_configuration_id')==self.profile.binding_id,
            'spawn_not_verified','Apply and verify the selected starts first',409)

    def validate(self,body):
        # Keep profile, physical observations and version binding coherent while
        # an HTTP apply request may arrive on another handler thread.
        with self.lock:
            return super().validate(body)

    def _idle_for_edit(self):
        require(not self.processes and not self.recovery_processes and not any(m['state'] in ACTIVE or m.get('manual_intervention_required')
            or m['state']=='INTERRUPTED' for m in self.data['missions'].values()),'spawn_edit_blocked','Stop and verify cleanup before editing starts',409)
        require(not self.data.get('pending_spawn_configuration_id'),'spawn_application_busy','Another spawn configuration is being applied',409)

    def spawn_public(self,item):return copy.deepcopy(item)

    def spawn_current(self):
        with self.lock:
            active=self.data['active_spawn_configuration_id']
            return dict(active=self.spawn_public(self.data['spawn_configurations'][active]) if active else None,
                pending_spawn_configuration_id=self.data['pending_spawn_configuration_id'],
                spawn_verified=self.profile.verified,requires_runtime_verification=True,
                configuration_semantics='candidates_until_real_ground_and_geometry_verification',
                default_vehicle_starts={n:dict(position_ned_m=[self.template.settings['Vehicles'][n].get(k,0.) for k in ('X','Y','Z')],yaw_deg=0.) for n in self.profile.names})

    def spawn_get(self,sid):
        with self.lock:
            identifier(sid,'spawn_configuration_id')
            require(sid in self.data['spawn_configurations'],'spawn_not_found','Unknown spawn configuration',404)
            return self.spawn_public(self.data['spawn_configurations'][sid])

    def spawn_validate(self,body):
        with self.lock:self._idle_for_edit()
        self.template.check_sources()
        positions=validate_positions(self.template,body)
        return dict(valid=True,static_candidate_passed=True,runtime_verified=False,flight_authorized=False,
            vehicle_starts=positions,map_revision=self.template.map.revision,
            minimum_separation_m=self.template.rules['minimum_separation_m'],
            warnings=['Static map is partial; apply, reload AirSim and verify actual ground/geometry before task creation.'])

    def spawn_create(self,body):
        with self.spawn_lock,self.lock:
            rid,digest,previous=self._replay('spawn/create',body)
            if previous:return previous
            checked=self.spawn_validate(body)
            require(len(self.data['spawn_configurations'])<128,'spawn_limit','Archive runtime before creating more configurations',429)
            sid=uuid.uuid4().hex;directory=self.directory/'spawn_configurations'/sid
            directory.mkdir(parents=True,exist_ok=False)
            settings=copy.deepcopy(self.template.settings)
            for name,value in checked['vehicle_starts'].items():
                for axis,x in zip(('X','Y','Z'),value['position_ned_m']):settings['Vehicles'][name][axis]=x
                settings['Vehicles'][name]['Yaw']=value['yaw_deg']
            atomic_json(directory/'settings.json',settings)
            # Absolute dependencies are already resolved in the trusted template.
            import yaml
            (directory/'swarm.yaml').write_text(yaml.safe_dump(self.template.swarm,allow_unicode=True),encoding='utf-8')
            (directory/'formation.yaml').write_bytes(self.template.formation_path.read_bytes())
            (directory/'map.json').write_bytes(self.template.map_path.read_bytes())
            bundle=dict(settings_json=str(directory/'settings.json'),swarm_config=str(directory/'swarm.yaml'),
                formation_config=str(directory/'formation.yaml'),map_manifest=str(directory/'map.json'))
            item=dict(spawn_configuration_id=sid,revision=1,state='CANDIDATE',vehicle_starts=checked['vehicle_starts'],
                map_id=self.template.map.value['map_id'],map_revision=self.template.map.revision,bundle=bundle,
                bundle_sha256={str(path):hashlib.sha256(Path(path).read_bytes()).hexdigest() for path in
                    [*bundle.values(),*(m[k] for m in self.template.swarm['drones'] for k in ('flight_config','perception_config','trajectory_config'))]},
                runtime_verified=False,reason='',takeoff_verified=False)
            self.data['spawn_configurations'][sid]=item;self._save()
            return self._receipt(rid,digest,dict(accepted=True,spawn_configuration=self.spawn_public(item)))

    def spawn_apply(self,sid,body):return self._spawn_action(sid,body,verify_only=False)
    def spawn_verify(self,sid,body):return self._spawn_action(sid,body,verify_only=True)

    def _spawn_action(self,sid,body,*,verify_only):
        with self.spawn_lock,self.lock:
            rid,digest,previous=self._replay(('spawn/verify/' if verify_only else 'spawn/apply/')+sid,body)
            if previous:return previous
            self._idle_for_edit();self.spawn_get(sid);item=self.data['spawn_configurations'][sid]
            require(set(body)=={'request_id','expected_revision'} and type(body['expected_revision']) is int
                and body['expected_revision']==item['revision'],'spawn_revision_conflict','Reload spawn configuration',409)
            require(item['state'] not in SPAWN_BUSY,'spawn_application_busy','Configuration is busy',409)
            profile=self._profile(item)  # Validate immutable files before changing state.
            self.profile.verified=False
            item.update(state='VERIFYING' if verify_only else 'APPLYING',revision=item['revision']+1,runtime_verified=False,reason='')
            self.data['active_spawn_configuration_id']=None;self.data['pending_spawn_configuration_id']=sid
            self.data['operations'][rid]=dict(request_id=rid,mission_id=None,kind='spawn_verify' if verify_only else 'spawn_apply',state='RUNNING',spawn_configuration_id=sid)
            response=dict(accepted=True,request_id=rid,spawn_configuration_id=sid,state=item['state'],revision=item['revision'])
            self._receipt(rid,digest,response)
            self.worker=threading.Thread(target=self._apply_worker,args=(sid,rid,profile,verify_only),daemon=True)
            self.worker.start()
            return response

    def _apply_worker(self,sid,rid,profile,verify_only):
        item=self.data['spawn_configurations'][sid]
        started=time.monotonic()
        try:
            if not verify_only:
                LOG.info('spawn request=%s sid=%s phase=simulator_apply',rid,sid)
                log=self.simulator.apply(profile,self.directory/'spawn_configurations'/sid,self)
                if log:profile.engine_log=Path(log);item['engine_log']=str(log)
                LOG.info('spawn request=%s phase=simulator_apply elapsed=%.3fs',rid,time.monotonic()-started)
            deadline=time.monotonic()+SPAWN_PREFLIGHT_TIMEOUT_S
            while True:
                try:
                    require(time.monotonic()<deadline,'spawn_preflight_timeout','Preflight retry deadline exceeded',504)
                    states,revision,snapshot=_bounded_probe(self.probe_factory(profile),deadline,rid)
                    require(time.monotonic()<deadline,'spawn_preflight_timeout','Late preflight result rejected',504)
                    break
                except OperatorError as exc:
                    if verify_only or exc.code not in {'simulator_unavailable','vehicle_not_released','state_not_advancing','preflight_ground_collision',
                        'preflight_new_collision','spawn_changed_during_check'} or time.monotonic()>=deadline:raise
                    LOG.info('spawn request=%s retry=%s elapsed=%.3fs',rid,exc.code,time.monotonic()-started)
                    time.sleep(min(.5,max(0.,deadline-time.monotonic())))
            with self.lock:
                item.update(state='VERIFIED',revision=item['revision']+1,runtime_verified=True,reason='',
                    actual_start=states,geometry_revision=revision,geometry_fingerprint_version=2,verified_at_unix_ms=int(time.time()*1000))
                item.pop('error',None);item.pop('observed_geometry_revision',None)
                if snapshot is not None:
                    item['geometry_snapshot']=snapshot
                profile.binding_revision=item['revision'];profile.verified=True
                self.profile=profile;self.data['active_spawn_configuration_id']=sid
                self.data['operations'][rid].update(state='COMPLETED',result=self.spawn_public(item))
        except OperatorError as exc:
            with self.lock:
                item.update(state='AWAITING_RESTART' if exc.code=='unmanaged_simulator' else 'FAILED',reason=str(exc),error=exc.code)
                self.data['operations'][rid].update(state='REQUIRES_ACTION' if exc.code=='unmanaged_simulator' else 'FAILED',reason=str(exc),error=exc.code)
        except Exception as exc:
            with self.lock:
                item.update(state='FAILED',reason=str(exc),error='spawn_application_failed')
                self.data['operations'][rid].update(state='FAILED',reason=str(exc),error='spawn_application_failed')
        finally:
            with self.lock:
                LOG.info('spawn request=%s state=%s elapsed=%.3fs error=%s reason=%s',rid,item['state'],
                         time.monotonic()-started,item.get('error'),item['reason'])
                self.data['pending_spawn_configuration_id']=None;self._save()

    def shutdown(self,timeout=120.):
        if self.worker and self.worker.is_alive():self.worker.join(timeout=185.)
        return super().shutdown(timeout)

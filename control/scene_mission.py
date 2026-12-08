"""Explicit, map-bound single-UAV mission admission. Never issues flight commands."""
from dataclasses import dataclass
import hashlib,json,math,time
from pathlib import Path
import numpy as np


def _finite_vector(value,n):
    if not isinstance(value,(list,tuple)) or len(value)!=n or any(type(v) not in (int,float) or not math.isfinite(v) for v in value):
        raise ValueError('invalid scene vector')
    return tuple(float(v) for v in value)

@dataclass(frozen=True)
class SceneMission:
    value:dict
    project:Path
    settings:dict

    @classmethod
    def load(cls,path,project,settings_path):
        value=json.loads(Path(path).read_text(encoding='utf-8'))
        if value.get('version')!=1 or value.get('map_asset')!='/Game/CityMaps/ModularLowPolyCity':
            raise ValueError('unsupported scene mission')
        root=Path(project).resolve().parent
        asset=(root/value['asset_relative_path']).resolve()
        if root not in asset.parents or asset.suffix!='.umap' or not asset.is_file():
            raise ValueError('invalid scene asset path')
        if hashlib.sha256(asset.read_bytes()).hexdigest()!=value['asset_sha256']:
            raise ValueError('scene_asset_changed: re-verify this map before flight')
        settings=json.loads(Path(settings_path).read_text(encoding='utf-8'))
        if set(settings.get('Vehicles',{}))!={'Drone1'} or settings['Vehicles']['Drone1'].get('DefaultVehicleState')!='Disarmed':
            raise ValueError('scene mission requires only Drone1, initially Disarmed')
        radius=value['geofence_radius_m']
        if type(radius) not in (int,float) or not math.isfinite(radius) or not 0.5<=radius<=125:
            raise ValueError('scene geofence must be finite and <=125m')
        bounds=_finite_vector(value['bounds_xy_m'],4)
        if bounds[0]>=bounds[1] or bounds[2]>=bounds[3]:raise ValueError('invalid mission bounds')
        _finite_vector(value['spawn_origin_ue_cm'],3)
        for name in ('PlayerStart','MissionEnd'):_finite_vector(value['markers_ue_cm'][name],3)
        floors=value['ground_candidates']
        if not isinstance(floors,list) or not floors or len(floors)>256:raise ValueError('invalid floor candidates')
        names=[]
        for f in floors:
            if not isinstance(f.get('name'),str) or not f['name'] or any(c in f['name'] for c in '*?[]'):
                raise ValueError('ground names must be exact')
            center=_finite_vector(f['center_cm'],3);extent=_finite_vector(f['extent_cm'],3)
            if extent[0]<50 or extent[1]<50 or not 0<extent[2]<=15 or abs(center[2])>30:raise ValueError('ground geometry not a flat supported surface')
            names.append(f['name'])
        if len(set(names))!=len(names):raise ValueError('duplicate scene ground')
        return cls(value,Path(project).resolve(),settings)

    @property
    def radius(self):return float(self.value['geofence_radius_m'])

    def expected_marker(self,name):
        a=self.value['markers_ue_cm'][name];o=self.value['spawn_origin_ue_cm']
        return [(a[0]-o[0])/100,(a[1]-o[1])/100,-(a[2]-o[2])/100]

    def verify(self,client):
        if set(client.listVehicles())!={'Drone1'}:raise ValueError('scene_fleet_mismatch: restart with the single-UAV settings')
        runtime_settings=json.loads(client.getSettingsString())
        if runtime_settings['Vehicles']!=self.settings['Vehicles']:
            raise ValueError('scene_runtime_settings_mismatch')
        if runtime_settings.get('ExternalCameras',{})!=self.settings.get('ExternalCameras',{}):
            raise ValueError('scene_runtime_camera_settings_mismatch: restart AirSim with the shared city settings')
        if client.simIsPause():raise ValueError('scene_paused')
        markers={}
        for name in ('PlayerStart','MissionEnd'):
            p=client.simGetObjectPose(name).position;v=_finite_vector([p.x_val,p.y_val,p.z_val],3)
            if math.dist(v,self.expected_marker(name))>.05:raise ValueError('scene_marker_or_origin_mismatch: '+name)
            markers[name]=v
        p=client.simGetObjectPose('Drone1').position
        position=_finite_vector([p.x_val,p.y_val,p.z_val],3)
        if math.hypot(position[0]-markers['PlayerStart'][0],position[1]-markers['PlayerStart'][1])>.25:
            raise ValueError('scene_spawn_does_not_match_PlayerStart')
        if math.hypot(markers['PlayerStart'][0],markers['PlayerStart'][1])>.05:
            raise ValueError('scene mission requires PlayerStart aligned to vehicle XY origin')
        goal=[markers['MissionEnd'][i]-markers['PlayerStart'][i] for i in range(2)]
        if math.hypot(*goal)+2>=self.radius:raise ValueError('scene_goal_outside_geofence')
        x0,x1,y0,y1=self.value['bounds_xy_m']
        if not all(x0<x<x1 and y0<y<y1 for x,y in [(0,0),goal]):raise ValueError('scene_endpoint_outside_bounds')
        # Rendering geometry is corroboration, not a free-space occupancy map.
        meshes=client.simGetMeshPositionVertexBuffers();verified=[];landing_meshes=[]
        for candidate in self.value['ground_candidates']:
            found=[m for m in meshes if m.name.lower()==candidate['name'].lower()]
            if len(found)!=1:raise ValueError('scene_ground_mesh_missing_or_ambiguous: '+candidate['name'])
            m=found[0];v=np.asarray(m.vertices,float).reshape(-1,3);idx=np.asarray(m.indices,dtype=int)
            if not len(idx) or idx.min()<0 or idx.max()>=len(v):raise ValueError('invalid scene mesh indices')
            used=v[np.unique(idx)]
            if not np.isfinite(used).all():raise ValueError('nonfinite scene mesh')
            lo,hi=used.min(axis=0),used.max(axis=0)
            # AirSim returns UE-axis centimetres relative to its global origin.
            center=np.asarray(candidate['center_cm'])-np.asarray(self.value['spawn_origin_ue_cm'])
            extent=np.asarray(candidate['extent_cm'])
            if np.max(np.abs((lo+hi)/2-center))>2 or np.max(np.abs((hi-lo)/2-extent))>2:
                raise ValueError('scene_ground_geometry_changed: '+candidate['name'])
            verified.append(candidate['name'])
            landing_meshes.append((candidate['name'], m.vertices, m.indices))
        allowed=frozenset(verified)
        observations=[];deadline=time.monotonic()+5
        last_ts=None;stable=0;started=None
        while time.monotonic()<deadline:
            t=time.monotonic();s=client.getMultirotorState(vehicle_name='Drone1');c=client.simGetCollisionInfo(vehicle_name='Drone1')
            api_enabled=client.isApiControlEnabled(vehicle_name='Drone1')
            v=s.kinematics_estimated.linear_velocity;n=c.normal
            values=[v.x_val,v.y_val,v.z_val,n.x_val,n.y_val,n.z_val,c.penetration_depth]
            ok=(all(math.isfinite(x) for x in values) and time.monotonic()-t<=.6 and s.landed_state==0
                and api_enabled is False and c.object_name in verified and type(c.time_stamp) is int and c.time_stamp>0
                and math.sqrt(v.x_val*v.x_val+v.y_val*v.y_val+v.z_val*v.z_val)<=.05
                and math.hypot(n.x_val,n.y_val)<=.2 and n.z_val<=-.9 and 0<=c.penetration_depth<=.02
                and type(s.timestamp) is int and s.timestamp>0 and (last_ts is None or s.timestamp>last_ts))
            if last_ts is not None and s.timestamp<last_ts:raise ValueError('scene_state_timestamp_regressed')
            last_ts=s.timestamp
            stable=stable+1 if ok else 0
            started=(started or time.monotonic()) if ok else None
            observations.append(dict(timestamp_ns=s.timestamp,landed=s.landed_state,ground=c.object_name,valid=ok))
            if stable>=5 and time.monotonic()-started>=1:return dict(goal_xy=goal,ground_names=allowed,observations=observations,bounds=(x0,x1,y0,y1),landing_meshes=landing_meshes)
            time.sleep(.2)
        raise ValueError('scene_ground_not_stably_verified')

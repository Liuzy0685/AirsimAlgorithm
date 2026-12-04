"""Map-bound landing support and bounded, perception-gated landing relocation.

Only meshes already corroborated by SceneMission are eligible support. Render
geometry is used for support geometry, never as proof that a flight corridor is free.
"""
from collections import Counter
import logging
import math
import time
import numpy as np

log = logging.getLogger('scene_landing')


def _inside(p, tri):
    a, b, c = tri[:, :2]
    matrix = np.column_stack((b-a, c-a))
    if abs(np.linalg.det(matrix)) < 1e-9:
        return False
    u, v = np.linalg.solve(matrix, np.asarray(p)-a)
    return u >= -1e-7 and v >= -1e-7 and u+v <= 1+1e-7


def _segment_distance(p, a, b):
    p, a, b = np.asarray(p), np.asarray(a), np.asarray(b)
    d = b-a
    t = np.clip(np.dot(p-a,d)/max(1e-12,np.dot(d,d)),0,1)
    return float(np.linalg.norm(p-a-t*d))


class LandingSurfaces:
    radius = .45  # required full support radius, not a point/AABB membership test

    def __init__(self, meshes):
        self.triangles = {}
        self.bounds = {}
        self.body_offset = None
        for name, vertices, indices in meshes:
            v = np.asarray(vertices,float).reshape(-1,3).copy()
            v /= 100.
            v[:,2] *= -1  # UE-relative centimetres -> local world NED metres
            tri = v[np.asarray(indices,int).reshape(-1,3)]
            if not np.isfinite(tri).all():
                raise ValueError('nonfinite landing surface')
            # Box sides and sloped surfaces cannot support this landing mode.
            flat = tri[np.ptp(tri[:,:,2],axis=1) <= .005]
            self.triangles[name] = flat
            if len(flat):
                self.bounds[name] = (flat[:,:,:2].min(axis=(0,1)),flat[:,:,:2].max(axis=(0,1)))

    def support(self, xy, name=None, radius=None):
        radius = self.radius if radius is None else radius
        if not all(math.isfinite(float(x)) for x in xy):
            return None
        found = []
        for key, triangles in self.triangles.items():
            if name is not None and key != name:
                continue
            if key not in self.bounds:
                continue
            lo,hi = self.bounds[key]
            if not np.all(np.asarray(xy)>=lo+radius) or not np.all(np.asarray(xy)<=hi-radius):
                continue
            hits = [t for t in triangles if _inside(xy,t)]
            if not hits:
                continue
            z = min(float(t[:,2].mean()) for t in hits)
            patch = [t for t in triangles if np.max(np.abs(t[:,2]-z)) <= .005]
            edges = Counter()
            for tri in patch:
                points = [tuple(np.round(p[:2],6)) for p in tri]
                for a,b in zip(points,points[1:]+points[:1]):
                    edges[tuple(sorted((a,b)))] += 1
            if any(count > 2 for count in edges.values()):
                continue
            boundaries = [edge for edge,count in edges.items() if count==1]
            if boundaries and min(_segment_distance(xy,*edge) for edge in boundaries) >= radius:
                found.append((key,z))
        return min(found,key=lambda item:item[1]) if found else None

    def calibrate(self, state, collision):
        support = self.support(state.position_ned_m[:2],collision.object_name)
        if support is None:
            return False
        offset = support[1]-float(state.position_ned_m[2])
        if not math.isfinite(offset) or not .05 <= offset <= 1.:
            return False
        self.body_offset = offset
        return True

    def contact(self, position, name, normal, depth):
        if self.body_offset is None:
            return False
        values = [*position,*normal,depth]
        if not all(math.isfinite(float(v)) for v in values):
            return False
        support = self.support(position[:2],name)
        return bool(support and math.hypot(*normal[:2])<=.2 and normal[2]<=-.9
            and 0<=depth<=.02
            and abs(position[2]-(support[1]-self.body_offset))<=.15)

    def nearest(self, position, clear):
        # Include a 10cm arrival margin in addition to the 45cm support radius.
        xy = tuple(position[:2])
        candidates = [xy]
        for r in (.25,.5,.75,1.,1.25):
            candidates.extend((xy[0]+r*math.cos(a*math.pi/8),xy[1]+r*math.sin(a*math.pi/8)) for a in range(16))
        for point in candidates:
            surface = self.support(point,radius=self.radius+.1)
            if surface and clear(point,surface[1]):
                return point,surface
        return None


class SceneLandingPreparation:
    """Runs only after the city's controller has returned, under its OS lock.

    <=1.25m relocation at <=0.2m/s. Every command checks a fresh, advancing
    LiDAR/state snapshot and full swept-corridor clearance at its RPC boundary.
    Failure keeps the session under manual intervention; no blind land/force disarm.
    """
    def __init__(self, session, surfaces):
        self.session, self.surfaces = session, surfaces
        self.result = dict(status='not_started')

    def __call__(self):
        s = self.session
        if not s._owns_lock or self.surfaces.body_offset is None:
            self.result = dict(status='rejected',reason='landing_authority_or_calibration_missing')
            return False
        from sensors.lidar_reader import LidarReader
        from sensors.state_reader import StateReader
        from control.command_authority import CommandAuthority
        from control.vehicle_command_gateway import VehicleCommandGateway
        from control.velocity_controller import VelocityController
        from transforms.lidar_to_local_ned import sensor_to_local_ned
        from mapping.distance_field import DistanceField
        lidar, reader = LidarReader(s.adapter), StateReader(s.adapter)
        last_scan, last_state = 0, 0
        context = {}

        def observe():
            nonlocal last_scan,last_state
            started = time.monotonic()
            state = reader.read()
            collision = s.client.simGetCollisionInfo(vehicle_name=s.vehicle_name)
            frame = lidar.read()
            pos = tuple(state.position_ned_m)
            if (not frame.frame_valid or state.timestamp<=last_state or frame.raw_timestamp_ns<=last_scan
                    or time.monotonic()-started>.6 or frame.request_started_monotonic_seconds is None
                    or time.monotonic()-frame.request_started_monotonic_seconds>.6
                    or collision.has_collided or collision.time_stamp>s._startup_floor_ts
                    or not all(math.isfinite(v) for v in (*pos,*state.linear_velocity_ned_mps))):
                raise ValueError('landing_perception_or_collision_invalid')
            last_scan,last_state = frame.raw_timestamp_ns,state.timestamp
            pose = frame.sensor_pose
            q = np.array([pose['orientation'][k] for k in ('x','y','z','w')])
            if not .9 <= np.linalg.norm(q) <= 1.1:
                raise ValueError('landing_sensor_pose_invalid')
            points = sensor_to_local_ned(frame.point_cloud_sensor,
                [pose['position'][k] for k in ('x','y','z')],q)
            horizontal = points[np.abs(points[:,2]-pos[2])<=.6,:2]
            field = DistanceField(horizontal.tolist())
            context.update(state=state,position=pos,points=points,field=field,started=started)
            return pos

        def clear(point,z):
            pos = context['position']
            if math.dist(pos[:2],point)>1.3:
                return False
            if context['field'].trajectory_clearances([pos[:2],point])[0] < .9:
                return False
            # Refuse observed obstacles in the descent column above the surface.
            pts = context['points']
            column = np.linalg.norm(pts[:,:2]-np.asarray(point),axis=1)<.55
            return not bool(np.any(column & (pts[:,2]>pos[2]-.3) & (pts[:,2]<z-.2)))

        authority = CommandAuthority()
        owner = 'city-landing-cleanup'
        authority.acquire(s.vehicle_name,owner)
        velocity = VelocityController(s.adapter)
        class Dispatcher:
            def send_velocity_world_ned(inner,vx,vy,vz,*,duration,vehicle_name):
                if (not s._owns_lock or time.monotonic()-context['started']>.6
                        or math.hypot(vx,vy)>.201 or abs(vz)>.101
                        or not clear(target[0],target[1][1])):
                    raise ValueError('landing_dispatch_safety_rejected')
                velocity.send_velocity_world_ned(vx,vy,vz,duration=duration,vehicle_name=vehicle_name)
        gateway = VehicleCommandGateway(authority,dispatcher=Dispatcher())
        try:
            start = observe()
            target = self.surfaces.nearest(start,clear)
            if target is None:
                raise ValueError('no_verified_landing_support_nearby')
            self.result = dict(status='relocating',target_xy=list(target[0]),ground=target[1][0],surface_z=target[1][1])
            log.info('scene_landing_target %s',self.result)
            deadline = time.monotonic()+15.
            time.sleep(.12)
            while time.monotonic()<deadline:
                pos = observe()
                if math.dist(pos[:2],start[:2])>1.4 or abs(pos[2]-start[2])>.2:
                    raise ValueError('landing_relocation_deviation')
                if not clear(target[0],target[1][1]):
                    raise ValueError('landing_corridor_blocked')
                delta = np.asarray(target[0])-np.asarray(pos[:2])
                dist = float(np.linalg.norm(delta))
                if dist<=.06 and math.hypot(*context['state'].linear_velocity_ned_mps[:2])<=.05:
                    if self.surfaces.support(pos[:2]) is None:
                        raise ValueError('landing_arrival_support_lost')
                    self.result['status']='ready'
                    return True
                vector = delta/max(1e-9,dist)*min(.2,dist)
                vz = max(-.1,min(.1,(start[2]-pos[2])*.5))
                if not authority.renew(s.vehicle_name,owner):
                    raise ValueError('landing_authority_expired')
                outcome = gateway.dispatch_velocity(s.vehicle_name,float(vector[0]),float(vector[1]),vz,
                    duration=.2,controller_id=owner)
                if not outcome.dispatched:
                    raise ValueError(outcome.reason)
                time.sleep(.12)
            raise ValueError('landing_relocation_timeout')
        except Exception as exc:
            self.result.update(status='rejected',reason=str(exc))
            log.warning('scene_landing_rejected %s',self.result)
            try:s.client.hoverAsync(vehicle_name=s.vehicle_name).join()
            except Exception:pass
            return False
        finally:
            authority.release(s.vehicle_name,owner)

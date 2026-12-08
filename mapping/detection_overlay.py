"""Bounded observer copy of measured sectors; never grants flight permission."""
import math
from pathlib import Path
from dataclasses import asdict
import numpy as np

MAX_DETECTION_POINTS = 600


def validate_detection(value):
    if not isinstance(value,dict) or value.get('version')!=1 or value.get('source') not in ('controller_perception','ground_preview'):
        raise ValueError('invalid detection source')
    if value.get('flight_authorized') is not False:
        raise ValueError('detection display cannot authorize flight')
    quat=value.get('orientation_xyzw')
    if not isinstance(quat,list) or len(quat)!=4 or any(type(x) not in (float,int) or not math.isfinite(x) for x in quat) or abs(sum(x*x for x in quat)-1)>.01:
        raise ValueError('invalid detection orientation')
    for key in ('warning_distance_m','emergency_distance_m','max_range_m','valid_for_s'):
        x=value.get(key)
        if type(x) not in (float,int) or not math.isfinite(x) or not 0<x<=100:
            raise ValueError('invalid detection limit')
    expected=.6 if value['source']=='controller_perception' else 2.
    if value['valid_for_s']!=expected or value['emergency_distance_m']>value['warning_distance_m']:
        raise ValueError('invalid detection age or thresholds')
    points=value.get('current_points_ned_m')
    if not isinstance(points,list) or len(points)%3 or len(points)>MAX_DETECTION_POINTS*3 or any(type(x) not in (float,int) or not math.isfinite(x) or abs(x)>1e6 for x in points):
        raise ValueError('invalid detection points')
    sectors=value.get('sectors')
    if not isinstance(sectors,list) or len(sectors)>32:
        raise ValueError('invalid detection sectors')
    for s in sectors:
        if not isinstance(s,dict) or not isinstance(s.get('name'),str) or len(s['name'])>64:
            raise ValueError('invalid sector identity')
        for key in ('azimuth_min_rad','azimuth_max_rad','elevation_min_rad','elevation_max_rad'):
            if type(s.get(key)) not in (float,int) or not math.isfinite(s[key]) or abs(s[key])>math.pi+.001:
                raise ValueError('invalid sector angles')
        if type(s.get('has_return')) is not bool or type(s.get('observable')) is not bool or type(s.get('point_count')) is not int or not 0<=s['point_count']<=1000000:
            raise ValueError('invalid sector observation')
        d=s.get('distance_m')
        if s['has_return']:
            if type(d) not in (int,float) or not math.isfinite(d) or not 0<=d<=value['max_range_m']:
                raise ValueError('invalid sector distance')
        elif d is not None:
            raise ValueError('missing returns must remain unknown')
    return value


class DetectionOverlay:
    def __init__(self):
        from perception.perception_config import load_perception_config
        self.config=load_perception_config(str(Path(__file__).resolve().parents[1]/'configs/perception.yaml'))

    def preview(self,frame):
        from perception.pointcloud_filter import filter_pointcloud
        from perception.pointcloud_to_sectors import pointcloud_to_directional_distances
        c=self.config.pointcloud;s=self.config.sectorization
        filtered=filter_pointcloud(frame.point_cloud_sensor,min_range_m=c.min_range_m,max_range_m=c.max_range_m,
            self_exclusion=asdict(c.self_exclusion),voxel_downsample=c.voxel_downsample.enabled,voxel_size_m=c.voxel_downsample.voxel_size_m)
        return pointcloud_to_directional_distances(filtered.filtered_points_sensor,s.sectors,
            default_max_range_m=s.default_max_range_m,default_min_points=s.default_min_points,
            distance_strategy=s.default_distance_strategy,nearest_k=s.nearest_k,percentile=s.percentile,
            frame_valid=filtered.valid,raw_timestamp_ns=frame.raw_timestamp_ns)

    def build(self,frame,world,quat,*,directional=None,source='ground_preview',warning=2.5,emergency=.8):
        # The flight branch uses the already computed controller measurements.
        # Ground preview runs the same filter/sectorizer without any control claim.
        if source=='controller_perception':
            if directional is None or directional.raw_timestamp_ns!=frame.raw_timestamp_ns:
                raise ValueError('controller sectors must match the exported scan')
        elif source=='ground_preview':
            directional=self.preview(frame)
        else:raise ValueError('unknown detection source')
        sectors=[]
        if directional.frame_valid:
            for s in directional.sectors.values():
                distance=float(s.distance_m) if s.has_return and math.isfinite(s.distance_m) else None
                sectors.append(dict(name=s.name,distance_m=distance,has_return=distance is not None,
                    point_count=s.point_count,observable=s.observable_by_fov,
                    azimuth_min_rad=s.azimuth_min_rad,azimuth_max_rad=s.azimuth_max_rad,
                    elevation_min_rad=s.elevation_min_rad,elevation_max_rad=s.elevation_max_rad))
        stride=max(1,math.ceil(len(world)/MAX_DETECTION_POINTS))
        value=dict(version=1,source=source,flight_authorized=False,orientation_xyzw=quat,
            valid_for_s=.6 if source=='controller_perception' else 2.,
            warning_distance_m=warning,emergency_distance_m=emergency,max_range_m=float(directional.max_range_m),
            current_points_ned_m=np.round(world[::stride],3).ravel().tolist(),sectors=sectors,
            semantics='measured_sector_projection_not_free_space_or_flight_clearance')
        return validate_detection(value)

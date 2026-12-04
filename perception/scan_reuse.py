"""Single-entry reuse for a pure, explicitly keyed filter/sector pipeline.

Never skips reader validation or the raw gateway. Repeats keep their first
observation times even on a cache miss. No extra sensor RPC or disk IO.
"""
import copy
from dataclasses import dataclass, replace
import json
import math
import os
import numpy as np

from models.lidar_frame import LidarFrame
from models.directional_distances import DirectionalDistances
from perception.pointcloud_filter import FilterResult


@dataclass
class ReuseResult:
    frame: object
    filtered: object
    distances: object
    rays: object
    received_mono: float
    reused: bool = False


class ScanResultReuse:
    def __init__(self, parameter_key, *, max_points=50000):
        if not callable(parameter_key) or type(max_points) is not int or not 1<=max_points<=50000:
            raise ValueError('need a parameter key and bounded capacity')
        self.parameter_key=parameter_key
        self.max_points=max_points
        self.entry=None
        self.source=None
        self.stamp=None
        self.origin=None
        self.hits=self.computations=self.invalidations=0

    def _clear(self):
        if self.entry is not None:self.invalidations+=1
        self.entry=None

    def invalidate(self):
        self._clear()

    def _key(self, frame):
        points=frame.point_cloud_sensor
        if any(not isinstance(v,str) or not v.strip() or len(v)>128
               for v in (frame.vehicle_name,frame.lidar_name)):return None
        pose=frame.sensor_pose
        try:
            values=[pose['position'][k] for k in ('x','y','z')]+[pose['orientation'][k] for k in ('x','y','z','w')]
            if (not all(type(v) in (int,float) and math.isfinite(v) for v in values)
                    or abs(sum(v*v for v in values[3:])-1.)>.01):return None
        except (TypeError,KeyError):return None
        if (not isinstance(points,np.ndarray) or points.ndim!=2 or points.shape[1]!=3
                or not points.flags.c_contiguous or points.dtype not in (np.dtype('float32'),np.dtype('float64'))
                or len(points)>self.max_points or type(frame.point_count) is not int or frame.point_count!=len(points)
                or frame.invalid_reason is not None
                or not np.isfinite(points).all()):
            return None
        try:
            pose=json.dumps(frame.sensor_pose,sort_keys=True,allow_nan=False,separators=(',',':'))
            params=json.dumps(self.parameter_key(),sort_keys=True,allow_nan=False,separators=(',',':'))
        except Exception:return None
        if len(pose)>2048 or len(params)>32768:return None
        return (frame.vehicle_name,frame.lidar_name,frame.raw_timestamp_ns,pose,params,points.shape,points.dtype.str)

    def process(self, frame, received_mono, perceive):
        if not isinstance(frame,LidarFrame) or not frame.frame_valid:
            self._clear()
            self.computations+=1
            fr,dd,rays=perceive(frame)
            return ReuseResult(frame,fr,dd,rays,received_mono)
        source=(frame.vehicle_name,frame.lidar_name)
        times=(frame.request_started_monotonic_seconds,frame.received_monotonic_seconds,received_mono)
        if (not all(type(v) in (int,float) and math.isfinite(v) for v in times)
                or not 0<=times[0]<=times[1]<=times[2]):
            self._clear()
            invalid=replace(frame,frame_valid=False,invalid_reason='invalid_perception_scan_timing',
                            point_cloud_sensor=np.empty((0,3)),point_count=0)
            return ReuseResult(invalid,None,None,None,received_mono)
        if type(frame.raw_timestamp_ns) is not int or frame.raw_timestamp_ns<0:
            self._clear()
            invalid=replace(frame,frame_valid=False,invalid_reason='invalid_perception_scan_timestamp',
                            point_cloud_sensor=np.empty((0,3)),point_count=0)
            return ReuseResult(invalid,None,None,None,received_mono)
        if source==self.source and self.stamp is not None and frame.raw_timestamp_ns<self.stamp:
            self._clear()
            invalid=replace(frame,frame_valid=False,invalid_reason='perception_scan_timestamp_regressed',
                            point_cloud_sensor=np.empty((0,3)),point_count=0)
            return ReuseResult(invalid,None,None,None,received_mono)
        if source!=self.source or frame.raw_timestamp_ns!=self.stamp:
            self._clear()
            self.source=source;self.stamp=frame.raw_timestamp_ns
            self.origin=(received_mono,frame.received_monotonic_seconds,frame.request_started_monotonic_seconds)
        origin_mono,origin_received,origin_requested=self.origin
        # This frame represents the original scan, not the latest repeated RPC.
        source_frame=replace(frame,received_monotonic_seconds=origin_received,
                             request_started_monotonic_seconds=origin_requested)
        key=self._key(frame)
        if (key is not None and self.entry is not None and key==self.entry[0]
                and np.array_equal(frame.point_cloud_sensor.view(np.uint8),self.entry[1].view(np.uint8))):
            self.hits+=1
            result=copy.deepcopy(self.entry[2]);result.reused=True
            return result
        self._clear()
        self.computations+=1
        try:fr,dd,rays=perceive(frame)
        except Exception:
            self._clear()
            raise
        result=ReuseResult(source_frame,fr,dd,rays,origin_mono)
        if (key is not None and isinstance(fr,FilterResult) and fr.valid
                and isinstance(dd,DirectionalDistances) and dd.frame_valid and dd.fov_compatible
                and isinstance(rays,dict) and len(rays)<=64
                and isinstance(fr.filtered_points_sensor,np.ndarray)
                and len(fr.filtered_points_sensor)<=self.max_points):
            self.entry=(key,frame.point_cloud_sensor.copy(),copy.deepcopy(result))
        return result


def optional_scan_reuse(parameter_key):
    return ScanResultReuse(parameter_key) if os.environ.get('UAV_PERCEPTION_REUSE')=='1' else None

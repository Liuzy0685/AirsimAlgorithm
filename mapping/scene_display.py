"""Optional, bounded export of existing city LiDAR frames; no simulator calls."""
import math,time
import numpy as np
from mapping.pointcloud_stream import MAX_SCAN_POINTS
from transforms.lidar_to_local_ned import sensor_to_local_ned

class SceneScanExport:
    def __init__(self,writer,*,clock=time.monotonic):
        self.writer=writer;self.clock=clock;self.last_at=-math.inf;self.stamp=-1
        from mapping.detection_overlay import DetectionOverlay
        try:self.detection=DetectionOverlay()
        except Exception:self.detection=None
    def submit(self,frame,*,directional=None,source='ground_preview',warning=2.5,emergency=.8):
        try:
            now=self.clock()
            if not frame.frame_valid or now-self.last_at<.5 or frame.raw_timestamp_ns<=self.stamp:return False
            started=frame.request_started_monotonic_seconds
            if type(started) not in (int,float) or not 0<=now-started<=2:return False
            pose=frame.sensor_pose;p=pose['position'];q=pose['orientation']
            origin=[p[k] for k in ('x','y','z')];quat=[q[k] for k in ('x','y','z','w')]
            if abs(sum(v*v for v in quat)-1)>.01:return False
            points=frame.point_cloud_sensor
            stride=max(1,math.ceil(len(points)/MAX_SCAN_POINTS))
            world=sensor_to_local_ned(points[::stride],origin,quat)
            if not len(world):return False
            self.last_at=now;self.stamp=frame.raw_timestamp_ns
            try:
                detection=None if self.detection is None else self.detection.build(frame,world,quat,directional=directional,source=source,warning=warning,emergency=emergency)
            except Exception:
                detection=None  # Missing diagnostics cannot stop mapping or flight.
            if detection is None:return self.writer.submit(world,origin,frame.raw_timestamp_ns,now-started)
            return self.writer.submit(world,origin,frame.raw_timestamp_ns,now-started,detection=detection)
        except Exception:return False
    def close(self):
        try:self.writer.close()
        except Exception:pass

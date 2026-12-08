"""Bounded, display-only point clouds. No AirSim or flight-control dependency."""
from __future__ import annotations

from dataclasses import dataclass
from collections import OrderedDict
import json
import logging
import math
import os
from pathlib import Path
import struct
import threading
import time
import uuid

import numpy as np

MAX_SCAN_POINTS = 4000
MAX_LINE_BYTES = 512_000
MAX_MAP_POINTS = 24000


def validate_scan(value):
    """Validate a world-NED scan from a local recording/spool; never infer free space."""
    if not isinstance(value, dict) or value.get('type') != 'mapping.scan' or value.get('version') != 1:
        raise ValueError('unsupported mapping scan')
    if value.get('frame') != 'world_ned' or value.get('source_kind') not in ('live', 'synthetic'):
        raise ValueError('scan requires explicit world_ned and source_kind')
    for key in ('stream_id', 'vehicle_name'):
        if not isinstance(value.get(key), str) or not 0 < len(value[key]) <= 128:
            raise ValueError(f'invalid {key}')
    for key in ('sequence', 'captured_unix_ms'):
        if type(value.get(key)) is not int or value[key] < 0:
            raise ValueError(f'invalid {key}')
    stamp = value.get('sim_timestamp_ns')
    if not isinstance(stamp, str) or not stamp.isascii() or not stamp.isdigit() or len(stamp) > 20:
        raise ValueError('simulation timestamp must be a decimal string')
    origin = np.asarray(value.get('origin_ned_m'), dtype=np.float64)
    flat = value.get('points_ned_m')
    if not isinstance(flat, list) or len(flat) % 3 or len(flat) > MAX_SCAN_POINTS * 3:
        raise ValueError('invalid or oversized point array')
    points = np.asarray(flat, dtype=np.float32).reshape(-1, 3)
    if (origin.shape != (3,) or not np.isfinite(origin).all() or not np.isfinite(points).all()
            or np.abs(origin).max() > 1e6 or (points.size and np.abs(points).max() > 1e6)):
        raise ValueError('invalid point geometry')
    if 'detection' in value:
        from mapping.detection_overlay import validate_detection
        validate_detection(value['detection'])
    return points, origin


class LocalPointMap:
    """Rolling display surface samples, not an occupancy or collision map."""
    def __init__(self, *, voxel_m=.2, radius_m=20., max_points=MAX_MAP_POINTS, retention_s=20.):
        if not (.05 <= voxel_m <= 2. and 1 <= radius_m <= 100 and 1 <= max_points <= MAX_MAP_POINTS
                and 0 < retention_s <= 300):
            raise ValueError('invalid local map limits')
        self.voxel_m, self.radius_m = voxel_m, radius_m
        self.max_points, self.retention_s = int(max_points), retention_s
        self.reset()

    def reset(self):
        self.voxels = OrderedDict()
        self.stream_id = None
        self.sequence = -1
        self.sim_timestamp = -1
        self.trail = []

    def accept(self, scan, now):
        points, origin = validate_scan(scan)
        stamp = int(scan['sim_timestamp_ns'])
        if scan['stream_id'] != self.stream_id:
            self.reset()
            self.stream_id = scan['stream_id']
        if scan['sequence'] <= self.sequence or stamp <= self.sim_timestamp:
            return False
        self.sequence, self.sim_timestamp = scan['sequence'], stamp
        # Ground surfaces stay visible. Nearby moving returns expire; there is no claim
        # that an unobserved voxel is free or that all dynamic objects are classified.
        if self.voxels:
            items=list(self.voxels.items())
            positions=np.asarray([item[0] for _,item in items])
            ages=now-np.asarray([item[1] for _,item in items])
            keep=(ages<=self.retention_s)&(np.linalg.norm(positions-origin,axis=1)<=self.radius_m)
            self.voxels=OrderedDict(item for item,valid in zip(items,keep) if valid)
        points = points[np.linalg.norm(points - origin, axis=1) <= self.radius_m]
        keys = np.floor(points / self.voxel_m).astype(np.int64)
        _, unique = np.unique(keys, axis=0, return_index=True)
        for index in unique:
            key = tuple(keys[index])
            self.voxels.pop(key, None)
            self.voxels[key] = (points[index], now)
        while len(self.voxels) > self.max_points:
            self.voxels.popitem(last=False)
        if not self.trail or np.linalg.norm(origin - self.trail[-1]) > .1:
            self.trail.append(origin.tolist())
            self.trail = self.trail[-256:]
        return True

    def points(self):
        return np.asarray([p for p, _ in self.voxels.values()], dtype='<f4').reshape(-1, 3)


def encode_snapshot(metadata, points):
    """uint32 little-endian JSON length, UTF-8 metadata, then float32 XYZ triples."""
    points = np.asarray(points, dtype='<f4').reshape(-1, 3)
    if len(points) > MAX_MAP_POINTS or not np.isfinite(points).all():
        raise ValueError('invalid snapshot points')
    header = json.dumps(dict(metadata, type='mapping.snapshot', version=1, frame='world_ned',
                             encoding='float32-le-xyz', point_count=len(points)),
                        ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode('utf-8')
    if len(header) > 65536:
        raise ValueError('oversized snapshot metadata')
    return struct.pack('<I', len(header)) + header + points.tobytes()


class ScanSpoolWriter:
    """One pending display copy; all serialization and filesystem work is in a daemon.

    This is opt-in. A failed writer never propagates into flight control. Sampling
    and one <=48KB copy still have a measurable control-thread cost, not zero cost.
    """
    def __init__(self, directory, vehicle, *, clock=time.monotonic, interval_s=.5):
        self.path = Path(directory) / f'{vehicle}.scan.json'
        self.vehicle, self.clock, self.interval_s = vehicle, clock, interval_s
        self.stream_id = uuid.uuid4().hex
        self.sequence, self.last_at = 0, -math.inf
        self.pending = None
        self.lock = threading.Lock()
        self.event, self.closed = threading.Event(), threading.Event()
        self.errors, self.dropped = 0, 0
        self.thread = threading.Thread(target=self._run, name='mapping-spool', daemon=True)
        self.thread.start()

    def submit(self, points, origin, sim_timestamp_ns, request_age_s, *, detection=None):
        try:
            now = self.clock()
            if self.closed.is_set() or now - self.last_at < self.interval_s:
                return False
            self.last_at = now
            # Charge age from original RPC request; exporting never refreshes a scan.
            if not math.isfinite(request_age_s) or not 0 <= request_age_s <= 2.:
                return False
            stride = max(1, math.ceil(len(points) / MAX_SCAN_POINTS))
            copied = np.asarray(points[::stride], dtype=np.float32).copy()
            scan = dict(type='mapping.scan', version=1, frame='world_ned', source_kind='live',
                        stream_id=self.stream_id, vehicle_name=self.vehicle, sequence=self.sequence,
                        sim_timestamp_ns=str(sim_timestamp_ns), origin_ned_m=list(origin),
                        captured_unix_ms=int((time.time() - request_age_s) * 1000),
                        export_enqueued_unix_ms=int(time.time()*1000),
                        points_ned_m=copied)
            self.sequence += 1
            if detection is not None:
                from mapping.detection_overlay import validate_detection
                validate_detection(detection)
                # Detach caller-owned lists before the asynchronous writer uses them.
                import copy
                scan['detection']=copy.deepcopy(detection)
            if not self.lock.acquire(blocking=False):
                self.dropped += 1
                return False
            try:
                if self.pending is not None:
                    self.dropped += 1
                self.pending = scan
            finally:
                self.lock.release()
            self.event.set()
            return True
        except Exception:
            self.errors += 1
            return False

    def _run(self):
        while not self.closed.is_set():
            self.event.wait(.5)
            self.event.clear()
            with self.lock:
                item, self.pending = self.pending, None
            if item is None:
                continue
            try:
                item['points_ned_m'] = item['points_ned_m'].ravel().tolist()
                validate_scan(item)
                item['spool_publish_started_unix_ms']=int(time.time()*1000)
                raw = json.dumps(item, separators=(',', ':'), allow_nan=False).encode('utf-8')
                if len(raw) > MAX_LINE_BYTES:
                    raise ValueError('scan exceeds spool limit')
                self.path.parent.mkdir(parents=True, exist_ok=True)
                temp = self.path.with_suffix(f'.{self.stream_id}.tmp')
                temp.write_bytes(raw)
                os.replace(temp, self.path)
            except Exception as exc:
                self.errors += 1
                if self.errors == 1 or self.errors % 100 == 0:
                    logging.getLogger('mapping').warning('Display export failed (%s); flight scan remains unchanged', type(exc).__name__)

    def close(self):
        self.closed.set()
        self.event.set()
        self.thread.join(timeout=.1)


def optional_spool_writer(vehicle):
    directory = os.environ.get('UAV_MAPPING_SPOOL')
    if not directory or vehicle != os.environ.get('UAV_MAPPING_VEHICLE', 'Drone1'):
        return None
    try:
        return ScanSpoolWriter(directory, vehicle)
    except Exception:
        return None

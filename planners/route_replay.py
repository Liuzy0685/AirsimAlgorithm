"""Bounded, JSON-only snapshots for causal shadow-planner replay.

Capture runs in the map owner's process before integrating the current scan.
The versioned codec deliberately records that owner's private map/field state
in one place. Restoring creates new objects; it never mutates a running map.
"""
from dataclasses import asdict
import gzip
import copy
import hashlib
import json
import math
from pathlib import Path
import time

from mapping.distance_field import DistanceField
from mapping.occupancy_grid import OccupancyGridMap, OccupancyGridParams, FREE
from planners.route_preview import evaluate_preview_route
from planners.route_time_shadow import compare_local_routes

SCHEMA = 'route_shadow_replay_v1'
MAX_CELLS, MAX_POINTS, MAX_BYTES = 16384, 8192, 4 * 1024 * 1024


def source_hashes():
    root = Path(__file__).resolve().parents[1]
    files = ['planners/route_preview.py', 'planners/route_time_shadow.py',
             'mapping/distance_field.py', 'mapping/occupancy_grid.py',
             'planners/process_workers.py', 'planners/route_replay.py']
    result = {}
    for name in files:
        try:
            result[name] = hashlib.sha256((root/name).read_bytes()).hexdigest()
        except OSError:
            result[name] = 'unavailable'
    return result


def make_snapshot(req, result, shadow, grid, field, limits, hashes=None):
    """Copy exact pre-write state; decline rather than truncate missing cells."""
    if len(grid._log_odds) > MAX_CELLS or field.obstacle_count > MAX_POINTS:
        raise ValueError('snapshot_size_limit')
    guide = getattr(result, 'route_guidance', None)
    if guide is None or not guide.valid:
        raise ValueError('guidance_unavailable')
    selected = getattr(result, 'selected', None)
    production = None
    if selected is not None:
        speed = getattr(result, 'speed_limit_mps', None)
        production = dict(family=selected.family,
            points=[list(p) for p in selected.points], curvature=selected.curvature,
            is_reverse=selected.is_reverse,
            speed_limit_mps=speed if speed is not None and math.isfinite(speed) else None,
            meaning='selected_plan_only_not_a_fully_flown_trajectory')
    request = {name: copy.deepcopy(req.get(name)) for name in ('request_id','drone_position_ned',
        'yaw_rad','goal_xy','global_path','global_path_version','speed_mps','velocity_xy',
        'acceleration_xy','state_timestamp','state_received_monotonic_seconds')}
    data = dict(schema=SCHEMA, coordinate_frame='world_ned_xy', read_before_write=True,
        request=request, guidance=asdict(guide), limits=dict(limits),
        map=dict(params=asdict(grid.params),origin=grid._origin,version=grid.version,
            cells=[[i,j,float(value)] for (i,j),value in grid._log_odds.items()]),
        field_points=[list(p) for p in field._obstacles], runtime_shadow=copy.deepcopy(shadow),
        production_selected=production, source_sha256=hashes or source_hashes())
    # Validate serialization before any file replacement; prohibit NaN/Inf.
    encoded = json.dumps(data, allow_nan=False, separators=(',', ':')).encode('utf-8')
    if len(encoded) > MAX_BYTES:
        raise ValueError('snapshot_size_limit')
    return data,encoded


def restore_snapshot(data):
    if data.get('schema') != SCHEMA or data.get('read_before_write') is not True:
        raise ValueError('unsupported_snapshot')
    acceleration = data.get('request', {}).get('acceleration_xy')
    if acceleration is not None and (not isinstance(acceleration,(list,tuple))
            or len(acceleration) != 2
            or not all(type(v) in (int,float) and math.isfinite(v) for v in acceleration)):
        raise ValueError('invalid_acceleration_context')
    state = data['map']
    cells, points = state['cells'], data['field_points']
    if len(cells) > MAX_CELLS or len(points) > MAX_POINTS:
        raise ValueError('snapshot_size_limit')
    params = OccupancyGridParams(**state['params'])
    numeric = [v for v in asdict(params).values() if type(v) in (int,float)]
    if (not all(math.isfinite(v) for v in numeric)
            or not .05 <= params.resolution_m <= 5
            or not 1 <= params.map_radius_m <= 10000):
        raise ValueError('invalid_map_parameters')
    grid = OccupancyGridMap(params)
    origin = state['origin']
    if origin is not None:
        if len(origin) != 2 or not all(math.isfinite(v) for v in origin):
            raise ValueError('invalid_map_origin')
        grid._origin = tuple(origin)
    if cells and origin is None:
        raise ValueError('cells_without_origin')
    half = round(params.map_radius_m/params.resolution_m)
    for row in cells:
        if (len(row) != 3 or any(type(v) is not int or abs(v) > half for v in row[:2])
                or not math.isfinite(row[2]) or not -6 <= row[2] <= 6):
            raise ValueError('invalid_map_cell')
        key = tuple(row[:2])
        if key in grid._log_odds:
            raise ValueError('duplicate_map_cell')
        grid._log_odds[key] = row[2]
    grid.version = int(state['version'])
    if any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in points):
        raise ValueError('invalid_field_points')
    return grid,DistanceField(points)


def read_snapshot(path):
    path = Path(path)
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path,'rb') as stream:
        payload = stream.read(MAX_BYTES+1)
    if len(payload) > MAX_BYTES:
        raise ValueError('snapshot_size_limit')
    data = json.loads(payload)
    restore_snapshot(data)  # Validate before exposing it to a replay caller.
    return data


def replay_snapshot(data, functional=True):
    """Functional replay removes the deadline, but measures real elapsed time.

    The runtime clock/budget decision is retained separately. Functional timing
    must never be presented as proof that a result fits the flight budget.
    """
    grid,field = restore_snapshot(data)
    req,limits = data['request'],dict(data['limits'])
    start = req['drone_position_ned'][:2]
    known = lambda x,y: grid.state_at(x,y) == FREE
    began = time.perf_counter()
    report = compare_local_routes(start,data['guidance']['target_xy'],req['yaw_rad'],
        field,known,reference_route=req['global_path'],
        progress_m=data['guidance']['progress_m'],initial_speed=req['speed_mps'],
        clock=(lambda: 0.) if functional else time.perf_counter,**limits)
    elapsed = (time.perf_counter()-began)*1000
    if functional:
        report.pop('compute_ms',None)
    # Evaluate ALL proposals diagnostically even when the raw reference failed.
    # This tests whether baseline construction itself hid a feasible smoother.
    alternatives = {}
    for name,route in report.get('routes',{}).items():
        estimate,motion = evaluate_preview_route(route,field,known,
            hard_clearance=limits['hard_clearance'],max_speed=limits['max_speed'],
            braking_accel=limits['braking_accel'],lateral_accel=limits['lateral_accel'],
            initial_speed=req['speed_mps'],yaw=req['yaw_rad'])
        alternatives[name] = dict(complete=estimate.complete,reason=estimate.reason,
            time_s=estimate.estimated_time_s,motion=motion)
    baseline = data.get('production_selected')
    production_check = None
    if baseline and len(baseline['points']) >= 2:
        estimate,motion = evaluate_preview_route(baseline['points'],field,known,
            hard_clearance=limits['hard_clearance'],max_speed=limits['max_speed'],
            braking_accel=limits['braking_accel'],lateral_accel=limits['lateral_accel'],
            initial_speed=req['speed_mps'],yaw=req['yaw_rad'])
        production_check = dict(complete=estimate.complete,reason=estimate.reason,
            motion=motion,comparison='different_endpoint_no_time_saving_comparison')
        velocity = req.get('velocity_xy')
        points = baseline['points']
        if velocity and math.hypot(*velocity) > .1:
            a,b = points[0],points[1]
            direction = math.atan2(b[1]-a[1],b[0]-a[0])
            heading = math.atan2(velocity[1],velocity[0])
            production_check['initial_velocity_heading_error_rad'] = abs(math.atan2(
                math.sin(direction-heading),math.cos(direction-heading)))
    return dict(schema=SCHEMA,functional=functional,deadline_disabled=functional,
        wall_compute_ms=elapsed,comparison=report,counterfactuals=alternatives,
        counterfactuals_deadline_disabled=True,
        production_selected_screen=production_check,
        runtime_status=data['runtime_shadow']['status'],
        source_code_changed=data['source_sha256'] != source_hashes(),
        limitation='Diagnostic replay only; selected plan is not measured full-path flight')


class RouteReplayRecorder:
    """At most eight bounded snapshots, at least three seconds apart."""

    def __init__(self, log_file, clock=time.perf_counter):
        self.log_file = Path(log_file) if log_file else None
        self.clock,self.last = clock,-float('inf')
        self.seen,self.count,self.anchor = set(),0,None
        self.hashes = source_hashes()

    def capture(self, req, result, shadow, grid, field, limits):
        now = self.clock()
        guide = getattr(result,'route_guidance',None)
        if (self.log_file is None or self.count >= 8 or now-self.last < 3
                or guide is None or not guide.valid):
            return None
        kind = shadow['status']
        winner = shadow.get('recommended') or ''
        if kind == 'compared':
            kind = 'offset' if winner.startswith(('left_','right_')) else 'compared'
        position = tuple(req['drone_position_ned'][:2])
        if kind in self.seen:
            if self.anchor is not None and math.dist(position,self.anchor) >= 20:
                kind = f'progress_{self.count}'
            else:
                return None
        self.last = now
        began = time.perf_counter()
        try:
            _,encoded = make_snapshot(req,result,shadow,grid,field,limits,self.hashes)
            self.count += 1
            path = self.log_file.with_name(f'{self.log_file.stem}_route_replay_{self.count:02d}.json.gz')
            if path.exists():
                raise FileExistsError('snapshot_already_exists')
            temporary = path.with_suffix(path.suffix+'.tmp')
            temporary.write_bytes(gzip.compress(encoded,compresslevel=1,mtime=0))
            temporary.replace(path)
            self.seen.add(kind)
            self.anchor = position
            return dict(status='saved',kind=kind,file=path.name,bytes=len(encoded),
                        capture_ms=(time.perf_counter()-began)*1000)
        except Exception as exc:
            return dict(status='capture_failed',error_type=type(exc).__name__,
                        capture_ms=(time.perf_counter()-began)*1000)

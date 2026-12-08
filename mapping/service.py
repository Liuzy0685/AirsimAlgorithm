"""Read-only mapping transport over the existing dashboard's HTTP origin."""
from __future__ import annotations

import asyncio
import json
from pathlib import Path
import time
import uuid
import math
import re
from collections import deque

from aiohttp import web, WSMsgType

from mapping.pointcloud_stream import (LocalPointMap, MAX_LINE_BYTES,
                                       encode_snapshot, validate_scan)

MAPPING_KEY = web.AppKey('mapping_hub', object)


class MappingHub:
    def __init__(self, *, replay=None, spool=None, loop=False, record=None):
        if replay and spool:
            raise ValueError('select replay or live spool')
        if loop and not replay:
            raise ValueError('loop requires replay')
        if record and not spool:
            raise ValueError('recording requires live spool')
        self.replay = Path(replay) if replay else None
        self.spool = Path(spool) if spool else None
        self.loop = loop
        self.record_path = Path(record) if record else None
        self.map = LocalPointMap()
        self.session = uuid.uuid4().hex
        self.revision = 0
        self.packet = None
        self.last_update = None
        self.last_capture_ms = None
        self.state = 'WAITING' if (replay or spool) else 'DISABLED'
        self.mode = 'replay' if replay else 'live' if spool else 'disabled'
        self.error = ''
        self.source_kind = None
        self.clients = 0
        self.recording = None
        self.recorded_scans = 0
        self.record_error = ''
        self.render_reports = {}
        self._wakes = set()
        self._sockets = set()
        self.processing = {}
        self.spool_reads = 0

    def status(self):
        age = None if self.last_update is None else max(0., time.monotonic() - self.last_update)
        state = self.state
        if self.mode == 'live' and state == 'LIVE' and (
                age is None or age > 2 or self.last_capture_ms is None
                or not 0 <= time.time() * 1000 - self.last_capture_ms <= 2000):
            state = 'STALE'
        return dict(type='mapping.status', version=1, mode=self.mode, state=state,
                    session_id=self.session, revision=self.revision, source_kind=self.source_kind,
                    age_s=age, capture_unix_ms=self.last_capture_ms,
                    point_count=len(self.map.voxels), error=self.error,
                    recording_scans=self.recorded_scans, recording_error=self.record_error,
                    processing=self.processing,spool_reads=self.spool_reads,
                    flight_authorized=False)

    def _accept(self, scan):
        processing_started=time.perf_counter()
        validate_scan(scan)
        # Replay age is explicitly source time, never presented as fresh live data.
        if self.mode == 'live':
            age_ms = time.time() * 1000 - scan['captured_unix_ms']
            if not 0 <= age_ms <= 2000:
                self.state = 'STALE'
                return
            if scan['source_kind'] != 'live':
                raise ValueError('synthetic scans cannot enter live mode')
        source_time = int(scan['sim_timestamp_ns']) / 1e9
        if not self.map.accept(scan, source_time):
            return
        self.last_capture_ms = scan['captured_unix_ms']
        map_ms=(time.perf_counter()-processing_started)*1000
        self.revision += 1
        self.source_kind = scan['source_kind']
        self.last_update = time.monotonic()
        self.state = 'REPLAY' if self.mode == 'replay' else 'LIVE'
        self.error = ''
        self.packet = encode_snapshot(dict(session_id=self.session, revision=self.revision,
            stream_id=scan['stream_id'], source_sequence=scan['sequence'], mode=self.mode,
            source_kind=self.source_kind, vehicle_name=scan['vehicle_name'],
            sim_timestamp_ns=scan['sim_timestamp_ns'], captured_unix_ms=self.last_capture_ms,
            origin_ned_m=scan['origin_ned_m'], scan_trail_ned_m=self.map.trail,
            voxel_m=self.map.voxel_m, radius_m=self.map.radius_m,
            map_ready_unix_ms=int(time.time()*1000),
            timing=dict(map_process_ms=map_ms,**scan.get('_display_read_timing',{})),
            coverage='partial_observed_surface_not_occupancy', flight_authorized=False,
            **({'detection':scan['detection']} if 'detection' in scan else {})), self.map.points())
        self.processing=dict(map_process_ms=map_ms,
            prepare_total_ms=(time.perf_counter()-processing_started)*1000,
            **scan.get('_display_read_timing',{}))
        if self.recording:
            try:
                self.recording.write(json.dumps(scan, separators=(',', ':'), allow_nan=False) + '\n')
                self.recording.flush()
                self.recorded_scans += 1
            except OSError as exc:
                self.record_error = f'{type(exc).__name__}: recording stopped'
                self.recording.close()
                self.recording = None

    def _read_spool(self):
        started=time.perf_counter();read_started_ms=time.time()*1000
        if self.spool.stat().st_size > MAX_LINE_BYTES:
            raise ValueError('spool exceeds scan size limit')
        with self.spool.open('rb') as stream:
            raw = stream.read(MAX_LINE_BYTES + 1)
        if len(raw) > MAX_LINE_BYTES:
            raise ValueError('spool exceeds scan size limit')
        value=json.loads(raw)
        self.spool_reads+=1
        value['_display_read_timing']=dict(spool_read_ms=(time.perf_counter()-started)*1000,
            source_to_read_ms=max(0,read_started_ms-value['captured_unix_ms']))
        enqueued=value.get('export_enqueued_unix_ms')
        published=value.get('spool_publish_started_unix_ms')
        if type(enqueued) in (int,float) and type(published) in (int,float):
            value['_display_read_timing'].update(export_queue_ms=max(0,published-enqueued),
                publish_to_read_ms=max(0,read_started_ms-published))
        return value

    async def _live_loop(self):
        previous=None
        while True:
            try:
                stat=await asyncio.to_thread(self.spool.stat)
                fingerprint=(stat.st_mtime_ns,stat.st_size,stat.st_ino)
                if fingerprint!=previous:
                    previous=fingerprint
                    scan = await asyncio.to_thread(self._read_spool)
                    await self._apply_scan(scan)
            except (OSError, ValueError, TypeError, OverflowError) as exc:
                self.error = f'{type(exc).__name__}: {str(exc)[:140]}'
                self.state = 'ERROR' if self.spool.exists() else 'WAITING'
            await asyncio.sleep(.05)

    async def _replay_loop(self):
        try:
            while True:
                count = 0
                # Reading is bounded per line; no unbounded history is loaded in RAM.
                with self.replay.open('rb') as stream:
                    while True:
                        raw = await asyncio.to_thread(stream.readline, MAX_LINE_BYTES + 1)
                        if not raw:
                            break
                        if len(raw) > MAX_LINE_BYTES:
                            raise ValueError('recording line exceeds scan size limit')
                        scan = json.loads(raw)
                        validate_scan(scan)
                        await self._apply_scan(scan)
                        count += 1
                        await asyncio.sleep(.5)
                if not count:
                    raise ValueError('empty recording')
                if not self.loop:
                    self.state = 'REPLAY_COMPLETE'
                    return
                self.map.reset()
                self.session = uuid.uuid4().hex
                self.packet = None
        except (OSError, ValueError, TypeError, OverflowError) as exc:
            self.error = f'{type(exc).__name__}: {str(exc)[:140]}'
            self.state = 'ERROR'

    async def _apply_scan(self, scan):
        # Finish bounded in-flight work before closing the recording on shutdown.
        before=self.packet
        job = asyncio.create_task(asyncio.to_thread(self._accept, scan))
        try:
            await asyncio.shield(job)
        except asyncio.CancelledError:
            await job
            raise
        if self.packet is not before:
            for event in tuple(self._wakes):event.set()

    async def start(self, _app):
        self.tasks = []
        if self.record_path:
            self.record_path.parent.mkdir(parents=True, exist_ok=True)
            self.recording = self.record_path.open('x', encoding='utf-8', newline='\n')
        if self.replay:
            self.tasks.append(asyncio.create_task(self._replay_loop()))
        elif self.spool:
            self.tasks.append(asyncio.create_task(self._live_loop()))

    async def stop(self, _app):
        for task in self.tasks:
            task.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)
        # All to_thread jobs are bounded local file/geometry operations. The running
        # worker may finish during shutdown; shutdown never sends any flight command.
        if self.recording:
            self.recording.close()
            self.recording = None

    async def shutdown_sockets(self,_app):
        if self._sockets:
            try:
                await asyncio.wait_for(asyncio.gather(*(socket.close(code=1001) for socket in tuple(self._sockets)),
                    return_exceptions=True),timeout=2.)
            except asyncio.TimeoutError:
                pass

    async def websocket(self, request):
        origin = request.headers.get('Origin')
        if origin and origin != f'{request.scheme}://{request.host}':
            raise web.HTTPForbidden(text='mapping subscriptions require same origin')
        if self.clients >= 8:
            raise web.HTTPServiceUnavailable(text='mapping subscriber limit reached')
        socket = web.WebSocketResponse(heartbeat=15, max_msg_size=1024)
        await socket.prepare(request)
        self.clients += 1
        self._sockets.add(socket)
        wake=asyncio.Event();self._wakes.add(wake)
        async def receive():
            try:
                async for _ in socket:
                    pass
            finally:wake.set()
        receiver=asyncio.create_task(receive())
        last = None
        status_at=-math.inf
        try:
            while not socket.closed and not receiver.done():
                # Each subscriber has its own bounded send wait. Slow subscribers
                # cannot block ingestion or build an application-level frame queue.
                now=time.monotonic()
                if now-status_at>=1.:
                    await asyncio.wait_for(socket.send_json(self.status()), timeout=1.)
                    status_at=now
                packet = self.packet
                if packet is not None and packet is not last:
                    await asyncio.wait_for(socket.send_bytes(packet), timeout=1.)
                    last = packet
                wake.clear()
                if self.packet is not last and self.packet is not None:continue
                try:await asyncio.wait_for(wake.wait(),timeout=1.)
                except asyncio.TimeoutError:pass
        except (ConnectionError, asyncio.TimeoutError):
            pass
        finally:
            self.clients -= 1
            self._wakes.discard(wake);self._sockets.discard(socket)
            receiver.cancel()
            await asyncio.gather(receiver,return_exceptions=True)
            await socket.close()
        return socket


def attach_mapping(app, hub):
    app[MAPPING_KEY] = hub

    async def status(_request):
        return web.json_response(hub.status())

    def expire_reports():
        now=time.monotonic()
        hub.render_reports={k:v for k,v in hub.render_reports.items() if now-v['received_at']<=15.}

    async def render_report(request):
        # Normal application diagnostics, no remote browser control or flight writes.
        if request.headers.get('Origin') != f'{request.scheme}://{request.host}':
            raise web.HTTPForbidden(text='render reports require same origin')
        if request.content_length is None or request.content_length>4096:
            raise web.HTTPRequestEntityTooLarge(max_size=4096,actual_size=request.content_length or 4097)
        try:
            value=await request.json()
            client_id=value['client_id']
            if not isinstance(client_id,str) or not re.fullmatch(r'[a-zA-Z0-9-]{8,64}',client_id):
                raise ValueError('invalid client id')
            if value.get('session_id')!=hub.session or value.get('mode')!=hub.mode:
                raise web.HTTPConflict(text='mapping session changed')
            fields={}
            for name,maximum in (('fps',360),('rendered_frames',10000),('point_count',24000),
                                 ('render_calls',1024),('revision',hub.revision),('applied_revisions',1000),
                                 ('last_packet_age_ms',600000),('source_age_ms',1e13)):
                v=value[name]
                if type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=maximum:
                    raise ValueError('invalid render metric '+name)
                fields[name]=v
            for name in ('visible','in_view','paused'):
                if type(value.get(name)) is not bool:raise ValueError('invalid '+name)
                fields[name]=value[name]
            latency=value.get('latency',{})
            if not isinstance(latency,dict):raise ValueError('invalid latency')
            allowed={'decode_ms','apply_ms','server_ready_to_receive_ms','receive_to_first_render_ms',
                     'source_to_receive_ms','source_to_first_render_ms'}
            if not set(latency)<=allowed:raise ValueError('unknown latency field')
            for metric,v in latency.items():
                if type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=1e13:
                    raise ValueError('invalid latency metric')
            fields['latency']=latency
            expire_reports()
            if client_id not in hub.render_reports and len(hub.render_reports)>=8:
                raise web.HTTPServiceUnavailable(text='render reporter limit reached')
            now=time.monotonic()
            previous=hub.render_reports.get(client_id)
            if previous and now-previous['received_at']<.75:
                raise web.HTTPTooManyRequests(text='render report rate limit')
            item=previous or dict(samples=deque(maxlen=512),received_at=now)
            row=dict(fields,received_unix_ms=int(time.time()*1000),session_id=hub.session,
                     mode=hub.mode,source='browser_self_report',server_mapping_state=hub.status()['state'])
            item['samples'].append(row);item['received_at']=now
            hub.render_reports[client_id]=item
            return web.json_response({'accepted':True})
        except (ValueError,KeyError,TypeError):
            raise web.HTTPBadRequest(text='invalid render report')

    async def render_status(_request):
        expire_reports()
        return web.json_response(dict(session_id=hub.session,mode=hub.mode,
            scope='application self-reported rendering observations, not independent GPU measurement',
            clients={k:list(v['samples']) for k,v in hub.render_reports.items()}))

    app.router.add_get('/mapping/status', status)
    app.router.add_get('/ws/mapping', hub.websocket)
    app.router.add_post('/mapping/render-stats',render_report)
    app.router.add_get('/mapping/render-stats',render_status)
    app.on_startup.append(hub.start)
    app.on_cleanup.append(hub.stop)
    app.on_shutdown.append(hub.shutdown_sockets)

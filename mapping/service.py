"""Read-only mapping transport over the existing dashboard's HTTP origin."""
from __future__ import annotations

import asyncio
import json
from pathlib import Path
import time
import uuid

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
                    flight_authorized=False)

    def _accept(self, scan):
        validate_scan(scan)
        self.last_capture_ms = scan['captured_unix_ms']
        # Replay age is explicitly source time, never presented as fresh live data.
        if self.mode == 'live':
            age_ms = time.time() * 1000 - self.last_capture_ms
            if not 0 <= age_ms <= 2000:
                self.state = 'STALE'
                return
            if scan['source_kind'] != 'live':
                raise ValueError('synthetic scans cannot enter live mode')
        source_time = int(scan['sim_timestamp_ns']) / 1e9
        if not self.map.accept(scan, source_time):
            return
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
            coverage='partial_observed_surface_not_occupancy', flight_authorized=False), self.map.points())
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
        if self.spool.stat().st_size > MAX_LINE_BYTES:
            raise ValueError('spool exceeds scan size limit')
        with self.spool.open('rb') as stream:
            raw = stream.read(MAX_LINE_BYTES + 1)
        if len(raw) > MAX_LINE_BYTES:
            raise ValueError('spool exceeds scan size limit')
        return json.loads(raw)

    async def _live_loop(self):
        while True:
            try:
                scan = await asyncio.to_thread(self._read_spool)
                await self._apply_scan(scan)
            except (OSError, ValueError, TypeError, OverflowError) as exc:
                self.error = f'{type(exc).__name__}: {str(exc)[:140]}'
                self.state = 'ERROR' if self.spool.exists() else 'WAITING'
            await asyncio.sleep(.5)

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
        job = asyncio.create_task(asyncio.to_thread(self._accept, scan))
        try:
            await asyncio.shield(job)
        except asyncio.CancelledError:
            await job
            raise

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

    async def websocket(self, request):
        origin = request.headers.get('Origin')
        if origin and origin != f'{request.scheme}://{request.host}':
            raise web.HTTPForbidden(text='mapping subscriptions require same origin')
        if self.clients >= 8:
            raise web.HTTPServiceUnavailable(text='mapping subscriber limit reached')
        socket = web.WebSocketResponse(heartbeat=15, max_msg_size=1024)
        await socket.prepare(request)
        self.clients += 1
        last = None
        try:
            while not socket.closed:
                # Each subscriber has its own bounded send wait. Slow subscribers
                # cannot block ingestion or build an application-level frame queue.
                await asyncio.wait_for(socket.send_json(self.status()), timeout=1.)
                packet = self.packet
                if packet is not None and packet is not last:
                    await asyncio.wait_for(socket.send_bytes(packet), timeout=1.)
                    last = packet
                try:
                    message = await socket.receive(timeout=.5)
                    if message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                        break
                except asyncio.TimeoutError:
                    pass
        except (ConnectionError, asyncio.TimeoutError):
            pass
        finally:
            self.clients -= 1
            await socket.close()
        return socket


def attach_mapping(app, hub):
    app[MAPPING_KEY] = hub

    async def status(_request):
        return web.json_response(hub.status())

    app.router.add_get('/mapping/status', status)
    app.router.add_get('/ws/mapping', hub.websocket)
    app.on_startup.append(hub.start)
    app.on_cleanup.append(hub.stop)

import asyncio
import json
import struct
import threading
import time

import numpy as np
import pytest
from aiohttp.test_utils import TestClient, TestServer

from mapping.pointcloud_stream import (LocalPointMap, MAX_LINE_BYTES, ScanSpoolWriter,
                                       encode_snapshot, optional_spool_writer, validate_scan)
from mapping.service import MappingHub
from telemetry.server import create_app


def scan(sequence=0, stream='one', points=None, origin=None, source='synthetic'):
    return dict(type='mapping.scan', version=1, frame='world_ned', source_kind=source,
        vehicle_name='Drone1', stream_id=stream, sequence=sequence,
        captured_unix_ms=int(time.time()*1000), sim_timestamp_ns=str((sequence+1)*500_000_000),
        origin_ned_m=origin or [0, 0, -2], points_ned_m=points or [1, 0, 0, 1.02, 0, 0, 2, 0, -3])


@pytest.mark.parametrize('field,value', [('frame','local_ned'), ('version',2), ('source_kind','guess'),
    ('sequence',True), ('sim_timestamp_ns',12), ('origin_ned_m',[0,0,float('nan')]),
    ('points_ned_m',[1,2]), ('points_ned_m',[float('inf'),0,0]), ('points_ned_m',[0]*12003)])
def test_reject_malformed_or_oversized_scans(field, value):
    data = scan(); data[field] = value
    with pytest.raises((ValueError, TypeError)):
        validate_scan(data)


def test_rolling_map_dedup_bounded_range_age_and_stream_reset():
    grid = LocalPointMap(max_points=2, retention_s=1, radius_m=5)
    assert grid.accept(scan(), 0)
    assert len(grid.points()) == 2
    assert not grid.accept(scan(), .1)  # duplicate cannot renew old observations
    assert grid.accept(scan(1, points=[50,0,-2]), 2)
    assert len(grid.points()) == 0  # old data expired, far returns excluded
    assert grid.accept(scan(2, points=[2,0,-2]), 2.5)
    assert grid.accept(scan(0, stream='new', points=[3,0,-2]), 0)
    assert len(grid.points()) == 1
    assert grid.points()[0, 0] == 3


def test_rolling_capacity_evicts_oldest_observation_and_keeps_range_boundary():
    grid=LocalPointMap(max_points=2,retention_s=2,radius_m=20)
    grid.accept(scan(points=[1,0,0,2,0,0],origin=[0,0,0]),0)
    grid.accept(scan(1,points=[1.02,0,0],origin=[0,0,0]),1)
    grid.accept(scan(2,points=[20,0,0,20.1,0,0],origin=[0,0,0]),2)
    np.testing.assert_allclose(grid.points(),[[1.02,0,0],[20,0,0]],atol=1e-6)
    grid.accept(scan(3,points=[20,0,0],origin=[0,0,0]),3.1)
    np.testing.assert_allclose(grid.points(),[[20,0,0]])


def test_binary_protocol_is_explicit_little_endian_and_roundtrips():
    raw = encode_snapshot({'session_id':'test'}, [[1, 2, -3]])
    length = struct.unpack('<I', raw[:4])[0]
    header = json.loads(raw[4:4+length])
    assert header['frame'] == 'world_ned' and header['encoding'] == 'float32-le-xyz'
    assert np.frombuffer(raw[4+length:], dtype='<f4').tolist() == [1, 2, -3]


def test_live_mode_rejects_synthetic_and_stale_without_flight_calls():
    hub = MappingHub(spool='unused')
    with pytest.raises(ValueError, match='synthetic'):
        hub._accept(scan())
    value = scan(source='live'); value['captured_unix_ms'] -= 5000
    hub._accept(value)
    assert hub.state == 'STALE' and hub.packet is None
    value['captured_unix_ms'] = int(time.time()*1000)
    hub._accept(value)
    assert hub.packet and hub.status()['state'] == 'LIVE'
    assert not hub.status()['flight_authorized']


def test_duplicate_scan_cannot_refresh_capture_metadata_or_mask_expiry(monkeypatch):
    now=[100.]
    monkeypatch.setattr('mapping.service.time.time',lambda:now[0])
    hub=MappingHub(spool='unused')
    value=scan(source='live');value['captured_unix_ms']=99500
    hub._accept(value);packet=hub.packet
    now[0]=101.6
    hub._accept({**value,'captured_unix_ms':101600})
    assert hub.last_capture_ms==99500 and hub.packet is packet
    assert hub.status()['state']=='STALE'


def test_writer_blocked_disk_does_not_block_submit_or_change_input(tmp_path, monkeypatch):
    writer = ScanSpoolWriter(tmp_path, 'Drone1', interval_s=0)
    entered, release = threading.Event(), threading.Event()
    from pathlib import Path
    original = Path.write_bytes
    def blocked(path, raw):
        entered.set(); release.wait(2)
        return original(path, raw)
    monkeypatch.setattr(Path, 'write_bytes', blocked)
    points = np.ones((12000, 3), dtype=np.float64)
    try:
        assert writer.submit(points, [0,0,0], 1, .2)
        assert entered.wait(1)
        before = time.monotonic()
        for i in range(20): assert writer.submit(points, [0,0,0], i+2, .2)
        assert time.monotonic()-before < .5
        assert writer.pending is not None and writer.dropped >= 19
        assert np.all(points == 1)
    finally:
        release.set(); writer.close()


def test_writer_stale_or_invalid_frames_never_export_and_default_disabled(tmp_path, monkeypatch):
    monkeypatch.delenv('UAV_MAPPING_SPOOL', raising=False)
    assert optional_spool_writer('Drone1') is None
    writer = ScanSpoolWriter(tmp_path, 'Drone1', interval_s=0)
    try:
        assert not writer.submit(np.zeros((2,3)), [0,0,0], 2, 3.)
        assert not writer.submit(np.zeros((2,3)), [0,0,0], 2, float('nan'))
        assert writer.pending is None and not writer.path.exists()
    finally: writer.close()


def test_mapping_websocket_snapshot_reconnect_and_origin_gate(tmp_path):
    async def scenario():
        file = tmp_path/'recording.jsonl'
        file.write_text(json.dumps(scan())+'\n', encoding='utf-8')
        hub = MappingHub(replay=file)
        client = TestClient(TestServer(create_app(mapping=hub)))
        await client.start_server()
        try:
            for _ in range(40):
                if hub.packet: break
                await asyncio.sleep(.025)
            ws = await client.ws_connect('/ws/mapping')
            status = await ws.receive_json()
            assert status['mode'] == 'replay'
            packet = await ws.receive_bytes()
            assert packet == hub.packet
            await ws.close()
            other = await client.ws_connect('/ws/mapping')
            await other.receive_json()
            assert await other.receive_bytes() == packet  # a new client gets a full snapshot
            await other.close()
            response = await client.get('/ws/mapping', headers={'Origin':'https://foreign.test'})
            assert response.status == 403
            assert (await (await client.get('/mapping/status')).json())['flight_authorized'] is False
            assert (await client.get('/static/vendor/three.module.js')).status == 200
        finally: await client.close()
    asyncio.run(scenario())


def test_new_snapshot_notifies_subscriber_without_waiting_for_receive_poll():
    async def scenario():
        hub=MappingHub(replay='unused')
        client=TestClient(TestServer(create_app(mapping=hub)))
        await client.start_server()
        try:
            ws=await client.ws_connect('/ws/mapping');await ws.receive_json()
            await hub._apply_scan(scan())
            assert await asyncio.wait_for(ws.receive_bytes(),.3)==hub.packet
            await hub._apply_scan(scan(1,points=[2,0,-2]))
            assert await asyncio.wait_for(ws.receive_bytes(),.3)==hub.packet
            await ws.close()
        finally:await client.close()
    asyncio.run(scenario())


def test_unchanged_spool_is_not_reparsed_and_invalid_file_waits_for_replacement(tmp_path):
    async def scenario():
        file=tmp_path/'scan.json';file.write_text('{bad',encoding='utf-8')
        hub=MappingHub(spool=file)
        original=hub._read_spool;calls=[]
        def counted():calls.append(1);return original()
        hub._read_spool=counted
        await hub.start(None)
        try:
            await asyncio.sleep(.25)
            assert len(calls)==1 and hub.state=='ERROR'
            file.write_text(json.dumps(scan(source='live')),encoding='utf-8')
            for _ in range(30):
                if hub.packet:break
                await asyncio.sleep(.02)
            assert hub.packet and hub.spool_reads==1
            await asyncio.sleep(.2)
            assert len(calls)==2 and hub.spool_reads==1
        finally:await hub.stop(None)
    asyncio.run(scenario())


def test_corrupt_replay_reports_error_and_preserves_last_valid_snapshot(tmp_path):
    async def scenario():
        file = tmp_path/'bad.jsonl'
        file.write_text(json.dumps(scan())+'\nnot-json\n', encoding='utf-8')
        hub = MappingHub(replay=file)
        await hub.start(None)
        try:
            for _ in range(60):
                if hub.state == 'ERROR': break
                await asyncio.sleep(.025)
            assert hub.state == 'ERROR' and hub.packet is not None
            assert len(hub.map.voxels) == 2
        finally: await hub.stop(None)
    asyncio.run(scenario())


def test_spool_recording_can_replay_and_duplicate_scan_is_not_recorded(tmp_path):
    path = tmp_path/'new.jsonl'
    hub = MappingHub(spool=tmp_path/'scan.json', record=path)
    async def scenario():
        await hub.start(None)
        try:
            value = scan(source='live')
            await hub._apply_scan(value); await hub._apply_scan(value)
            assert hub.recorded_scans == 1
        finally: await hub.stop(None)
    asyncio.run(scenario())
    replay = MappingHub(replay=path)
    replay._accept(json.loads(path.read_text().splitlines()[0]))
    assert replay.status()['source_kind'] == 'live'
    assert replay.status()['mode'] == 'replay'
    assert replay.packet


def test_conflicting_sources_and_recording_overwrite_rejected(tmp_path):
    with pytest.raises(ValueError): MappingHub(replay='a', spool='b')
    with pytest.raises(ValueError): MappingHub(loop=True)
    with pytest.raises(ValueError): MappingHub(replay='a', record='b')
    path = tmp_path/'exists.jsonl'; path.write_text('keep')
    with pytest.raises(FileExistsError): asyncio.run(MappingHub(spool='a', record=path).start(None))
    assert path.read_text() == 'keep'


def test_controller_exports_new_world_scan_once_without_changing_gateway_age():
    from test_swarm_wiring import bridge_fixture
    from test_gateway_freshness import scan as lidar_scan
    from types import SimpleNamespace
    bridge, _, _ = bridge_fixture()
    exports = []
    bridge.mapping_writer = SimpleNamespace(submit=lambda *args: exports.append(args))
    frame = lidar_scan(2_000_000_000, rpc_age=.3)
    bridge.update_lidar(frame)
    bridge.update_lidar(frame)
    assert len(exports) == 1
    points, origin, stamp, age = exports[0]
    np.testing.assert_allclose(points, bridge.points_world)
    offset = np.asarray(bridge.mode._swarm_spawn_offsets[bridge.name])
    np.testing.assert_allclose(origin, np.array([10,0,-1])+offset)
    assert stamp == frame.raw_timestamp_ns and age >= .3
    assert bridge.points_at == frame.request_started_monotonic_seconds


def test_live_spool_end_to_end_records_real_mode_and_becomes_stale(tmp_path):
    async def scenario():
        writer = ScanSpoolWriter(tmp_path, 'Drone1', interval_s=0)
        hub = MappingHub(spool=writer.path, record=tmp_path/'flight.jsonl')
        await hub.start(None)
        try:
            assert writer.submit(np.array([[1,0,-1],[3,0,-2]]), [0,0,-2], 123456789, .25)
            for _ in range(80):
                if hub.packet: break
                await asyncio.sleep(.025)
            assert hub.packet and hub.status()['state'] == 'LIVE'
            assert hub.recorded_scans == 1
            hub.last_update = time.monotonic()-3
            assert hub.status()['state'] == 'STALE'
            assert hub.packet  # last surface retained with explicit stale state
        finally:
            writer.close(); await hub.stop(None)
    asyncio.run(scenario())


def test_render_reports_require_current_session_same_origin_and_bounded_metrics():
    async def scenario():
        hub=MappingHub();client=TestClient(TestServer(create_app(mapping=hub)))
        await client.start_server()
        try:
            origin=str(client.make_url('/')).rstrip('/')
            data=dict(client_id='browser-123456',session_id=hub.session,mode='disabled',fps=59.,
                rendered_frames=118,point_count=0,render_calls=1,revision=0,applied_revisions=0,
                last_packet_age_ms=0,source_age_ms=0,visible=True,in_view=True,paused=False)
            response=await client.post('/mapping/render-stats',json=data)
            assert response.status==403
            response=await client.post('/mapping/render-stats',json={**data,'session_id':'old'},headers={'Origin':origin})
            assert response.status==409
            response=await client.post('/mapping/render-stats',json={**data,'fps':float('inf')},headers={'Origin':origin})
            assert response.status==400
            response=await client.post('/mapping/render-stats',json={**data,'latency':{'decode_ms':-1}},headers={'Origin':origin})
            assert response.status==400
            data['latency']={'decode_ms':.3,'source_to_first_render_ms':250.}
            response=await client.post('/mapping/render-stats',json=data,headers={'Origin':origin})
            assert response.status==200
            saved=await (await client.get('/mapping/render-stats')).json()
            assert saved['clients']['browser-123456'][0]['fps']==59
            assert saved['clients']['browser-123456'][0]['latency']['source_to_first_render_ms']==250
            response=await client.post('/mapping/render-stats',json=data,headers={'Origin':origin})
            assert response.status==429
            assert len(hub.render_reports['browser-123456']['samples'])==1
        finally:await client.close()
    asyncio.run(scenario())

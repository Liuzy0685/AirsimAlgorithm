import { test } from 'node:test';
import assert from 'node:assert/strict';
import { decodeSnapshot, nedToView } from '../frontend/static/map3d_protocol.mjs';

function packet(overrides={}, point=[1,2,-3]) {
  const meta = { type:'mapping.snapshot', version:1, frame:'world_ned', encoding:'float32-le-xyz',
    point_count:1, mode:'replay', source_kind:'synthetic', session_id:'test', revision:1,
    origin_ned_m:[0,0,-2], scan_trail_ned_m:[], flight_authorized:false, ...overrides };
  const header = new TextEncoder().encode(JSON.stringify(meta));
  const buffer = new ArrayBuffer(4+header.length+12), view = new DataView(buffer);
  view.setUint32(0, header.length, true); new Uint8Array(buffer,4,header.length).set(header);
  point.forEach((p,i) => view.setFloat32(4+header.length+i*4,p,true));
  return buffer;
}
test('NED transform preserves handedness and turns down into negative height', () => {
  assert.deepEqual(nedToView([2,3,-4]), [2,4,3]);
});
test('unaligned JSON header binary points parse little endian', () => {
  assert.deepEqual(Array.from(decodeSnapshot(packet()).points), [1,2,-3]);
});
test('wrong frame, synthetic live, huge count, infinity and truncated packet rejected', () => {
  for (const meta of [{frame:'local_ned'}, {mode:'live'}, {point_count:24001}, {flight_authorized:true}]) {
    assert.throws(() => decodeSnapshot(packet(meta)));
  }
  assert.throws(() => decodeSnapshot(packet({}, [Infinity,0,0])));
  assert.throws(() => decodeSnapshot(packet().slice(0,-1)));
});

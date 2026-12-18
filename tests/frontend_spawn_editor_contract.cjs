const fs = require('node:fs');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const source = fs.readFileSync('frontend/static/app.js', 'utf8');
const start = source.indexOf('  function spawnEditable(');
const end = source.indexOf('  function renderMap(', start);
assert(start >= 0 && end > start);

const names = ['Drone1', 'Drone2', 'Drone3', 'Drone4', 'Drone5'];
const positions = [0.5, -6, 0.5, -3, 0.5, -9, 0.5, 0, 0.5, -12];
const draft = Object.fromEntries(names.map((name, index) => [name, {
  position_ned_m: [positions[index * 2], positions[index * 2 + 1], 0], yaw_deg: 0,
}]));
const state = {
  capabilities: { supports: { spawn_edit: true }, vehicle_names: names },
  map: { map_id: 'flying_example', map_revision: 'revision-1', spawn_rules: {
    takeoff_clearance_m: 1, minimum_separation_m: 3,
    regions: [{ bounds_xy_m: [-2, 15, -14, 4] }],
  } },
  spawnDraft: draft, spawnCurrent: { active: null }, spawnBusy: false, mission: null,
};
const context = vm.createContext({ state, newRequestId: () => 'spawn-request-1' });
vm.runInContext(source.slice(start, end), context);
assert.equal(context.spawnDraftError(), '');
const body = context.spawnBody('spawn-create');
assert.equal(body.map_revision, 'revision-1');
assert.deepEqual(Object.keys(body.vehicle_starts), names);
assert.equal(body.vehicle_starts.Drone5.position_ned_m[1], -12);

draft.Drone5.position_ned_m[1] = -14;
assert.match(context.spawnDraftError(), /可编辑区域/);
draft.Drone5.position_ned_m[1] = -9;
assert.match(context.spawnDraftError(), /距离不足/);
console.log('Open-region spawn drafts require bounded positions and fleet separation');

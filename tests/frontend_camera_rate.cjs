// Pure unit test of request scheduling; no browser, DOM rendering or networking.
const fs = require('node:fs');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const source = fs.readFileSync('frontend/static/app.js', 'utf8');
const start = source.indexOf('  async function refreshCameraFrames()');
const end = source.indexOf('  async function refreshCameraStatusLegacy()', start);
assert(start >= 0 && end > start);
let now = 0, requests = 0;
const image = { dataset: { cameraFrame: '/unit-test-no-network' }, closest: () => null };
const state = { cameraFps: 1, cameraLastAttemptAt: -Infinity };
const context = vm.createContext({
  state, document: { hidden: false, querySelectorAll: () => [image] },
  performance: { now: () => now }, AbortController, setTimeout, clearTimeout,
  URL: { createObjectURL: () => 'fake-blob', revokeObjectURL: () => {} },
  fetch: async () => { requests++; return { ok: true, blob: async () => ({}) }; },
});
vm.runInContext(source.slice(start, end), context);
(async () => {
  await context.refreshCameraFrames();
  for (now = 50; now < 1000; now += 50) await context.refreshCameraFrames();
  assert.equal(requests, 1);
  now = 1000; await context.refreshCameraFrames();
  assert.equal(requests, 2);
  console.log('Camera polling respects 1 FPS across 50 ms scheduler ticks');

  let activations = 0, wallTime = 10000;
  const cameraState = { cameraBase: 'http://unit-test-no-network', cameraSelection: { cameras: [{ vehicle: 'Drone1', view: 'first' }] }, cameraActivationAttemptAt: -Infinity };
  const statusContext = vm.createContext({
    state: cameraState, Date: { now: () => wallTime },
    document: { querySelectorAll: () => [] }, $: () => ({}),
    fetch: async () => ({ ok: true, headers: { get: () => null }, json: async () => ({ Drone1: { first: { active: false, status: 'waiting' } } }) }),
    activateCameraSelection: () => { activations++; cameraState.cameraActivationAttemptAt = wallTime; },
  });
  const statusStart = source.indexOf('  async function refreshCameraStatus()');
  const statusEnd = source.indexOf('  async function activateCameraSelection()', statusStart);
  vm.runInContext(source.slice(statusStart, statusEnd), statusContext);
  await statusContext.refreshCameraStatus();
  assert.equal(activations, 1);
  wallTime += 1000; await statusContext.refreshCameraStatus();
  assert.equal(activations, 1);
  wallTime += 4000; await statusContext.refreshCameraStatus();
  assert.equal(activations, 2);
  cameraState.cameraSelection.cameras = [];
  wallTime += 5000; await statusContext.refreshCameraStatus();
  assert.equal(activations, 2);
  console.log('Selected camera recovers after server restart with bounded retry; unselected cameras stay off');

  const liveState = { telemetryFrame: { status: 'NORMAL', diagnostics: { received_at_unix_ms: wallTime } } };
  const runtimeContext = vm.createContext({ state: liveState, Date: { now: () => wallTime } });
  const runtimeStart = source.indexOf('  function renderRuntime(runtime)');
  const runtimeEnd = source.indexOf('  function coordinationReasonText', runtimeStart);
  vm.runInContext(source.slice(runtimeStart, runtimeEnd), runtimeContext);
  runtimeContext.renderRuntime({ stale: true, timestamp_unix_ms: 1 });
  assert.equal(liveState.runtimeFrame, undefined);
  console.log('Historical task runtime leaves fresh live telemetry untouched');
})().catch(error => { console.error(error); process.exitCode = 1; });

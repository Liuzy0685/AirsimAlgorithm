// Deterministic delayed responses; no running services or AirSim required.
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const source=fs.readFileSync('frontend/static/app.js','utf8');
function extract(start,end){return source.slice(source.indexOf(start),source.indexOf(end,source.indexOf(start)));}
const flush=()=>new Promise(resolve=>setImmediate(resolve));
(async()=>{
  const timers=new Map();let sequence=0,finish,calls=0,rendered=[],loaded=0;
  const state={connectionEpoch:0,apiControllers:new Set(),telemetryDisconnected:false,backendOffline:false,mission:{mission_id:'one'}};
  const context=vm.createContext({state,encodeURIComponent,TERMINAL_OPERATION_STATES:new Set(['COMPLETED','FAILED']),
    setTimeout:fn=>{timers.set(++sequence,fn);return sequence;},clearTimeout:id=>timers.delete(id),
    api:()=>{calls++;return new Promise(resolve=>{finish=resolve;});},renderOperation:op=>rendered.push(op),loadMission:async()=>{loaded++;},requestMessage:()=>{}});
  vm.runInContext(extract('  async function pollOperation(', '  async function validateMission('),context);
  const initial=context.pollOperation('op');await flush();
  assert.equal(calls,1);assert.equal(timers.size,0,'slow response must not overlap polling');
  finish({state:'RUNNING'});await initial;assert.equal(timers.size,1);
  const [id,next]=[...timers.entries()][0];timers.delete(id);const terminal=next();finish({state:'COMPLETED'});await terminal;
  assert.equal(timers.size,0,'terminal operations must not restart polling');assert.equal(loaded,1);
  const stale=context.pollOperation('old');state.connectionEpoch++;finish({state:'RUNNING'});await stale;
  assert.equal(rendered.length,2);assert.equal(timers.size,0);
  state.backendOffline=false;const lost=context.pollOperation('lost');state.backendOffline=true;finish({state:'COMPLETED'});await lost;
  assert.equal(rendered.length,2);assert.equal(loaded,1);

  let resolveFetch,offline=0;
  Object.assign(context,{AbortController,performance,crypto:require('node:crypto').webcrypto,CustomEvent:class{},
    window:{dispatchEvent:()=>{}},markBackendOffline:()=>offline++,
    fetch:()=>new Promise(resolve=>{resolveFetch=resolve;})});
  Object.assign(state,{token:'test',apiBase:'http://test',backendOffline:false});
  vm.runInContext(extract('  async function api(', '  function markBackendOffline('),context);
  const request=context.api('/missions/one');context.invalidateApiRequests();
  resolveFetch({ok:true,text:async()=>'{"state":"RUNNING"}'});
  await assert.rejects(request,error=>error.code==='connection_changed');
  assert.equal(offline,0,'cancelled old connection must not mark the new connection offline');
  assert.equal(state.apiControllers.size,0);assert.equal(timers.size,0);
  context.fetch=(_url,{signal})=>new Promise((_resolve,reject)=>signal.addEventListener('abort',()=>reject(Object.assign(new Error('aborted'),{name:'AbortError'}))));
  const timeoutRequest=context.api('/missions/one');
  for(const fn of timers.values())fn();
  await assert.rejects(timeoutRequest,/请求超时/);
  assert.ok(offline>0);assert.equal(state.apiControllers.size,0);assert.equal(timers.size,0);

  // A clean but immediately closed SSE response must back off instead of spinning.
  Object.assign(context,{TextDecoder,persist:()=>{},fetch:async()=>({ok:true,body:{getReader:()=>({read:async()=>({done:true})})}})});
  vm.runInContext(extract('  async function startEventLoop(', '  function connectTelemetry('),context);
  const stream=context.startEventLoop();await flush();assert.equal(timers.size,1);
  state.eventAbort.abort();for(const fn of timers.values())fn();timers.clear();await stream;

  const sockets=[];let frames=0;
  Object.assign(context,{location:{protocol:'http:',host:'test'},WebSocket:class{constructor(){sockets.push(this);}close(){}},setPill:()=>{},renderTelemetry:()=>frames++});
  state.telemetrySocket=null;state.telemetryDisconnected=false;
  vm.runInContext(extract('  function connectTelemetry(', '  function resetFormRequests('),context);
  context.connectTelemetry();const oldSocket=sockets[0];context.connectTelemetry();
  oldSocket.onclose();oldSocket.onmessage({data:'{}'});assert.equal(timers.size,0);assert.equal(frames,0);
  sockets[1].onclose();assert.equal(timers.size,1);
  state.telemetryDisconnected=true;for(const fn of timers.values())fn();assert.equal(sockets.length,2);
  console.log('Connection cancellation, serial operation polls, terminal states and stale telemetry regressions passed');
})().catch(error=>{console.error(error);process.exitCode=1;});

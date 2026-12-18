const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const source=fs.readFileSync('frontend/static/app.js','utf8');
const start=source.indexOf('  async function loadMission('),end=source.indexOf('  async function recoverPendingOperation(',start);
let finish,rendered=[];
const state={savedMissionId:'old',mission:{mission_id:'old',revision:1},telemetryDisconnected:false};
const context=vm.createContext({state,api:()=>new Promise(resolve=>{finish=resolve;}),renderMission:value=>rendered.push(value),setStoredValue:()=>{},message:()=>{}});
vm.runInContext(source.slice(start,end),context);
(async()=>{
  const old=context.loadMission('old');
  state.savedMissionId='new';state.mission={mission_id:'new',revision:2};
  finish({mission_id:'old',revision:1});await old;assert.equal(rendered.length,0);
  const stale=context.loadMission('new');finish({mission_id:'new',revision:1});await stale;assert.equal(rendered.length,0);
  const fresh=context.loadMission('new');finish({mission_id:'new',revision:2});await fresh;assert.equal(rendered.length,1);
  const disconnected=context.loadMission('new');state.telemetryDisconnected=true;finish({mission_id:'new',revision:3});await disconnected;assert.equal(rendered.length,1);
  console.log('Old task, stale revision and disconnected polling responses never overwrite current task');
})().catch(error=>{console.error(error);process.exitCode=1;});

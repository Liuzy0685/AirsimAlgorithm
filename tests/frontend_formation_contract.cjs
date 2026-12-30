// Contract guards use production functions, with no service or flight connection.
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const source=fs.readFileSync('frontend/static/app.js','utf8');
const start=source.indexOf('  function runtimeFormationEditable('),end=source.indexOf('  function missionBody(',start);
const nodes=Object.fromEntries(Object.entries({'goal-x':'12','goal-y':'-6','goal-z':'-2','formation-spacing':'3','formation-shape':'line'}).map(([key,value])=>[key,{value}]));
const state={capabilities:{shapes:['line','column','vee'],supports:{runtime_formation:'requires_B_heartbeat'}},mission:{state:'RUNNING',b_control_online:true}};
const context=vm.createContext({state,$:id=>nodes[id]});vm.runInContext(source.slice(start,end),context);
assert.equal(context.runtimeFormationEditable(),true);
for(const [target,key,value] of [[state,'backendOffline',true],[state,'telemetryDisconnected',true],[state,'formationBusy',true],[state,'preflightBusy',true],[state.mission,'b_control_online',false],[state.mission,'pending_formation',{}],[state.mission,'manual_intervention_required',true],[state.mission,'state','LANDING']]){
  const previous=target[key];target[key]=value;assert.equal(context.runtimeFormationEditable(),false,key);target[key]=previous;
}
for(const shape of ['diamond','ring','circle']){nodes['formation-shape'].value=shape;assert.throws(()=>context.formValues(),/未开放/);}
state.capabilities.shapes.push('diamond','ring');
for(const shape of ['diamond','ring']){nodes['formation-shape'].value=shape;assert.equal(context.formValues().shape,shape);}
state.capabilities.shapes=['line'];assert.throws(()=>context.formValues(),/未开放/);
console.log('Runtime editing guards, capability publication/revocation and alias rejection passed');

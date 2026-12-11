// Pure request-contract test, without browser automation or network access.
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const source=fs.readFileSync('frontend/static/app.js','utf8');
const start=source.indexOf('  function missionBody('),end=source.indexOf('  function bodySignature(',start);
const state={map:{map_id:'map',map_revision:'rev'},capabilities:{vehicle_names:['Drone1'],leader:'Drone1',supports:{}}};
const context=vm.createContext({state,formValues:()=>({x:12.5,y:-6,z:-2,shape:'vee',spacing:3}),newRequestId:()=> 'request1'});
vm.runInContext(source.slice(start,end),context);
assert(!Object.hasOwn(context.missionBody(),'spawn_configuration_id'));
state.capabilities.supports.spawn_edit=true;
assert.throws(()=>context.missionBody(),/起点配置/);
Object.assign(state.capabilities,{spawn_verified:true,spawn_configuration_id:'spawn1',spawn_revision:3});
const body=context.missionBody();
assert.equal(body.spawn_configuration_id,'spawn1');assert.equal(body.spawn_revision,3);
console.log('Editable-start task requests bind verified spawn ID/revision; old profiles retain their contract');

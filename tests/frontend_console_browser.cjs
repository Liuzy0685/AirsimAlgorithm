/* Isolated browser regression: all API/telemetry/camera fixtures live only in this test server. No AirSim is contacted. */
const {chromium}=require(process.env.PLAYWRIGHT_MODULE || 'playwright');
const http=require('node:http'),fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const root=path.resolve('frontend');
const names=Array.from({length:5},(_,i)=>`Drone${i+1}`);
const starts=Object.fromEntries(names.map((name,i)=>[name,{position_ned_m:[.5,-6+i*3,0],yaw_deg:0}]));
// Match the editable-start API contract, not an accepted runtime dataset.
starts.Drone1.position_ned_m=[.5,-6,0];starts.Drone2.position_ned_m=[.5,-3,0];starts.Drone3.position_ned_m=[.5,-9,0];starts.Drone4.position_ned_m=[.5,0,0];starts.Drone5.position_ned_m=[.5,-12,0];
const caps={vehicle_names:names,leader:'Drone1',shapes:['line','column','vee'],spacing_m:{min:3,max:8},safety_distance_m:2.3,cruise_z_ned_m:-2,flight_enabled:true,default_goal_ned_m:[12.5,-6,-2],spawn_verified:true,spawn_configuration_id:'spawn-browser',spawn_revision:4,supports:{initial_formation:true,spawn_edit:true,runtime_formation:'requires_B_heartbeat',recovery_land:true}};
const map={map_id:'browser-test-map',map_revision:'map-r1',bounds_xy_m:[-5,45,-16,16],coverage:'partial',obstacles:[{id:'test-box',min_ned_m:[20,0,-5],max_ned_m:[25,4,0]}],spawn_rules:{takeoff_clearance_m:1,minimum_separation_m:3,regions:[{bounds_xy_m:[-2,15,-14,4]}]}};
let mission=null,failPreflight=false,selected=[],validationBodies=[],posts=[],mutationDelay=800;
let spawnPending=false;
let spawnPhase='APPLYING';
let spawnFailed=false;
let formationError=false,formationCalls=0,operations={};
const fixture=(res,status,data)=>{res.writeHead(status,{'Content-Type':'application/json','Cache-Control':'no-store','X-Camera-Fps':'5'});res.end(JSON.stringify(data));};
const server=http.createServer(async(req,res)=>{
  const pathname=new URL(req.url,'http://localhost').pathname;
  let payload='';for await(const part of req)payload+=part;const body=payload?JSON.parse(payload):{};
  if(req.method==='POST')posts.push({path:pathname,body});
  if(pathname==='/scene/status')return fixture(res,404,{});
  if(pathname==='/api/v1/capabilities')return fixture(res,200,caps);
  if(pathname==='/api/v1/maps/current')return fixture(res,200,map);
  if(pathname==='/api/v1/spawn-configurations/current'){
    const applying=spawnPending&&['APPLYING','VERIFYING'].includes(spawnPhase);
    return fixture(res,200,{active:applying||spawnFailed?null:{state:'VERIFIED',revision:4,spawn_configuration_id:'spawn-browser',vehicle_starts:starts},pending_spawn_configuration_id:applying?'spawn-browser':null,default_vehicle_starts:starts});
  }
  if(pathname==='/api/v1/spawn-configurations/spawn-browser')return fixture(res,200,{state:spawnFailed?'FAILED':spawnPending?spawnPhase:'VERIFIED',reason:spawnFailed?'TEST ONLY: verification_failed':'',revision:4,spawn_configuration_id:'spawn-browser',vehicle_starts:starts});
  if(pathname==='/api/v1/events'){res.writeHead(200,{'Content-Type':'text/event-stream'});res.write(': connected\n\n');req.on('close',()=>res.end());return;}
  if(pathname==='/api/v1/missions/validate'){
    validationBodies.push(body);await new Promise(resolve=>setTimeout(resolve,mutationDelay));
    if(failPreflight)return fixture(res,409,{error:'preflight_geometry_unavailable',message:'TEST ONLY: 网格读取失败，请检查仿真'});
    return fixture(res,200,{valid:true,config:body,actual_start:starts,terminal_slots_preview:{Drone1:[12.5,-6,-2],Drone2:[12.5,-3,-2]},warnings:['TEST ONLY: partial coverage']});
  }
  if(pathname==='/api/v1/missions'&&req.method==='POST'){mission={mission_id:'mission-browser',revision:1,state:'READY',config:body,requested_formation:body.formation,created_at_unix_ms:Date.now()};return fixture(res,201,{mission});}
  if(pathname==='/api/v1/missions/mission-browser/start'){mission={...mission,state:'RUNNING'};return fixture(res,202,{request_id:body.request_id,operation:{kind:'start',state:'RUNNING'},mission});}
  if(pathname==='/api/v1/missions/mission-browser')return fixture(res,200,mission);
  if(pathname==='/api/v1/missions/mission-browser/formation'&&req.method==='PUT'){
    formationCalls++;await new Promise(resolve=>setTimeout(resolve,250));
    if(formationError)return fixture(res,422,{error:'invalid_formation',message:'TEST ONLY: capability rejected'});
    mission={...mission,revision:mission.revision+1,requested_formation:body.formation,pending_formation:{request_id:body.request_id,revision:mission.revision+1,formation:body.formation}};
    const operation={request_id:body.request_id,mission_id:mission.mission_id,kind:'formation',state:'PENDING',revision:mission.revision};operations[body.request_id]=operation;
    return fixture(res,202,{accepted:true,operation});
  }
  if(pathname.startsWith('/api/v1/operations/'))return fixture(res,200,operations[decodeURIComponent(pathname.split('/').pop())]||{state:'COMPLETED',kind:'test-only',mission_id:'mission-browser'});
  if(pathname==='/api/v1/recovery/check')return fixture(res,409,{error:'cleanup_unverified',message:'TEST ONLY: 尚未释放控制权'});
  if(pathname==='/api/cameras/active'){selected=body.cameras||[];return fixture(res,200,{ok:true});}
  if(pathname==='/api/cameras'){return fixture(res,200,Object.fromEntries(names.map(name=>[name,Object.fromEntries(['first','third'].map(view=>[view,{active:selected.some(item=>item.vehicle===name&&item.view===view),status:'online',captured_at_unix_ms:Date.now(),effective_fps_limit:5}]))])));}
  if(pathname.startsWith('/frame/')){res.writeHead(200,{'Content-Type':'image/png'});res.end(Buffer.from('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+jWioAAAAASUVORK5CYII=','base64'));return;}
  if(pathname==='/mapping/render-stats')return fixture(res,200,{});
  const file=path.resolve(root,'.'+(pathname==='/'?'/index.html':pathname));if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(error,bytes)=>{if(error){res.writeHead(404).end();return;}res.writeHead(200,{'Content-Type':{'.html':'text/html; charset=utf-8','.css':'text/css; charset=utf-8','.js':'text/javascript; charset=utf-8','.mjs':'text/javascript; charset=utf-8'}[path.extname(file)]||'application/octet-stream'});res.end(bytes);});
});
(async()=>{
  await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
  const browser=await chromium.launch({headless:true,...(process.env.BROWSER_EXE?{executablePath:process.env.BROWSER_EXE}:{})});
  const out=path.resolve('tmp/console-integration');fs.mkdirSync(out,{recursive:true});
  const sockets=[];
  try{
    const page=await browser.newPage({viewport:{width:1500,height:1050}}),errors=[];
    page.setDefaultTimeout(12000);page.setDefaultNavigationTimeout(12000);
    page.on('pageerror',e=>{errors.push(e.message);console.error('Browser error:',e.stack);});
    await page.routeWebSocket('**/ws/**',socket=>{
      if(socket.url().endsWith('/ws/mapping')){socket.send(JSON.stringify({type:'mapping.status',mode:'disabled',state:'DISABLED',session_id:'fixture-map'}));return;}
      const send=()=>socket.send(JSON.stringify({type:'telemetry',timestamp:Date.now(),sequence_id:1,stream_id:'browser-fixture',status:'NORMAL',drones:Object.fromEntries(names.map(n=>[n,{valid:true,position_ned_m:starts[n].position_ned_m,linear_velocity_ned_mps:[0,0,0],received_at_unix_ms:Date.now(),coordination_state:'NORMAL'}]))}));send();const timer=setInterval(send,500);sockets.push(timer);socket.onClose(()=>clearInterval(timer));
    });
    const base=`http://127.0.0.1:${server.address().port}`;
    await page.goto(base);
    await page.locator('#console-title').waitFor();
    assert.equal(await page.locator('[data-page]').count(),7);
    const duplicates=await page.evaluate(()=>{const all=[...document.querySelectorAll('[id]')].map(x=>x.id);return all.filter((id,i)=>all.indexOf(id)!==i);});assert.deepEqual(duplicates,[]);
    assert.ok(await page.locator('#start-mission').isDisabled());assert.ok(await page.locator('#validate-mission').isDisabled());
    await page.locator('[data-page=settings]').click();
    await page.locator('#api-base').fill(base+'/api/v1');await page.locator('#operator-token').fill('browser-test-only-token-not-a-real-credential');await page.locator('#camera-base').fill(base);
    await page.locator('#connect-operator').click();
    console.log('Checking API connection');
    await page.waitForFunction(()=>document.getElementById('operator-connection').textContent==='任务 API 已连接');
    assert.equal(await page.locator('#formation-shape option').count(),5);
    assert.equal(await page.locator('#formation-shape option[value=diamond]').evaluate(node=>node.disabled),true);assert.equal(await page.locator('#formation-shape option[value=ring]').evaluate(node=>node.disabled),true);
    assert.equal(selected.length,1,'Five-tile layout must not auto-activate all cameras');
    await page.locator('[data-page=overview]').click();await page.locator('#page-overview #mapping-stage').waitFor();
    await page.waitForFunction(()=>document.getElementById('mapping-overlays').textContent.includes('Drone1'));
    await page.screenshot({path:path.join(out,'overview.png'),fullPage:true});
    await page.locator('[data-page=planning]').click();await page.locator('#page-planning #map').waitFor();
    console.log('Checking preflight');
    assert.equal(await page.locator('.spawn-draft').count(),5);assert.equal(await page.locator('#spawn-status').textContent(),'已实测验证 · v4');
    await page.locator('#goal-x').fill('12.5');await page.locator('#goal-y').fill('-6');
    await page.locator('#validate-mission').click();await page.waitForFunction(()=>document.getElementById('request-progress-state').textContent==='等待后端响应');
    assert.ok(await page.locator('#validate-mission').isDisabled());
    await page.waitForFunction(()=>document.getElementById('preflight-status').textContent==='预检通过');
    assert.equal(validationBodies[0].spawn_configuration_id,'spawn-browser');assert.equal(validationBodies[0].spawn_revision,4);assert.equal(validationBodies[0].map_revision,'map-r1');
    failPreflight=true;await page.locator('#goal-x').fill('13');await page.locator('#validate-mission').click();
    await page.waitForFunction(()=>document.getElementById('preflight-status').textContent==='预检未通过');assert.ok((await page.locator('#preflight-result').textContent()).includes('preflight_geometry_unavailable'));
    await page.waitForFunction(()=>document.getElementById('console-feedback').textContent.includes('网格读取失败'));
    failPreflight=false;await page.locator('#validate-mission').click();await page.waitForFunction(()=>document.getElementById('preflight-status').textContent==='预检通过');
    await page.screenshot({path:path.join(out,'planning.png'),fullPage:true});
    await page.locator('#create-mission').click();await page.waitForFunction(()=>!document.getElementById('start-mission').disabled);
    console.log('Checking mission binding');
    await page.locator('[data-page=formation]').click();await page.locator('#formation-shape').selectOption('vee');await page.locator('#formation-shape').dispatchEvent('input');
    assert.ok((await page.locator('#console-shape-title').textContent()).includes('V 字队'));
    await page.screenshot({path:path.join(out,'formation.png'),fullPage:true});
    // Lifecycle gates and explicit recovery survive moving the real controls into the inspector.
    mission={...mission,state:'RUNNING'};await page.waitForFunction(()=>document.getElementById('mission-state').textContent==='飞行中');
    assert.ok(await page.locator('#goal-x').isDisabled());assert.ok(!(await page.locator('#stop-mission').isDisabled()));
    assert.ok(await page.locator('#prepare-next-mission').isDisabled());
    console.log('Checking runtime formation contract');
    assert.ok(await page.locator('#formation-shape').isDisabled(),'Unknown B channel cannot enable runtime edits');
    mission={...mission,b_control_online:true,applied_formation:{shape:'line',spacing_m:3},applied_revision:1,formation_runtime_stale:false,formation_runtime:{revision:1,effective_mode:'nominal',reason:'test runtime'},formation_convergence:{physical_settled:false,reason:'stabilizing'}};
    await page.waitForFunction(()=>!document.getElementById('formation-shape').disabled);
    assert.ok(await page.locator('#goal-x').isDisabled());
    assert.ok((await page.locator('#console-task-elapsed').textContent()).includes('本页连续观测'));
    await page.locator('#formation-shape').selectOption('vee');await page.locator('#formation-shape').dispatchEvent('input');
    formationError=true;await page.locator('#apply-formation').click();
    await page.waitForFunction(()=>document.getElementById('request-message').textContent.includes('invalid_formation'));
    assert.equal(formationCalls,1);formationError=false;
    await page.waitForFunction(()=>!document.getElementById('apply-formation').disabled);
    await page.locator('#apply-formation').click();
    await page.locator('#apply-formation').dispatchEvent('click');
    await page.waitForFunction(()=>document.getElementById('operation-state').textContent.includes('PENDING'));
    assert.equal(formationCalls,2,'Repeated click must not submit a second in-flight mutation');
    assert.ok(await page.locator('#formation-shape').isDisabled());
    const pending=mission.pending_formation,key=pending.request_id;
    assert.equal(mission.requested_formation.shape,'vee');assert.equal(mission.applied_formation.shape,'line');
    operations[key]={...operations[key],state:'DEFERRED',reason:'obstacle_constrained'};
    mission={...mission,b_status:{...operations[key]}};
    await page.waitForFunction(()=>document.getElementById('formation-status-reason').textContent.includes('DEFERRED'));
    assert.ok(!(await page.locator('#formation-settled').textContent()).includes('已实际收敛'));
    operations[key]={...operations[key],state:'APPLIED',reason:'configuration_adopted'};
    mission={...mission,pending_formation:null,b_status:{...operations[key]},applied_formation:mission.requested_formation,applied_revision:mission.revision,formation_runtime:{revision:mission.revision,effective_mode:'recovering',reason:'moving'},formation_convergence:{physical_settled:false,reason:'tracking_error'}};
    await page.waitForFunction(()=>document.getElementById('effective-formation').textContent==='recovering');
    assert.ok(!(await page.locator('#formation-settled').textContent()).includes('已实际收敛'));
    assert.ok((await page.locator('#applied-formation').textContent()).includes(`revision ${mission.revision}`));
    assert.ok((await page.locator('#operation-log').textContent()).includes('DEFERRED'),'Preserve deferred evidence after APPLIED');
    mission={...mission,formation_runtime:{...mission.formation_runtime,effective_mode:'nominal'},formation_convergence:{physical_settled:true,reason:'settled'}};
    await page.waitForFunction(()=>document.getElementById('formation-settled').textContent==='已实际收敛');
    mission={...mission,b_control_online:false,formation_runtime_stale:true,formation_convergence:{physical_settled:false,reason:'b_control_stale'}};
    await page.waitForFunction(()=>document.getElementById('formation-channel').textContent.includes('离线'));
    assert.ok(await page.locator('#apply-formation').isDisabled());assert.equal(await page.locator('#effective-formation').textContent(),'未知');
    mission={...mission,b_control_online:true,formation_runtime_stale:false};
    await page.waitForFunction(()=>!document.getElementById('formation-shape').disabled);
    await page.locator('#formation-shape').selectOption('column');await page.locator('#formation-shape').dispatchEvent('input');
    await page.locator('#apply-formation').click();
    await page.waitForFunction(()=>document.getElementById('operation-state').textContent.includes('PENDING'));
    const rejectedKey=mission.pending_formation.request_id;
    operations[rejectedKey]={...operations[rejectedKey],state:'REJECTED',reason:'configuration_expired'};
    mission={...mission,pending_formation:null,b_status:{...operations[rejectedKey]}};
    await page.waitForFunction(()=>document.getElementById('formation-status-reason').textContent.includes('configuration_expired'));
    assert.ok((await page.locator('#operation-log').textContent()).includes('REJECTED'));
    assert.ok(!(await page.locator('#formation-settled').textContent()).includes('已实际收敛'));
    mission={...mission,state:'FAILED',manual_intervention_required:true,reason:'cleanup_unverified',vehicle_results:{Drone1:{landing_confirmed:false,disarmed:false,api_control_released:false}}};
    await page.locator('#recovery-land').waitFor();assert.ok(await page.locator('#start-mission').isDisabled());
    assert.ok(await page.locator('#prepare-next-mission').isDisabled());
    await page.locator('#recovery-check').click();await page.waitForFunction(()=>document.getElementById('recovery-notice').textContent.includes('cleanup_unverified'));
    assert.ok((await page.locator('#vehicle-cleanup').textContent()).includes('API 释放 未确认'));
    mission={...mission,state:'READY',manual_intervention_required:false,reason:''};await page.waitForFunction(()=>!document.getElementById('start-mission').disabled);
    mission={...mission,state:'STOPPED'};await page.waitForFunction(()=>!document.getElementById('prepare-next-mission').disabled);
    await page.locator('[data-page=planning]').click();
    page.once('dialog',dialog=>dialog.dismiss());await page.locator('#prepare-next-mission').click();
    assert.equal(posts.filter(item=>item.path.endsWith('/apply')).length,0,'Cancelling next-run preparation must not apply or reset');
    mission={...mission,state:'READY'};await page.waitForFunction(()=>!document.getElementById('start-mission').disabled);
    // Version changes must disable old task launch, even though it remains READY.
    caps.spawn_revision=5;await page.locator('[data-page=settings]').click();await page.locator('#connect-operator').click();await page.waitForFunction(()=>document.getElementById('operator-connection').textContent==='任务 API 已连接');await page.waitForFunction(()=>document.getElementById('start-mission').disabled);
    caps.spawn_revision=4;
    spawnPending=true;caps.spawn_verified=false;
    await page.locator('[data-page=settings]').click();await page.locator('#connect-operator').click();
    await page.locator('[data-page=planning]').click();
    await page.waitForFunction(()=>document.getElementById('spawn-status').textContent.includes('应用中'));
    assert.ok(await page.locator('#create-mission').isDisabled());assert.ok(await page.locator('#spawn-apply').isDisabled());
    await page.waitForFunction(()=>document.getElementById('request-progress-state').textContent==='等待后端响应');
    spawnPhase='VERIFYING';
    await page.waitForFunction(()=>document.getElementById('spawn-status').textContent.includes('复核中'));
    spawnPending=false;caps.spawn_verified=true;
    await page.waitForFunction(()=>document.getElementById('spawn-status').textContent==='已实测验证 · v4');
    spawnPending=true;spawnPhase='APPLYING';caps.spawn_verified=false;
    await page.locator('[data-page=settings]').click();await page.locator('#connect-operator').click();
    await page.waitForFunction(()=>document.getElementById('spawn-status').textContent.includes('应用中'));
    spawnPending=false;spawnFailed=true;
    await page.waitForFunction(()=>document.getElementById('spawn-status').textContent.includes('应用失败'));
    await page.waitForFunction(()=>document.getElementById('spawn-message').textContent.includes('verification_failed'));
    assert.ok(await page.locator('#create-mission').isDisabled());
    spawnPending=false;spawnFailed=false;spawnPhase='APPLYING';caps.spawn_verified=true;
    await page.locator('#connect-operator').click();
    await page.waitForFunction(()=>document.getElementById('spawn-status').textContent==='已实测验证 · v4');
    await page.locator('[data-page=monitor]').click();await page.locator('.monitor-tile').first().waitFor();assert.equal(await page.locator('.monitor-tile').count(),5);
    console.log('Checking cameras');
    assert.equal(await page.locator('.monitor-tile:visible').count(),1,'Unchecked cameras should be hidden');
    for(const name of names.slice(1))await page.locator(`input[data-camera-vehicle=${name}][data-camera-view=first]`).check();
    await page.waitForFunction(()=>document.querySelectorAll('.monitor-tile:not([hidden])').length===5);
    const auxiliary=await page.locator('.monitor-small').evaluateAll(nodes=>nodes.map(node=>{const r=node.getBoundingClientRect();return {x:r.x,y:r.y,width:r.width,height:r.height};}));
    assert.equal(auxiliary.length,4);
    assert.ok(Math.abs(auxiliary[0].y-auxiliary[1].y)<1 && auxiliary[1].x>auxiliary[0].x,'Auxiliary cameras should form two columns');
    assert.ok(auxiliary[2].y>auxiliary[0].y && Math.abs(auxiliary[2].y-auxiliary[3].y)<1,'Auxiliary cameras should form two rows');
    await page.screenshot({path:path.join(out,'monitor-balanced.png'),fullPage:true});
    await page.locator('.monitor-tile[data-vehicle=Drone3]').click();await page.waitForFunction(()=>document.querySelector('.monitor-main').dataset.vehicle==='Drone3');
    const frameBefore=await page.locator('#camera-list').boundingBox();await page.locator('#monitor-expand').click();const frameAfter=await page.locator('#camera-list').boundingBox();
    assert.ok(Math.abs(frameBefore.height-frameAfter.height)<1&&Math.abs(frameBefore.width-frameAfter.width)<1);assert.equal(await page.locator('.monitor-tile:visible').count(),1);assert.equal(await page.evaluate(()=>document.fullscreenElement),null);
    assert.ok(await page.locator('.console-sidebar').isVisible());assert.ok(await page.locator('.console-inspector').isVisible());
    await page.screenshot({path:path.join(out,'monitor.png'),fullPage:true});await page.keyboard.press('Escape');assert.equal(await page.locator('.monitor-tile:visible').count(),5);
    await page.locator('.monitor-tile[data-vehicle=Drone5]').dblclick();assert.equal(await page.locator('.monitor-tile:visible').count(),1);await page.keyboard.press('Escape');
    for(const name of names.slice(1))await page.locator(`input[data-camera-vehicle=${name}][data-camera-view=first]`).uncheck();
    assert.equal(await page.locator('.monitor-tile:visible').count(),1);
    await page.locator('#monitor-view').selectOption('third');assert.equal(selected.length,1,'Display-view switch must not silently increase capture budget');
    assert.equal(await page.locator('.monitor-tile:visible').count(),0);
    // Explicitly select Drone1's third view and verify the live image keeps updating while enlarged.
    await page.locator('input[data-camera-vehicle=Drone1][data-camera-view=third]').check();
    await page.waitForFunction(()=>document.querySelectorAll('img[data-camera-frame]').length===2);
    await page.locator('.monitor-tile[data-vehicle=Drone1]').click();await page.waitForFunction(()=>document.querySelector('.monitor-main').dataset.vehicle==='Drone1');
    await page.locator('#monitor-expand').click();
    await page.waitForFunction(()=>document.querySelector('.monitor-main [data-display-view=third] img')?.dataset.objectUrl);
    const previousImage=await page.locator('.monitor-main [data-display-view=third] img').getAttribute('src');
    await page.waitForFunction(previous=>document.querySelector('.monitor-main [data-display-view=third] img')?.src!==previous,previousImage);
    await page.keyboard.press('Escape');assert.equal(selected.length,2);
    assert.ok(await page.locator('#camera-lightbox').isHidden());
    await page.locator('[data-page=mapping]').click();await page.locator('#page-mapping #mapping-stage').waitFor();await page.locator('#mapping-top').click();await page.locator('#mapping-fit').click();
    // All five shapes become submittable only when capability payload opens them.
    caps.shapes=['line','column','vee','diamond','ring'];await page.locator('[data-page=settings]').click();await page.locator('#connect-operator').click();await page.waitForFunction(()=>!document.querySelector('#formation-shape option[value=diamond]').disabled);
    await page.locator('[data-page=formation]').click();for(const shape of ['diamond','ring']){await page.locator('#formation-shape').selectOption(shape);await page.locator('#formation-shape').dispatchEvent('input');assert.equal(await page.locator('#console-shape-preview svg').count(),1);}
    for(const viewport of [{width:1280,height:900},{width:800,height:1000},{width:390,height:844}]){await page.setViewportSize(viewport);for(const key of ['overview','planning','formation','monitor','mapping','logs','settings']){await page.locator(`[data-page=${key}]`).click();await page.waitForFunction(k=>document.getElementById('page-'+k).hidden===false,key);const dimensions=await page.evaluate(()=>({width:document.documentElement.clientWidth,scroll:document.documentElement.scrollWidth}));assert.ok(dimensions.scroll<=dimensions.width+1,`${viewport.width} ${key}: ${JSON.stringify(dimensions)}`);}}
    await page.route('**/api/v1/capabilities',route=>route.abort('connectionrefused'));
    await page.waitForFunction(()=>document.getElementById('operator-connection').textContent.includes('失联'),{},{timeout:15000});
    assert.ok(await page.locator('#start-mission').isDisabled());assert.ok(await page.locator('#create-mission').isDisabled());assert.ok(await page.locator('#prepare-next-mission').isDisabled());
    assert.ok((await page.locator('#console-feedback').textContent()).includes('最后记录'));
    await page.unroute('**/api/v1/capabilities');await page.locator('#connect-operator').click();
    await page.waitForFunction(()=>document.getElementById('operator-connection').textContent==='任务 API 已连接');
    await page.locator('#disconnect-operator').click();assert.ok(await page.locator('#start-mission').isDisabled());assert.ok(await page.locator('#create-mission').isDisabled());assert.equal(posts.filter(x=>x.path.endsWith('/start')||x.path.endsWith('/apply')||x.path.endsWith('/recovery-land')).length,0,'Test did not request any flight or spawn application');
    assert.deepEqual(errors,[]);
    assert.ok((await page.locator('#formation-settled').textContent()).includes('已断开'));
    const logs=await page.locator('#console-log').textContent();assert.ok(!logs.includes('browser-test-only-token-not-a-real-credential'));
    console.log(JSON.stringify({result:'PASS',checks:['seven pages / unique IDs','real component relocation and point-cloud module','spawn version binding / invalidation','preflight elapsed / error / retry','capability-gated three or five shapes','runtime edit with locked goals','invalid_formation error','PENDING / DEFERRED / APPLIED / REJECTED','APPLIED is not physical settlement','B offline / stale / recovery','retained rejection and deferred evidence','observed task time with explicit limitation','five tiles preserve camera budget','in-panel live enlargement / Escape / secondary double click','21 responsive layouts','no token logging','disconnect disables execution','no flight requested'],screenshots:out},null,2));
  }finally{for(const timer of sockets)clearInterval(timer);await browser.close();server.closeAllConnections();server.close();}
})().catch(error=>{console.error(error);server.closeAllConnections();server.close();process.exitCode=1;});

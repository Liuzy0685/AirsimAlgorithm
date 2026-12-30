/* Seven-page shell. Existing controls are moved, never cloned: IDs, listeners and API gates retain one owner. */
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const pages = {
    overview: ['系统总览', 'MISSION CONTROL', '环境、机群与任务状态，均以真实接口回报为准。', '◈'],
    planning: ['任务规划', 'MISSION PLANNING', '编辑出生点、选择终点，完成版本校验与任务预检。', '⌖'],
    formation: ['编队控制', 'FORMATION CONTROL', '选择目标队形，分别查看用户意图、已采用配置和物理收敛。', '⠿'],
    monitor: ['实时监控', 'LIVE MONITORING', '按需采集，切换机位与视角；放大始终限制在监控框内。', '▣'],
    mapping: ['环境建图', 'ENVIRONMENT MAPPING', '在线观测、静态碰撞参考与历史回放分别标识。', '▦'],
    logs: ['运行日志', 'OPERATION LOG', '保留当前会话的真实请求与后端任务事件。', '≡'],
    settings: ['系统设置', 'SYSTEM SETTINGS', '配置服务地址和操作凭据，查看后端开放能力。', '⚙'],
  };
  const shapeLabels = { line: '横队', column: '纵队', vee: 'V 字队', diamond: '菱形', ring: '环形', single: '单机' };
  let activePage = 'overview', mainVehicle = '', view = 'first', expanded = false, cameraClickTimer;
  let caps = null, telemetry = null, mission = null, mapInfo = null;
  let cameraSelection=[];
  const requests = new Map(), history = [], progressHistory = [];
  let latestRequest = null, lastMissionSignature = '';
  const missionObservations=new Map();
  const main = document.querySelector('main');
  const legacy = {
    connection: document.querySelector('.connection-panel'), summary: document.querySelector('.summary-grid'),
    mapping: document.querySelector('.mapping-panel'), map: document.querySelector('.map-panel'),
    capabilities: document.querySelector('.capabilities-panel'), spawn: $('spawn-panel'),
    mission: document.querySelector('.mission-panel'), lifecycle: document.querySelector('.lifecycle-panel'),
    formation: document.querySelector('.formation-status-panel'), telemetry: document.querySelector('.telemetry-panel'),
    cameras: document.querySelector('.cameras-panel'), lightbox: $('camera-lightbox'),
  };
  const oldTopbar = document.querySelector('.topbar');
  const pills = oldTopbar.querySelector('.topbar-actions');
  oldTopbar.remove();
  document.body.classList.add('operator-console');
  const nav = document.createElement('aside'); nav.className = 'console-sidebar'; nav.setAttribute('aria-label', '主导航');
  nav.innerHTML = `<a class="console-brand" href="#overview"><span class="brand-mark">✣</span><span class="nav-copy">无人机协同控制<small>SWARM OPERATIONS</small></span></a><p class="nav-caption nav-copy">工作空间 <span>01</span></p><nav>${Object.entries(pages).map(([key,[title,,,icon]])=>`<a href="#${key}" data-page="${key}" title="${title}"><span class="nav-icon" aria-hidden="true">${icon}</span><span class="nav-copy">${title}</span></a>`).join('')}</nav><div class="console-sidebar-bottom"><span class="nav-copy">真实接口 · 操作工作台</span><button id="console-collapse" type="button" aria-expanded="true" aria-label="收起导航"><span>⇤</span><span class="nav-copy">收起导航栏</span></button></div>`;
  document.body.prepend(nav);
  const shell = document.createElement('div'); shell.className = 'console-shell'; document.body.append(shell);
  const header = document.createElement('header'); header.className = 'console-topbar';
  header.innerHTML = '<div class="console-breadcrumb">工作空间 <span>/</span><strong id="console-breadcrumb">系统总览</strong></div><div class="console-global-status"><span id="console-simulator" class="status-pill offline">仿真待确认</span><a class="settings-link" href="#settings" aria-label="系统设置">⚙</a></div>';
  header.querySelector('.console-global-status').prepend(pills); shell.append(header, main);
  // Detach the legacy panels before clearing their old layout wrappers.
  Object.values(legacy).forEach(node=>node?.remove());
  main.replaceChildren(); main.className = 'console-main';
  main.innerHTML = `<div class="console-page-heading"><div><p id="console-eyebrow" class="eyebrow"></p><h1 id="console-title"></h1><p id="console-description" class="subtle"></p></div><a class="secondary-button console-settings-button" href="#settings">连接设置 ↗</a></div><div id="console-feedback" role="status" class="console-feedback">等待服务连接。请在系统设置中填写 API 地址与令牌。</div><div class="console-workspace"><div class="console-content">${Object.keys(pages).map(key=>`<section id="page-${key}" class="console-page" aria-label="${pages[key][0]}" hidden></section>`).join('')}</div><aside class="console-inspector" aria-label="机群状态与任务操作"><div id="console-fleet-slot"></div><div id="console-lifecycle-slot"></div></aside></div>`;
  const append = (id, ...nodes) => $(id).append(...nodes.filter(Boolean));
  append('page-overview', legacy.summary);
  const mappingSlot = document.createElement('div'); mappingSlot.id = 'overview-mapping-slot'; append('page-overview', mappingSlot);
  append('overview-mapping-slot',legacy.mapping);
  const progress = document.createElement('section'); progress.className = 'panel console-progress';
  progress.innerHTML = '<div class="panel-heading"><h2>任务进展</h2><a href="#planning">前往任务规划 →</a></div><p id="console-task-progress">尚未读取任务状态</p><p id="console-task-elapsed" class="muted">等待任务时间信息</p><p class="muted">进展按真实任务状态展示，不生成完成百分比。后端尚无完整起止时间时，只记录本页连续观测耗时，不冒充完整飞行耗时。</p><div id="console-task-steps" class="console-task-steps"></div><div id="console-overview-slots"></div>';
  append('page-overview', progress);
  const mapSlot = document.createElement('div'); mapSlot.id = 'planning-map-slot'; append('page-planning', mapSlot, legacy.spawn, legacy.mission);
  append('planning-map-slot',legacy.map);
  const requestPanel = document.createElement('section'); requestPanel.className = 'panel console-request-panel';
  requestPanel.innerHTML = '<div class="panel-heading"><h2>预检与配置请求进展</h2><span id="request-progress-state">尚未请求</span></div><div class="console-request-meta"><strong id="request-progress-label">等待显式操作</strong><span id="request-progress-time">耗时 —</span></div><div id="request-progress-bar" class="console-loading-track"></div><p id="request-progress-detail" class="muted">按后端实际响应更新。没有阶段回报时仅显示等待，不推测内部检查已完成。</p><ol id="request-progress-history" class="console-request-history"></ol><a href="#logs">查看请求记录与错误详情 →</a>';
  append('page-planning', requestPanel);
  const formationPanel = document.createElement('section'); formationPanel.className = 'panel console-formation-editor';
  formationPanel.innerHTML = '<div class="panel-heading"><h2>目标队形</h2><span id="console-leader" class="muted">领航机待确认</span></div><div id="formation-form-slot"></div><div class="console-shape-heading"><h3 id="console-shape-title">等待能力接口</h3><span id="console-shape-support" class="muted">暂不可用</span></div><div id="console-shape-preview" class="console-shape-preview"></div><p class="muted">仅表示结构示意，非实际位置或已验证可飞路径。队形可提交性由后端能力与任务状态共同决定。</p><div id="formation-action-slot" class="button-row"></div>';
  const formationBlock = document.querySelector('.formation-block');
  append('page-formation', formationPanel, legacy.formation);
  append('formation-form-slot', formationBlock);
  append('formation-action-slot', $('apply-formation'));
  const slotsPanel = document.createElement('section'); slotsPanel.className = 'panel'; slotsPanel.innerHTML='<div class="panel-heading"><h2>实际位置与目标槽位</h2></div><div id="console-slot-table" class="console-table-wrap">等待任务预检与遥测。</div>';
  const formationMapSlot = document.createElement('div'); formationMapSlot.id='formation-map-slot';
  append('page-formation',slotsPanel,formationMapSlot);
  append('page-monitor',legacy.cameras);
  const monitorControls=document.createElement('div'); monitorControls.className='console-monitor-controls';
  monitorControls.innerHTML='<label>显示视角 <select id="monitor-view"><option value="first">第一视角</option><option value="third">第三视角</option></select></label><button id="monitor-expand" type="button" class="secondary-button" aria-pressed="false">主画面铺满监控框 ↗</button><span class="muted">单击切换主机，双击框内放大；仅采集下方勾选视角。</span>';
  legacy.cameras.querySelector('.panel-heading').after(monitorControls);
  legacy.cameras.querySelector('.camera-toolbar').before($('camera-list'));
  const mappingDetailsSlot=document.createElement('div');mappingDetailsSlot.id='mapping-detail-slot';append('page-mapping',mappingDetailsSlot);
  const logPanel=document.createElement('section');logPanel.className='panel';
  logPanel.innerHTML='<div class="panel-heading"><h2>当前会话运行记录</h2><button id="console-clear-log" class="secondary-button" type="button">清空本页记录</button></div><p class="muted">仅记录真实接口请求与后端事件，最多保留 200 条。令牌和请求正文不写入日志。</p><div id="console-log" role="log"></div>';
  append('page-logs',logPanel,$('operation-log'));
  const diagnosticPanel=document.createElement('section');diagnosticPanel.className='panel';diagnosticPanel.innerHTML='<div class="panel-heading"><h2>遥测诊断</h2></div>';
  diagnosticPanel.append(legacy.telemetry.querySelector('.diagnostic-grid'));append('page-logs',diagnosticPanel);
  append('page-settings',legacy.connection,legacy.capabilities);
  append('console-fleet-slot',legacy.telemetry);append('console-lifecycle-slot',legacy.lifecycle);
  const count=document.createElement('span');count.id='console-fleet-count';count.className='muted';legacy.telemetry.querySelector('.panel-heading').append(count);
  legacy.telemetry.querySelector('h2').textContent='机群实时状态';
  legacy.lightbox.hidden=true;document.body.append(legacy.lightbox);
  const footer=document.createElement('footer');footer.className='console-footer';footer.textContent='World NED · 米 · 所有执行经过任务 API；连接、请求接受与物理完成分别呈现。';shell.append(footer);

  function navigate() {
    const requested=location.hash.slice(1);activePage=Object.hasOwn(pages,requested)?requested:'overview';
    for(const key of Object.keys(pages))$(`page-${key}`).hidden=key!==activePage;
    document.querySelectorAll('[data-page]').forEach(link=>{const current=link.dataset.page===activePage;link.classList.toggle('active',current);if(current)link.setAttribute('aria-current','page');else link.removeAttribute('aria-current');});
    const [title,eyebrow,description]=pages[activePage];$('console-title').textContent=title;$('console-breadcrumb').textContent=title;$('console-eyebrow').textContent=eyebrow;$('console-description').textContent=description;
    append(activePage==='mapping'?'mapping-detail-slot':'overview-mapping-slot',legacy.mapping);
    append(activePage==='formation'?'formation-map-slot':'planning-map-slot',legacy.map);
    legacy.map.classList.toggle('map-readonly',activePage!=='planning');
    window.dispatchEvent(new CustomEvent('uav:page',{detail:{page:activePage}}));
    window.dispatchEvent(new Event('resize'));
    clearTimeout(cameraClickTimer);window.scrollTo(0,0);
  }
  $('console-collapse').addEventListener('click',()=>{const collapsed=document.body.classList.toggle('nav-collapsed');$('console-collapse').setAttribute('aria-expanded',String(!collapsed));window.dispatchEvent(new Event('resize'));});
  window.addEventListener('hashchange',navigate);
  $('map-obstacles').addEventListener('change',()=>legacy.map.classList.toggle('hide-obstacles',!$('map-obstacles').checked));
  const text=(node,value)=>{node.textContent=value;};
  function log(kind,message){history.unshift({time:new Date().toLocaleTimeString('zh-CN',{hour12:false}),kind,message});if(history.length>200)history.pop();renderLogs();}
  function renderLogs(){const root=$('console-log');root.replaceChildren();if(!history.length){text(root,'暂无本页运行记录。');return;}for(const item of history){const row=document.createElement('div');row.className='console-log-row';for(const value of [item.time,item.kind,item.message]){const span=document.createElement('span');text(span,value);row.append(span);}root.append(row);}}
  $('console-clear-log').addEventListener('click',()=>{history.length=0;renderLogs();});
  window.addEventListener('uav:request',event=>{
    const detail=event.detail;
    if(detail.phase==='start')requests.set(detail.id,detail);
    else{requests.delete(detail.id);if(detail.interactive||!detail.ok)log(detail.ok?'请求完成':'请求失败',`${detail.label} · ${detail.ok?'后端已响应':detail.error} · ${(detail.elapsedMs/1000).toFixed(1)} s${detail.requestId?' · '+detail.requestId:''}`);}
    if(detail.interactive){latestRequest=detail;if(detail.phase!=='start'){progressHistory.push(detail);if(progressHistory.length>12)progressHistory.shift();}}
    renderRequests();
  });
  function renderRequests(){
    const active=[...requests.values()].filter(x=>x.interactive);const current=active.at(-1)||latestRequest;
    if(!current)return;
    const waiting=current.phase==='start',seconds=(waiting?(performance.now()-current.startedAt):current.elapsedMs)/1000;
    $('request-progress-state').textContent=waiting?'等待后端响应':current.ok?'已收到结果':'请求失败';
    $('request-progress-label').textContent=current.label;$('request-progress-time').textContent=`${waiting?'已等待':'耗时'} ${seconds.toFixed(1)} s`;
    $('request-progress-bar').classList.toggle('busy',waiting);requestPanel.setAttribute('aria-busy',String(waiting));
    $('request-progress-detail').textContent=waiting?(seconds>30?'等待超过 30 秒；后端可能仍在工作，请勿重复应用或起飞。可查看运行日志与原操作状态。':'正在等待真实响应。当前接口未报告内部阶段，不推测相机、网格或时效检查已完成。'):(current.ok?'本次请求已返回。配置应用、起飞、降落等仍须以操作与逐机回执为准。':`${current.error}。修正原因后可从原入口重试；未知执行结果须先查询原操作。`);
    const list=$('request-progress-history');list.replaceChildren();for(const item of progressHistory.slice(-6)){const li=document.createElement('li');li.textContent=`${item.ok?'✓':'!'} ${item.label} · ${item.ok?'后端已返回':'失败'} · ${(item.elapsedMs/1000).toFixed(1)} s`;list.append(li);}
    if(waiting){$('console-feedback').textContent=`${current.label} · 已等待 ${seconds.toFixed(1)} s · 等待后端响应`;$('console-feedback').className='console-feedback pending';}
  }
  const mirror=new MutationObserver(records=>{for(const record of records){const node=record.target.nodeType===Node.TEXT_NODE?record.target.parentElement:record.target;if(node?.closest('#operator-message,#request-message,#spawn-message')){const source=node.closest('#operator-message,#request-message,#spawn-message');if(source.textContent.trim()){$('console-feedback').textContent=source.textContent;$('console-feedback').className=`console-feedback ${source.classList.contains('error')?'error':''}`;}}}});
  for(const node of [$('operator-message'),$('request-message'),$('spawn-message')])mirror.observe(node,{childList:true,subtree:true,characterData:true});
  function vector(value){return Array.isArray(value)&&value.length===3&&value.every(Number.isFinite)?value.map(x=>x.toFixed(2)).join(', '):'—';}
  function freshFrame(){const at=Number(telemetry?.timestamp);return telemetry?.status!=='OFFLINE'&&Number.isFinite(at)&&Date.now()-at>=0&&Date.now()-at<=2000;}
  function renderFleet(){
    const fresh=freshFrame(),drones=telemetry?.drones||{},names=caps?.vehicle_names||Object.keys(drones);
    const valid=names.filter(n=>fresh&&drones[n]?.valid&&Number.isFinite(Number(drones[n]?.received_at_unix_ms))&&Date.now()-Number(drones[n].received_at_unix_ms)<=2000);
    $('console-fleet-count').textContent=names.length?`${valid.length} / ${names.length} 有效`:'等待机群列表';
    if(!fresh&&telemetry){$('data-status').textContent='数据已过期';document.querySelectorAll('.drone-card .badge').forEach(node=>{node.textContent='过期';node.className='badge invalid';});}
    if(names.length&&!document.querySelector('#drone-list .drone-card')){$('drone-list').replaceChildren(...names.map(name=>{const p=document.createElement('div');p.className='console-fleet-waiting';p.textContent=`${name} · 等待遥测`;return p;}));}
    $('console-simulator').textContent=valid.length?'仿真状态有新数据':'仿真待确认';$('console-simulator').className=`status-pill ${valid.length?'online':'offline'}`;
  }
  function renderSlots(){
    const names=caps?.vehicle_names||Object.keys(telemetry?.drones||{});const targets=mission?.formation_runtime_stale?{}:mission?.formation_runtime?.slot_targets_ned_m||{};
    const preview=mapInfo?.slots||{};const root=$('console-slot-table');root.replaceChildren();if(!names.length){root.textContent='等待能力、任务预检和遥测。';return;}
    const table=document.createElement('table');table.className='console-slot-table';const head=table.createTHead().insertRow();for(const label of ['无人机','实际位置 NED / m','后端目标槽位 / m','位置差 / m']){const th=document.createElement('th');th.textContent=label;head.append(th);}const body=table.createTBody();
    for(const name of names){const drone=telemetry?.drones?.[name],actual=freshFrame()&&drone?.valid?drone.position_ned_m:null,target=targets[name]||preview[name];const error=Array.isArray(actual)&&Array.isArray(target)&&actual.length===3&&target.length===3?Math.hypot(...actual.map((v,i)=>v-target[i])):null;const row=body.insertRow();for(const value of [name,vector(actual),`${vector(target)}${target&&!targets[name]?'（名义）':''}`,Number.isFinite(error)?error.toFixed(2):'—'])row.insertCell().textContent=value;}
    root.append(table);
  }
  function shapeSVG(shape){
    const ring=Array.from({length:5},(_,i)=>[50+28*Math.cos(-Math.PI/2+i*2*Math.PI/5),35+26*Math.sin(-Math.PI/2+i*2*Math.PI/5)]);
    const points={line:[[50,36],[20,36],[35,36],[65,36],[80,36]],column:[[50,10],[50,23],[50,36],[50,49],[50,62]],vee:[[50,12],[35,32],[65,32],[20,52],[80,52]],diamond:[[50,10],[76,35],[50,60],[24,35],[50,35]],ring,single:[[50,35]]}[shape];
    if(!points)return '<p>当前形状尚无示意图；以接口回报为准。</p>';
    const path=shape==='ring'?'<ellipse cx="50" cy="35" rx="28" ry="26"/>':`<path d="${shape==='diamond'?'M50 10 L76 35 L50 60 L24 35 Z':points.slice(1).map(p=>`M${points[0][0]} ${points[0][1]} L${p[0]} ${p[1]}`).join(' ')}"/>`;
    return `<svg viewBox="0 0 100 76" role="img" aria-label="队形结构示意"><g fill="none" stroke="#b2d4c5" stroke-width=".6" stroke-dasharray="1.8 1.8">${path}</g>${points.map(([x,y],i)=>`<g><circle cx="${x}" cy="${y}" r="${i?3:4}" fill="${i?'#9abdab':'#21866d'}"/><text x="${x}" y="${y+8}" text-anchor="middle" font-size="3" fill="#6d8e7f">${i?'跟随 '+i:'领航'}</text></g>`).join('')}</svg>`;
  }
  function renderShape(){const shape=$('formation-shape').value;const available=caps?.supports?.initial_formation!==false&&caps?.shapes?.includes(shape);$('console-shape-title').textContent=`${shapeLabels[shape]||shape||'队形'} · 结构示意`;$('console-shape-preview').innerHTML=caps&&shape?shapeSVG(shape):'<p>等待能力接口</p>';$('console-shape-support').textContent=available?'后端已开放；执行仍需预检':caps?.supports?.initial_formation===false?'当前为单机，不适用':'当前后端暂不可用';}
  $('formation-shape').addEventListener('input',renderShape);
  window.addEventListener('uav:capabilities',event=>{caps=event.detail;$('console-leader').textContent=caps?.leader?`${caps.leader} · 领航`:'领航机待确认';renderFleet();renderShape();renderSlots();});
  window.addEventListener('uav:telemetry',event=>{telemetry=event.detail;renderFleet();renderSlots();});
  window.addEventListener('uav:map-overlays',event=>{mapInfo=event.detail;const map=mapInfo.map;legacy.map.querySelector('.map-note').textContent=map?`World NED：X 北、Y 东、Z 下，单位米。地图 ${map.map_id} · 版本 ${map.map_revision}。地图范围与可编辑出生区域分别显示；障碍参考和名义槽位不证明路径可飞。`:'等待真实地图。地图范围、障碍与出生区域均由接口提供。';renderSlots();});
  window.addEventListener('uav:mission',event=>{mission=event.detail;const signature=JSON.stringify([mission?.mission_id,mission?.revision,mission?.state,mission?.reason]);if(signature!==lastMissionSignature){lastMissionSignature=signature;log('任务状态',mission?`${mission.mission_id} · ${mission.state}${mission.reason?' · '+mission.reason:''}`:'已断开');}const label=$('mission-state').textContent;$('console-task-progress').textContent=mission?`${label} · ${mission.mission_id}`:'尚未读取任务状态';$('console-task-steps').replaceChildren(...['预检与创建','起飞','执行','降落与清理'].map(step=>{const node=document.createElement('span');node.textContent=step;return node;}));renderShape();renderSlots();});

  function cameraLayout(){
    const root=$('camera-list'),all=[...root.querySelectorAll('.monitor-tile')];if(!all.length)return;
    const selectedNames=new Set(cameraSelection.filter(item=>item.view===view).map(item=>item.vehicle));
    const tiles=all.filter(tile=>selectedNames.has(tile.dataset.vehicle));
    all.forEach(tile=>{tile.hidden=!selectedNames.has(tile.dataset.vehicle);});
    root.querySelector('.monitor-selection-empty')?.remove();
    if(!tiles.length){const empty=document.createElement('p');empty.className='monitor-selection-empty';empty.textContent=`当前${view==='first'?'第一':'第三'}视角未勾选画面。请在下方选择，或切换显示视角。`;root.append(empty);}
    if(!tiles.some(tile=>tile.dataset.vehicle===mainVehicle))mainVehicle=tiles[0]?.dataset.vehicle||'';
    const mainTile=tiles.find(tile=>tile.dataset.vehicle===mainVehicle);if(mainTile&&root.firstElementChild!==mainTile)root.prepend(mainTile);
    for(const tile of all){const isMain=tile===mainTile;tile.classList.toggle('monitor-main',isMain);tile.classList.toggle('monitor-small',!isMain);tile.querySelectorAll('[data-display-view]').forEach(card=>{card.hidden=card.dataset.displayView!==view;});const label=tile.querySelector('[data-tile-title]');if(label)label.textContent=`${tile.dataset.vehicle}${isMain?' · 主画面':''}`;}
    root.dataset.visibleCount=String(tiles.length);root.classList.add('console-monitor-grid');root.classList.toggle('expanded',expanded&&tiles.length>0);
    $('monitor-expand').disabled=tiles.length===0;$('monitor-expand').textContent=expanded?'恢复所选分屏 ⊞':'主画面铺满监控框 ↗';$('monitor-expand').setAttribute('aria-pressed',String(expanded));
  }
  $('monitor-view').addEventListener('change',()=>{view=$('monitor-view').value;cameraLayout();});
  $('monitor-expand').addEventListener('click',()=>{expanded=!expanded;cameraLayout();});
  $('camera-list').addEventListener('click',event=>{const tile=event.target.closest('.monitor-tile');if(!tile)return;clearTimeout(cameraClickTimer);if(event.detail===0){mainVehicle=tile.dataset.vehicle;cameraLayout();}else if(event.detail===1)cameraClickTimer=setTimeout(()=>{mainVehicle=tile.dataset.vehicle;cameraLayout();},250);});
  $('camera-list').addEventListener('dblclick',event=>{const tile=event.target.closest('.monitor-tile');if(!tile)return;clearTimeout(cameraClickTimer);mainVehicle=tile.dataset.vehicle;expanded=!expanded;cameraLayout();});
  document.addEventListener('keydown',event=>{if(event.key==='Escape'&&expanded){expanded=false;cameraLayout();$('monitor-expand').focus();}});
  window.addEventListener('uav:camera-rendered',event=>{cameraSelection=event.detail?.selected||[];cameraLayout();});
  window.addEventListener('uav:disconnected',()=>{caps=null;mission=null;telemetry=null;mapInfo=null;renderFleet();renderShape();renderSlots();$('console-task-progress').textContent='已断开，历史任务未作为当前执行状态';});
  function renderMissionTime(){
    if(!mission){$('console-task-elapsed').textContent='等待任务时间信息';return;}
    const entry=missionObservations.get(mission.mission_id);
    const created=Number(mission.created_at_unix_ms);
    const origin=Number.isFinite(created)&&created>0?`后端创建时间 ${new Date(created).toLocaleString('zh-CN',{hour12:false})}；`:'';
    $('console-task-elapsed').textContent=origin+(entry?`本页连续观测 ${((entry.end-entry.start)/1000).toFixed(1)} s${entry.terminal?'（终态已停止计时）':''}；完整执行耗时后端暂未提供。`:'完整执行耗时后端暂未提供。');
  }
  window.addEventListener('uav:mission',event=>{
    const item=event.detail;if(!item)return;
    let entry=missionObservations.get(item.mission_id);
    const terminal=['COMPLETED','STOPPED','FAILED','INTERRUPTED'].includes(item.state);
    if(!entry){entry={start:performance.now(),end:performance.now(),terminal};missionObservations.set(item.mission_id,entry);}
    if(!entry.terminal){entry.end=performance.now();entry.terminal=terminal;}
    renderMissionTime();
  });
  window.addEventListener('uav:disconnected',()=>{missionObservations.clear();renderMissionTime();});
  window.addEventListener('uav:capabilities',()=>{missionObservations.clear();renderMissionTime();});
  setInterval(()=>{renderFleet();if(activePage==='formation')renderSlots();renderRequests();},500);
  renderLogs();renderShape();navigate();
})();

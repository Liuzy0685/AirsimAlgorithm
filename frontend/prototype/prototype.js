(() => {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const pages = {
    overview: ['系统总览', 'MISSION CONTROL', '掌握环境、机群与任务，让每一步操作都有依据。', '◈'],
    planning: ['任务规划', 'MISSION PLANNING', '先编辑本地草稿，再依次校验、应用出生点和预检任务。', '⌖'],
    formation: ['编队控制', 'FORMATION CONTROL', '选择编队意图，明确区分目标队形与实际飞行状态。', '⠿'],
    monitor: ['实时监控', 'LIVE MONITORING', '聚焦主视角，按需查看五机画面。', '▣'],
    mapping: ['环境建图', 'ENVIRONMENT MAPPING', '查看激光雷达观测，保留地图与传感器数据的来源边界。', '▦'],
    logs: ['运行日志', 'OPERATION LOG', '追踪操作、请求与执行结果。', '≡'],
    settings: ['系统设置', 'SYSTEM SETTINGS', '集中管理服务连接与操作凭据。', '⚙'],
  };
  const draft = {vehicle: 0, tool: 'spawn', starts: Array.from({length: 5}, () => [null, null]), goal: [null, null], shape: 'vee', spacing: 3, mainCamera: 0, view: 'first', monitorExpanded: false, settings: {api: 'http://127.0.0.1:8790/api/v1', camera: '', token: ''}, logs: []};
  // Prototype choices only. Runtime availability and API shape IDs must come from capabilities during integration.
  const formationShapes = {line:'横队', column:'纵队', vee:'V 字队', diamond:'菱形', ring:'环形'};
  let noticeTimer;
  let cameraClickTimer;
  let activePage = '';
  const numeric = (v) => Number.isFinite(v) ? v.toFixed(1) : '';
  const missing = (v) => Number.isFinite(v) ? v.toFixed(1) : '—';
  const button = (label, go, cls = '') => `<button class="button ${cls}" data-go="${go}">${label}</button>`;
  const disabled = (label, title = '原型未接入真实后端，暂不可用') => `<button class="button" disabled title="${title}">${label}</button>`;
  function toast(message) { $('notice').textContent = message; $('notice').hidden = false; clearTimeout(noticeTimer); noticeTimer = setTimeout(() => { $('notice').hidden = true; }, 4500); }
  function log(message) { draft.logs.unshift({time: new Date().toLocaleTimeString('zh-CN', {hour12: false}), message}); }
  function panel(title, content, extra = '') { return `<section class="panel"><div class="panel-heading"><h2>${title}</h2>${extra}</div>${content}</section>`; }
  function map(variant = 'overview') {
    return `<div class="spatial-map" id="spatial-map"><div class="grid-plane"></div><div class="map-top-label"><span class="map-chip">${variant === 'mapping' ? 'LiDAR · 未连接' : '环境图层 · 未连接'}</span><span class="map-chip">空间网格示意 · 非真实地图</span></div><div class="map-empty"><span class="empty-symbol">⌖</span><h3>等待真实${variant === 'mapping' ? '激光雷达观测' : '环境数据'}</h3><p>连接服务后展示地图与机位<br>当前不生成模拟障碍物或飞行轨迹</p>${button('前往连接设置 ↗', 'settings')}</div><div class="compass"><span>北 N</span><strong>↑</strong><span>东 E →</span></div><div class="map-tool-stack"><button data-map-view="flat" title="查看俯视布局示意" aria-label="俯视布局示意">⊞</button><button data-map-view="space" title="复位布局示意" aria-label="复位布局示意">⌂</button></div></div><div class="map-meta"><span>地图版本 — · 资产哈希 —</span><span>机位 — · 航迹 — · 更新 —</span></div><div class="legend"><span><i></i>实时机位</span><span><i></i>飞行轨迹</span><span><i></i>目标槽位</span><span><i></i>障碍参考</span></div>`;
  }
  function overview() {
    const stats = [['在线无人机', '—', '/ 5', '等待真实遥测', '✣'], ['任务状态', '未连接', '', '尚未读取任务接口', '◷'], ['当前队形', '—', '', '等待后端实际状态', '⠿'], ['任务进度', '—', '%', '暂无任务进度证据', '↗']];
    return `<div class="stats-row">${stats.map(([title,value,unit,helper,icon]) => `<article class="stat"><div class="stat-top">${title}<span class="stat-symbol">${icon}</span></div><strong>${value}<small>${unit}</small></strong><p>${helper}</p></article>`).join('')}</div>${panel('环境与飞行态势', map(), '<div class="map-header-actions"><span class="quiet-tag">等待服务</span><div class="segment"><button class="active" data-map-view="space">三维</button><button data-map-view="flat">俯视</button></div></div>')}<div class="bottom-grid">${panel('任务进展', '<div class="task-empty">尚未加载任务<div class="progress-track"></div><div class="progress-labels"><span>待预检</span><span>待启动</span><span>执行中</span><span>已清理</span></div></div>', button('规划任务 →','planning'))}${panel('操作动态', '<div class="activity-row"><i class="dot"></i><div>等待真实任务事件<small>不会将请求已接受显示为任务已完成</small></div></div>', button('查看日志 →','logs'))}</div>`;
  }
  function coordinateTable() {
    return `<table class="draft-table"><thead><tr><th>草稿无人机</th><th>X 北 / m</th><th>Y 东 / m</th><th>Z 下 / m</th><th>状态</th></tr></thead><tbody>${draft.starts.map((p, i) => `<tr><td><button class="select-drone ${draft.vehicle===i?'active':''}" data-vehicle="${i}">◉ Drone${i+1}</button></td><td><input type="number" step="0.1" aria-label="Drone${i+1} X 北" data-start="${i},0" value="${numeric(p[0])}" placeholder="未设置"></td><td><input type="number" step="0.1" aria-label="Drone${i+1} Y 东" data-start="${i},1" value="${numeric(p[1])}" placeholder="未设置"></td><td>0.0</td><td class="small-label">未验证</td></tr>`).join('')}</tbody></table>`;
  }
  // Only a draft coordinate viewport, sourced from docs/editable_five_spawns.md.
  // It is not current runtime map metadata or an assertion of clear airspace.
  const project = ([x, y]) => [10 + (y + 16) / 32 * 80, 75 - (x + 5) / 50 * 65];
  function markers() {
    return draft.starts.map((p, i) => {
      if (!p.every(Number.isFinite)) return '';
      const [sx, sy] = project(p);
      return `<g class="draft-handle" data-drag="${i}" tabindex="0" role="img" aria-label="Drone${i+1} 草稿起点，可通过下方坐标输入修改"><circle cx="${sx}" cy="${sy}" r="2.5" fill="${draft.vehicle===i?'#197f6c':'#91b5a5'}" stroke="white" stroke-width=".7"/><text x="${sx+3.4}" y="${sy+1}" class="draft-label">D${i+1}</text></g>`;
    }).join('') + (draft.goal.every(Number.isFinite) ? (()=> {const [x,y] = project(draft.goal); return `<g><circle cx="${x}" cy="${y}" r="2.7" fill="#c39a53" stroke="white" stroke-width=".7"/><text x="${x+4}" y="${y+1}" class="draft-label">目标草稿</text></g>`;})() : '');
  }
  function planning() {
    return panel('任务草稿地图', `<div class="planning-tools"><button class="button ${draft.tool==='spawn'?'active':''}" data-tool="spawn">⌖ 编辑出生点</button><button class="button ${draft.tool==='goal'?'active':''}" data-tool="goal">⚑ 选择目标点</button>${disabled('障碍物图层', '等待真实地图接口，当前无障碍数据')}<span class="helper">点击放置 · 拖动调整</span></div><div class="planning-map"><svg id="draft-map" viewBox="0 0 100 85" aria-label="本地草稿坐标画布"><defs><pattern id="draft-grid" width="5" height="5" patternUnits="userSpaceOnUse"><path d="M 5 0 L 0 0 0 5" fill="none" stroke="#dae7df" stroke-width=".15"/></pattern></defs><rect width="100" height="85" fill="url(#draft-grid)"/><rect x="10" y="10" width="80" height="65" rx="1" fill="none" stroke="#afc8bb" stroke-width=".25" stroke-dasharray="1 1"/><text x="10" y="7" class="draft-label">X 北 ↑ · Y 东 →</text><text x="10" y="81" class="draft-label">X [-5, 45] · Y [-16, 16] m（文档参考范围）</text><g id="draft-markers">${markers()}</g></svg><span class="canvas-tag">本地草稿 · 未经后端验证</span></div><div class="planning-bottom"><p class="helper">选择下方无人机后点击画布放置起点；已有起点可拖动。范围仅参考分支文档，运行时以地图接口为准。</p>${coordinateTable()}<div class="field-row"><label>目标 X 北 / m<input id="target-x" type="number" step="0.1" value="${numeric(draft.goal[0])}" placeholder="点击地图或输入"></label><label>目标 Y 东 / m<input id="target-y" type="number" step="0.1" value="${numeric(draft.goal[1])}" placeholder="点击地图或输入"></label><label>巡航 Z 下 / m<input readonly value="" placeholder="等待后端能力"></label></div><div class="inline-notice">地图版本 — / 出生点配置 — / revision — / 验证状态未确认。草稿不代表实际机位；完整接入后仍须校验、创建、应用与版本绑定。</div><div class="action-row"><button class="button" id="clear-draft">清空本页草稿</button>${disabled('校验出生点')}${disabled('创建并应用出生点')}</div></div>`) + panel('运行时预检', `<div class="preflight-meta"><span>尚未发起预检</span><span>等待时间 —</span></div><div class="indeterminate-placeholder"></div><ol class="phase-list">${['静态出生点校验','仿真连接检查','无人机实际位置读取','相机位姿读取','运行时网格读取与校验','状态时效复查','完成验证'].map(x=>`<li><span class="phase-marker">○</span>${x}<span>待接口确认</span></li>`).join('')}</ol><p class="phase-description" style="margin-top:16px">阶段列表为交互设计。后端未报告的阶段不会标为完成；不提供阶段事件时仅显示“等待后端响应”及实际请求耗时，超时后保留错误与重试入口。</p><div class="action-row" style="padding:0 20px">${disabled('预检任务')}${disabled('创建任务')}</div>`, '<span class="state-chip">暂不可用</span>');
  }
  function formationSVG(shape, labels = false) {
    const ringPoints=Array.from({length:5},(_,i)=>{const angle=-Math.PI/2+i*2*Math.PI/5;return [50+28*Math.cos(angle),35+26*Math.sin(angle)];});
    const points = {line:[[50,36],[20,36],[35,36],[65,36],[80,36]], column:[[50,10],[50,23],[50,36],[50,49],[50,62]], vee:[[50,12],[35,32],[65,32],[20,52],[80,52]], diamond:[[50,10],[76,35],[50,60],[24,35],[50,35]], ring:ringPoints}[shape];
    const outline = shape==='ring' ? '<ellipse cx="50" cy="35" rx="28" ry="26" fill="none" stroke="#bbd5c7" stroke-width=".65" stroke-dasharray="1.8 1.8"/>' : `<path d="${shape==='diamond'?'M50 10 L76 35 L50 60 L24 35 Z M50 10 L50 35':points.slice(1).map(p=>`M${points[0][0]} ${points[0][1]} L${p[0]} ${p[1]}`).join(' ')}" stroke="#bbd5c7" stroke-width=".65" stroke-dasharray="1.8 1.8" fill="none"/>`;
    return `<svg viewBox="0 0 100 76" role="img" aria-label="${formationShapes[shape]}队形示意">${outline}${points.map(([x,y],i)=>`<g><circle cx="${x}" cy="${y}" r="${i?3:4}" fill="${i?'#9abdab':'#21866d'}"/><circle cx="${x}" cy="${y}" r="1.1" fill="white"/>${labels?`<text x="${x}" y="${y+9}" text-anchor="middle" font-size="3.1" fill="#799b89">${i?'跟随 '+i:'领航'}</text>`:''}</g>`).join('')}</svg>`;
  }
  function formation() {
    return panel('目标队形', `<p class="section-intro">从下拉菜单选择一种形状，下方只展示当前队形。实际可用形状、间距限制及修改权限在联调时由能力接口确认。</p><div class="formation-controls"><div class="field-row"><label for="formation-shape">队形形状<select id="formation-shape">${Object.entries(formationShapes).map(([key,title])=>`<option value="${key}" ${draft.shape===key?'selected':''}>${title}</option>`).join('')}</select></label><label>草稿间距 / m<input id="draft-spacing" type="number" min="0.1" step="0.1" value="${draft.spacing}"></label><label>领航机<input disabled placeholder="等待能力接口"></label></div></div><div class="formation-preview-heading"><h3 id="selected-formation-title">${formationShapes[draft.shape]} · 结构示意</h3><span class="small-label">5 个参考槽位</span></div><div class="formation-canvas"><span class="map-chip">队形结构示意 · 非地理坐标</span>${formationSVG(draft.shape,true)}<p class="slot-caption">图形不按实际间距绘制；草稿间距 ${draft.spacing.toFixed(1)} m，尚未校验</p></div><div class="formation-controls"><div class="action-row">${disabled('提交队形配置')}<span class="helper">原型不会下发队形或控制指令</span></div></div>`) + panel('槽位与实际状态', `<div class="section-intro">后端实际队形：未知 · 等待真实位置与槽位数据</div><div class="planning-bottom"><table class="draft-table"><thead><tr><th>无人机</th><th>实际位置</th><th>目标槽位</th><th>编队误差</th></tr></thead><tbody>${Array.from({length:5},(_,i)=>`<tr><td>Drone${i+1}</td><td>—</td><td>待后端预检</td><td>— m</td></tr>`).join('')}</tbody></table><div class="inline-notice">用户意图、后端已采用配置、物理编队收敛分别展示。当前没有实际位置或可飞路径证据。</div></div>`, '<span class="small-label">未经过路径验证</span>');
  }
  function monitor() {
    return panel('机群实时画面', `<div class="module-controls"><label>预览视角 <select id="camera-view"><option value="first" ${draft.view==='first'?'selected':''}>第一视角</option><option value="third" ${draft.view==='third'?'selected':''}>第三视角</option></select></label><button class="button ${draft.monitorExpanded?'active':''}" id="expand-camera" aria-pressed="${draft.monitorExpanded}" aria-controls="monitor-viewport">${draft.monitorExpanded?'恢复五机分屏 ⊞':'主画面铺满监控框 ↗'}</button><span class="helper">${draft.monitorExpanded?'仅放大当前监控框，按 Esc 或双击主画面恢复分屏':'双击画面可在监控框内放大；原型未启动图像采集'}</span></div><div id="monitor-viewport" class="monitor-grid ${draft.monitorExpanded?'expanded':''}">${[draft.mainCamera,...Array.from({length:5},(_,i)=>i).filter(i=>i!==draft.mainCamera)].map((i,index)=>`<button class="camera-tile ${index?'monitor-small':'monitor-main selected'}" data-main-camera="${i}" title="点击切换主画面，双击切换框内放大"><strong>Drone${i+1}${index?'':' · 主画面'}</strong><span>${draft.view==='first'?'第一':'第三'}视角 · 图像服务未接入</span></button>`).join('')}</div><div class="section-intro">采集请求 — FPS · 实采 — FPS · 画面年龄 — · 采集时间 —。五机分屏是布局能力，不代表五路采集或飞行负载已获验收。</div>`,'<span class="state-chip">暂无图像</span>');
  }
  function mapping() {
    return panel('实时激光雷达点云', `<div class="module-controls">${disabled('暂停画面')}${disabled('视角复位')}${disabled('俯视')}<label><input type="checkbox" checked disabled> 实测点云</label><label><input type="checkbox" checked disabled> 参考网格</label><label><input type="checkbox" disabled> 静态地图</label><label><input type="checkbox" disabled> 机群航迹</label></div>${map('mapping')}<div class="section-intro">在线点云数据源尚未接入原型，旋转、缩放与图层暂不可用。完整联调复用现有点云渲染器；离线回放将单独标识，点云观测不等同于定位结果或可飞空间。</div>`, '<span class="state-chip">暂不可用</span>');
  }
  function logs() { return panel('操作记录', '<div class="section-intro">这里仅记录本页实际发生的界面操作。后端任务日志尚未接入，不生成示例飞行事件。</div><div id="local-log"></div>', '<span class="small-label">本页会话 · 真实界面操作</span>'); }
  function settings() {
    return panel('服务连接', `<div class="settings-fields"><label>任务 API 地址<input id="settings-api" type="url" autocomplete="url"></label><label>操作令牌<input id="settings-token" type="password" autocomplete="off" placeholder="仅本页内存保留，不写入浏览器存储"></label><label>独立图像服务地址<input id="settings-camera" type="url" autocomplete="url" placeholder="例如 http://127.0.0.1:8780"></label><p class="helper">API 与令牌集中放在设置页，首页只呈现连接状态。本版不发送网络请求；填写内容仅在当前页面会话保留。</p><div class="action-row"><button class="button primary" id="save-settings">保留本页输入</button>${disabled('连接并读取能力')}</div></div>`) + panel('版本与数据来源', '<div class="section-intro">原型基于 codex/open-five-spawn-ui 分支的 714553e。<br>地图版本、出生点配置 revision、实际机位与控制权限：等待真实接口。<br>本页草稿刷新即清除；正式操作台及其安全门控保持原有实现。</div>');
  }
  function renderLog() { const node = $('local-log'); if(!node)return; node.replaceChildren(...draft.logs.map(item=>{const row=document.createElement('div');row.className='log-row';for(const value of [item.time,'界面操作',item.message]){const span=document.createElement('span');span.textContent=value;row.append(span);}return row;})); }
  function render() {
    const key = location.hash.slice(1);
    activePage = Object.hasOwn(pages,key) ? key : 'overview';
    const [title, eyebrow, description] = pages[activePage];
    $('breadcrumb-page').textContent = title; $('page-title').textContent = title; $('page-eyebrow').textContent = eyebrow; $('page-description').textContent = description;
    $('navigation').innerHTML = Object.entries(pages).map(([k,[name,,,icon]])=>`<a href="#${k}" class="nav-link ${k===activePage?'active':''}" ${k===activePage?'aria-current="page"':''} title="${name}"><span class="nav-icon" aria-hidden="true">${icon}</span><span class="nav-copy">${name}</span>${k===activePage?'<span class="nav-arrow">›</span>':''}</a>`).join('');
    $('page-content').innerHTML = ({overview,planning,formation,monitor,mapping,logs,settings})[activePage]();
    if(activePage==='settings'){ $('settings-api').value=draft.settings.api; $('settings-token').value=draft.settings.token; $('settings-camera').value=draft.settings.camera; }
    if(activePage==='logs')renderLog();
    if(activePage==='planning')bindDraftMap();
  }
  function bindDraftMap(){
    const svg=$('draft-map'); let dragging=null; let moved=false;
    const coordinate=(event)=>{const matrix=svg.getScreenCTM();if(!matrix)return null;const p=new DOMPoint(event.clientX,event.clientY).matrixTransform(matrix.inverse());return [Math.round((Math.max(10,Math.min(75,p.y))-75)/-65*500-50)/10,Math.round(((Math.max(10,Math.min(90,p.x))-10)/80*32-16)*10)/10];};
    const refreshMarkers=()=>{$('draft-markers').innerHTML=markers();};
    svg.addEventListener('pointerdown',event=>{const handle=event.target.closest('[data-drag]');if(!handle)return;dragging=Number(handle.dataset.drag);draft.vehicle=dragging;moved=false;svg.setPointerCapture(event.pointerId);});
    svg.addEventListener('pointermove',event=>{if(dragging===null)return;const value=coordinate(event);if(!value)return;draft.starts[dragging]=value;moved=true;refreshMarkers();});
    svg.addEventListener('pointerup',event=>{if(dragging!==null){const didMove=moved;const i=dragging;dragging=null;svg.releasePointerCapture(event.pointerId);if(didMove)log(`调整 Drone${i+1} 本地草稿起点`);render();return;}const p=coordinate(event);if(!p)return;if(draft.tool==='spawn'){draft.starts[draft.vehicle]=p;log(`放置 Drone${draft.vehicle+1} 本地草稿起点`);}else{draft.goal=p;log('设置本地草稿终点');}render();});
    svg.addEventListener('pointercancel',()=>{dragging=null;render();});
  }
  document.addEventListener('click',event=>{
    const target=event.target.closest('button');if(!target||target.disabled)return;
    if(target.dataset.go){location.hash=target.dataset.go;return;}
    if(target.id==='collapse-nav'){const collapsed=document.body.classList.toggle('nav-collapsed');target.setAttribute('aria-expanded',String(!collapsed));target.setAttribute('aria-label',collapsed?'展开导航':'折叠导航');return;}
    if(target.dataset.mapView){const flat=target.dataset.mapView==='flat';$('spatial-map')?.classList.toggle('flat',flat);document.querySelectorAll('.segment button').forEach(b=>b.classList.toggle('active',b.dataset.mapView===target.dataset.mapView));return;}
    if(target.dataset.tool){draft.tool=target.dataset.tool;render();return;}
    if(target.dataset.vehicle!==undefined){draft.vehicle=Number(target.dataset.vehicle);draft.tool='spawn';render();return;}
    if(target.dataset.mainCamera!==undefined){const camera=Number(target.dataset.mainCamera);clearTimeout(cameraClickTimer);if(event.detail===0)selectMainCamera(camera);else if(event.detail===1)cameraClickTimer=setTimeout(()=>{if(activePage==='monitor')selectMainCamera(camera);},250);return;}
    if(target.id==='expand-camera'){toggleMonitorExpanded();return;}
    if(target.id==='clear-draft'){draft.starts=Array.from({length:5},()=>[null,null]);draft.goal=[null,null];log('清空本地任务草稿');render();toast('本页草稿已清空，未修改仿真。');return;}
    if(target.id==='save-settings'){draft.settings={api:$('settings-api').value.trim(),token:$('settings-token').value,camera:$('settings-camera').value.trim()};log('保留本页连接设置（未连接）');toast('输入已保留在本页内存中，尚未发起连接。');}
  });
  function selectMainCamera(camera){
    if(camera===draft.mainCamera)return;
    draft.mainCamera=camera;
    // Keep tile DOM nodes so double-clicking a secondary view still reaches dblclick.
    const viewport=$('monitor-viewport');const tile=viewport.querySelector(`[data-main-camera="${camera}"]`);
    viewport.prepend(tile);
    viewport.querySelectorAll('.camera-tile').forEach(node=>{const main=Number(node.dataset.mainCamera)===camera;node.classList.toggle('monitor-main',main);node.classList.toggle('selected',main);node.classList.toggle('monitor-small',!main);node.querySelector('strong').textContent=`Drone${Number(node.dataset.mainCamera)+1}${main?' · 主画面':''}`;});
  }
  function toggleMonitorExpanded(value=!draft.monitorExpanded){
    draft.monitorExpanded=value;
    $('monitor-viewport')?.classList.toggle('expanded',value);
    const toggle=$('expand-camera');if(!toggle)return;
    toggle.classList.toggle('active',value);toggle.setAttribute('aria-pressed',String(value));toggle.textContent=value?'恢复五机分屏 ⊞':'主画面铺满监控框 ↗';
    toggle.nextElementSibling.textContent=value?'仅放大当前监控框，按 Esc 或双击主画面恢复分屏':'双击画面可在监控框内放大；原型未启动图像采集';
  }
  document.addEventListener('dblclick',event=>{const tile=event.target.closest('.camera-tile');if(!tile)return;clearTimeout(cameraClickTimer);selectMainCamera(Number(tile.dataset.mainCamera));toggleMonitorExpanded();});
  document.addEventListener('keydown',event=>{if(event.key==='Escape'&&activePage==='monitor'&&draft.monitorExpanded){toggleMonitorExpanded(false);$('expand-camera').focus();}});
  document.addEventListener('change',event=>{
    const target=event.target;
    if(target.dataset.start){const [i,axis]=target.dataset.start.split(',').map(Number);draft.starts[i][axis]=target.value===''?null:target.valueAsNumber;render();}
    if(target.id==='target-x'||target.id==='target-y'){draft.goal[target.id==='target-x'?0:1]=target.value===''?null:target.valueAsNumber;render();}
    if(target.id==='draft-spacing'){if(Number.isFinite(target.valueAsNumber)&&target.valueAsNumber>0)draft.spacing=target.valueAsNumber;else toast('草稿间距请输入大于 0 的数值；实际范围由能力接口确认。');render();}
    if(target.id==='formation-shape'&&Object.hasOwn(formationShapes,target.value)){draft.shape=target.value;log('选择本地目标队形：'+formationShapes[draft.shape]);render();$('formation-shape').focus();}
    if(target.id==='camera-view'){draft.view=target.value;render();}
    if(target.id.startsWith('settings-')){draft.settings={api:$('settings-api').value,token:$('settings-token').value,camera:$('settings-camera').value};}
  });
  $('fleet-list').innerHTML=Array.from({length:5},(_,i)=>`<div class="fleet-item"><span class="drone-icon" aria-hidden="true">✣</span><div class="fleet-name">Drone${i+1}<small>位置 — · 速度 —</small></div><span class="fleet-state"><i class="dot"></i>待接入</span></div>`).join('');
  window.addEventListener('hashchange',()=>{clearTimeout(noticeTimer);clearTimeout(cameraClickTimer);$('notice').hidden=true;log('打开'+(pages[location.hash.slice(1)]?.[0]||'系统总览'));render();window.scrollTo(0,0);});
  log('打开未联调界面原型');render();
})();

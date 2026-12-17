import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { decodeSnapshot, nedToView, MAX_POINTS } from './map3d_protocol.mjs';
import { detectionState, sectorFan, sectorColor } from './map3d_detection.mjs';

const $ = (id) => document.getElementById(id);
const stage = $('mapping-stage');
const labels = { DISABLED: '未启用建图', WAITING: '等待点云', LIVE: '实时扫描', STALE: '扫描已过期',
  REPLAY: '离线回放', REPLAY_COMPLETE: '回放完成', ERROR: '地图数据异常' };
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'low-power' });
} catch (_) {
  $('mapping-empty').textContent = '浏览器未能启动 WebGL2；任务控制和二维地图仍可使用。';
  $('mapping-status').textContent = '三维渲染不可用';
}

if (renderer) start();

function start() {
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
  stage.appendChild(renderer.domElement);
  renderer.domElement.setAttribute('aria-label', '实时三维点云，可拖动旋转与缩放');
  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#f1f6f4');
  const camera = new THREE.PerspectiveCamera(48, 1, .1, 500);
  camera.position.set(24, 22, 30);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.maxDistance = 160;
  controls.minDistance = 2;
  const grid = new THREE.GridHelper(80, 40, '#9ebfb0', '#d8e4de'); scene.add(grid);
  const geometry = new THREE.BufferGeometry();
  const positions = new Float32Array(MAX_POINTS * 3), colors = new Float32Array(MAX_POINTS * 3);
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3).setUsage(THREE.DynamicDrawUsage));
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3).setUsage(THREE.DynamicDrawUsage));
  geometry.setDrawRange(0, 0);
  const cloud = new THREE.Points(geometry, new THREE.PointsMaterial({ size: .08, vertexColors: true }));
  cloud.frustumCulled = false; scene.add(cloud);
  const scanner = new THREE.Mesh(new THREE.SphereGeometry(.18, 12, 8), new THREE.MeshBasicMaterial({ color: '#4de0d2' }));
  scanner.visible = false; scene.add(scanner);
  const scanLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#4de0d2' })); scene.add(scanLine);
  const overlays = new THREE.Group(); scene.add(overlays);
  const detectionGroup = new THREE.Group(); scene.add(detectionGroup);
  let detectionKey = '', detectionSummary = '';
  const staticGroup = new THREE.Group(); overlays.add(staticGroup);
  const aircraftGroup = new THREE.Group(); overlays.add(aircraftGroup);
  const taskGroup = new THREE.Group(); overlays.add(taskGroup);
  const palette = ['#62a8ff', '#e2a7ff', '#ffd078', '#8de0ae', '#ff9fba'];
  let mode = 'disabled', session = null, revision = -1, latest = null, pending = null, paused = false;
  let overlayData = null, telemetry = null, lastMessage = 0, connected = false, socket, closed = false, fitted = false;
  let activeMapRevision = null, lastOverlay = 0, frameCount = 0, frameStart = performance.now();
  let telemetryStream = null;
  const trails = new Map();
  const reportClient = crypto.randomUUID();
  let serviceSession = null, inView = false, appliedRevisions = 0, lastCloudAt = 0;
  let reportFrames = 0, reportStarted = performance.now(), reportBusy = false, reportFps = 0;

  function disposeGroup(group) {
    while (group.children.length) {
      const child = group.children[0]; group.remove(child);
      child.traverse((object) => { object.geometry?.dispose(); if (Array.isArray(object.material)) object.material.forEach((m) => m.dispose()); else object.material?.dispose(); });
    }
  }
  function setLine(line, points) {
    line.geometry.dispose();
    line.geometry = new THREE.BufferGeometry().setFromPoints(points.map((p) => new THREE.Vector3(...nedToView(p))));
  }
  function fit(top = false) {
    let origin = latest?.header.origin_ned_m;
    let distance = 35;
    if (!origin && overlayData?.map?.bounds_xy_m) {
      const [x0,x1,y0,y1]=overlayData.map.bounds_xy_m;
      origin=[(x0+x1)/2,(y0+y1)/2,0];distance=Math.max(20,x1-x0,y1-y0);
    }
    const center = new THREE.Vector3(...nedToView(origin || [0,0,0]));
    controls.target.copy(center); camera.position.copy(center).add(top?new THREE.Vector3(.001,distance*1.3,0):new THREE.Vector3(distance*.65,distance*.6,distance*.75)); controls.update();
  }
  function apply(data) {
    const applyStarted=performance.now();
    const { header, points } = data;
    if (header.session_id === session && header.revision <= revision) return;
    if (header.session_id !== session) { fitted = false; disposeGroup(aircraftGroup); }
    session = header.session_id; revision = header.revision; latest = data; mode = header.mode;
    appliedRevisions++; lastCloudAt = performance.now();
    for (let i = 0; i < points.length; i += 3) {
      positions[i] = points[i]; positions[i + 1] = -points[i + 2]; positions[i + 2] = points[i + 1];
      const height = Math.min(1, Math.max(0, -points[i + 2] / 8));
      colors[i] = .46 + height * .18; colors[i + 1] = .51 + height * .18; colors[i + 2] = .59 + height * .18;
    }
    geometry.attributes.position.needsUpdate = true; geometry.attributes.color.needsUpdate = true;
    geometry.setDrawRange(0, header.point_count);
    scanner.position.set(...nedToView(header.origin_ned_m)); scanner.visible = true;
    setLine(scanLine, header.scan_trail_ned_m);
    $('mapping-empty').hidden = header.point_count > 0;
    $('mapping-count').textContent = `${header.point_count.toLocaleString()} 个表面点`;
    $('mapping-age').textContent = `原始扫描：${new Date(header.captured_unix_ms).toLocaleString()}`;
    $('mapping-detail').textContent = `${header.vehicle_name} · 局部半径 ${header.radius_m} m · 体素 ${header.voxel_m.toFixed(2)} m`;
    $('mapping-source-badge').classList.toggle('replay', mode === 'replay');
    $('mapping-source-badge').textContent = mode === 'replay'
      ? (header.source_kind === 'synthetic' ? '合成数据回放 · 非实测' : '历史扫描回放 · 非实时') : '实时 LiDAR · 仿真位姿建图';
    if (!fitted) { fit(); fitted = true; }
    if ($('mapping-follow').checked) { const delta = scanner.position.clone().sub(controls.target); controls.target.add(delta); camera.position.add(delta); }
    if (data.observed) {
      data.latency={decode_ms:data.observed.decode_ms,apply_ms:performance.now()-applyStarted,
        source_to_receive_ms:Math.max(0,data.observed.receivedUnix-header.captured_unix_ms)};
      if (Number.isFinite(header.map_ready_unix_ms)) data.latency.server_ready_to_receive_ms=Math.max(0,data.observed.receivedUnix-header.map_ready_unix_ms);
      data.needsFirstRender=true;
    }
  }

  function drawDetection() {
    detectionGroup.visible = $('mapping-detection').checked;
    if (!detectionGroup.visible) { $('mapping-detection-status').textContent = '检测图层已隐藏。'; return; }
    const header=latest?.header, state=detectionState(header), d=header?.detection;
    const key=`${session}|${revision}|${state}`;
    if (key === detectionKey) { $('mapping-detection-status').textContent=detectionSummary; return; }
    detectionKey=key;disposeGroup(detectionGroup);
    if (!d) { detectionSummary='检测扇区：当前数据源尚未提供算法检测结果。'; $('mapping-detection-status').textContent=detectionSummary; return; }
    const fresh=state==='live'||state==='preview';
    const horizontal=d.sectors.filter((s) => s.elevation_min_rad < 0 && s.elevation_max_rad > 0 && Math.abs(s.azimuth_max_rad-s.azimuth_min_rad) < 2*Math.PI-.01);
    const measured=[];
    const directionNames={front:'前方',back:'后方',left:'左侧',right:'右侧',frontLeft:'左前',frontRight:'右前',backLeft:'左后',backRight:'右后'};
    for(const sector of horizontal){
      const shape=sectorFan(header,sector), color=sectorColor(d,sector,state);
      const outline=new THREE.Line(new THREE.BufferGeometry().setFromPoints(shape.outline.map((p)=>new THREE.Vector3(...nedToView(p)))),new THREE.LineBasicMaterial({color,transparent:true,opacity:fresh ? .8 : .3}));
      detectionGroup.add(outline);
      if(fresh && sector.has_return){
        const flat=[];for(let i=0;i<shape.triangles.length;i+=3)flat.push(...nedToView(shape.triangles.slice(i,i+3)));
        const geo=new THREE.BufferGeometry();geo.setAttribute('position',new THREE.Float32BufferAttribute(flat,3));
        detectionGroup.add(new THREE.Mesh(geo,new THREE.MeshBasicMaterial({color,transparent:true,opacity:.09,side:THREE.DoubleSide,depthWrite:false})));
        measured.push(`${directionNames[sector.name] || sector.name} ${sector.distance_m.toFixed(1)}m`);
      }
    }
    if(d.current_points_ned_m.length){
      const flat=[];for(let i=0;i<d.current_points_ned_m.length;i+=3)flat.push(...nedToView(d.current_points_ned_m.slice(i,i+3)));
      const geo=new THREE.BufferGeometry();geo.setAttribute('position',new THREE.Float32BufferAttribute(flat,3));
      detectionGroup.add(new THREE.Points(geo,new THREE.PointsMaterial({size:.14,color:fresh?'#48ecf1':'#8493a7',transparent:true,opacity:fresh?1:.3})));
    }
    const stateLabel={live:'飞行算法实测',preview:'地面只读预览 · 非飞行许可',expired:'检测数据已过期 · 不显示有效检测',replay:'历史检测回放 · 非实时'}[state];
    detectionSummary=`${stateLabel}；${fresh?measured.join(' · '):'保留灰色历史位置，不随当前无人机移动'}。无回波仍为未知。`;
    $('mapping-detection-status').textContent=detectionSummary;
  }

  function addMarker(group, point, color, size=.3) {
    if (!Array.isArray(point) || point.length !== 3 || !point.every(Number.isFinite)) return;
    const marker = new THREE.Mesh(new THREE.OctahedronGeometry(size), new THREE.MeshBasicMaterial({ color, wireframe: true }));
    marker.position.set(...nedToView(point)); group.add(marker);
  }
  function drawOverlays() {
    overlays.visible = mode !== 'replay';
    if (!overlays.visible) { $('mapping-overlays').textContent = '青色为传感器扫描位置与轨迹；回放不叠加当前真实任务，避免混淆场景。'; return; }
    const map = overlayData?.map;
    const mapKey = map ? JSON.stringify(map) : '';
    staticGroup.visible = $('mapping-reference').checked;
    aircraftGroup.visible = $('mapping-aircraft').checked;
    taskGroup.visible = $('mapping-goals').checked;
    if (mapKey !== activeMapRevision) {
      disposeGroup(staticGroup); activeMapRevision = mapKey;
      if (!latest && map) fit();
      for (const box of map?.obstacles || []) {
        try {
          const lo = nedToView(box.min_ned_m), hi = nedToView(box.max_ned_m);
          const wire = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(Math.abs(hi[0]-lo[0]), Math.abs(hi[1]-lo[1]), Math.abs(hi[2]-lo[2]))), new THREE.LineBasicMaterial({ color: '#64768b', transparent: true, opacity: .55 }));
          wire.position.set((lo[0]+hi[0])/2, (lo[1]+hi[1])/2, (lo[2]+hi[2])/2); staticGroup.add(wire);
        } catch (_) { /* A malformed optional reference must not hide scanned geometry. */ }
      }
    }
    disposeGroup(taskGroup);
    addMarker(taskGroup, overlayData?.missionGoal, '#ffb45c', .45);
    addMarker(taskGroup, overlayData?.draftGoal, '#e2a7ff', .4);
    for (const point of Object.values(overlayData?.slots || {})) addMarker(taskGroup, point, '#ffdf80', .22);
    disposeGroup(aircraftGroup);
    const fresh = telemetry && telemetry.status !== 'OFFLINE' && Date.now()-Number(telemetry.timestamp) <= 2000;
    const names = [];
    if (fresh) for (const [name, drone] of Object.entries(telemetry.drones || {})) {
      if (!drone.valid || !Array.isArray(drone.position_ned_m)) continue;
      const color = palette[names.length % palette.length];
      addMarker(aircraftGroup, drone.position_ned_m, color, .35); names.push(name);
      const trail = trails.get(name);
      if ($('mapping-trails').checked && trail?.length > 1) {
        const line = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color }));
        setLine(line, trail); aircraftGroup.add(line);
      }
    }
    if (!latest && map) {$('mapping-empty').hidden=true;$('mapping-source-badge').textContent='后端地图参考 · 尚无在线 LiDAR';}
    $('mapping-overlays').textContent = `青色：扫描位置/轨迹；橙色：任务终点；紫色：待创建终点；黄色：槽位。实时机群：${names.join('、') || '等待有效遥测'}。参考图层需与扫描来自同一仿真实例。`;
  }

  function showStatus(value) {
    serviceSession = value.session_id;
    if (serviceSession !== session) {
      session = serviceSession; revision = -1; latest = null; pending = null; fitted = false;
      geometry.setDrawRange(0, 0); scanner.visible = false; setLine(scanLine, []);
      $('mapping-empty').hidden = false; $('mapping-count').textContent = '0 个表面点';
    }
    mode = value.mode;
    $('mapping-status').textContent = `${labels[value.state] || value.state}${paused ? ' · 画面暂停' : ''}`;
    $('mapping-status').className = `status-pill ${value.state === 'LIVE' ? 'online' : 'offline'}`;
    const note = value.state === 'DISABLED' ? '地图服务未启用：启动遥测服务时选择点云回放文件或实时数据源。'
      : value.error ? `地图数据异常：${value.error}；保留最后一帧供查看。`
      : value.state === 'STALE' ? '点云已过期，当前保留的是历史表面，不能据此判断安全。'
      : value.state === 'REPLAY_COMPLETE' ? '离线回放已结束；可以继续旋转查看。重播需重启回放或使用循环模式。'
      : '拖动旋转，滚轮缩放，右键平移。点云为已观测表面；参考网格不是扫描结果，空白不代表无障碍。';
    $('mapping-message').textContent = note + (value.recording_error ? ` 录制异常：${value.recording_error}` : '');
    if (!latest) $('mapping-empty').textContent = note;
  }
  function connect() {
    if (closed) return;
    socket = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws/mapping`);
    socket.binaryType = 'arraybuffer';
    socket.onopen = () => { connected = true; lastMessage = performance.now(); };
    socket.onmessage = (event) => {
      lastMessage = performance.now();
      try {
        if (typeof event.data === 'string') { const status = JSON.parse(event.data); if (status.type === 'mapping.status') showStatus(status); }
        else {
          const received=performance.now(), receivedUnix=Date.now();
          const data = decodeSnapshot(event.data);
          data.observed={received,receivedUnix,decode_ms:performance.now()-received};
          if (paused) pending = data; else apply(data);
        }
      } catch (error) { $('mapping-status').textContent = '点云解析失败'; $('mapping-message').textContent = error.message; }
    };
    socket.onclose = () => { connected = false; $('mapping-status').textContent = '地图断流 · 正在重连'; if (!closed) setTimeout(connect, 1500); };
    socket.onerror = () => socket.close();
  }
  $('mapping-pause').addEventListener('click', () => { paused = !paused; $('mapping-pause').textContent = paused ? '继续画面' : '暂停画面'; if (!paused && pending) { apply(pending); pending = null; } });
  $('mapping-fit').addEventListener('click', () => fit());
  $('mapping-top').addEventListener('click', () => fit(true));
  $('mapping-grid').addEventListener('change', () => { grid.visible = $('mapping-grid').checked; });
  $('mapping-point-size').addEventListener('input', () => { cloud.material.size = Number($('mapping-point-size').value) / 100; });
  window.addEventListener('uav:telemetry', (event) => {
    telemetry = event.detail;
    if (telemetryStream !== telemetry.stream_id) { trails.clear(); telemetryStream = telemetry.stream_id; }
    if (telemetry.status === 'OFFLINE') return;
    for (const [name, drone] of Object.entries(telemetry.drones || {})) {
      const p = drone.position_ned_m;
      if (!drone.valid || !Array.isArray(p) || p.length !== 3 || !p.every(Number.isFinite)) continue;
      const path = trails.get(name) || [];
      if (!path.length || p.some((v, i) => Math.abs(v-path.at(-1)[i]) > .03)) path.push([...p]);
      trails.set(name, path.slice(-256));
    }
  });
  window.addEventListener('uav:map-overlays', (event) => { overlayData = event.detail; });
  window.addEventListener('pagehide', () => { closed = true; socket?.close(); });
  window.addEventListener('pageshow', (event) => { if (event.persisted) { closed = false; connect(); } });
  new ResizeObserver(() => { if(!stage.clientWidth||!stage.clientHeight)return;camera.aspect = stage.clientWidth / stage.clientHeight; camera.updateProjectionMatrix(); renderer.setSize(stage.clientWidth, stage.clientHeight, false); }).observe(stage);
  new IntersectionObserver((entries) => { inView = entries[0].intersectionRatio >= .25; }, { threshold: [.25] }).observe(stage);
  setInterval(async () => {
    if (reportBusy || !serviceSession || closed) return;
    const now=performance.now(), elapsed=now-reportStarted;
    reportFps=reportFrames*1000/Math.max(1,elapsed);
    const metrics={client_id:reportClient,session_id:serviceSession,mode,
      fps:reportFps,rendered_frames:reportFrames,point_count:geometry.drawRange.count,
      render_calls:renderer.info.render.calls,revision:Math.max(0,revision),applied_revisions:appliedRevisions,
      visible:!document.hidden,in_view:inView,paused,
      last_packet_age_ms:lastCloudAt ? now-lastCloudAt : 0,
      source_age_ms:latest ? Math.max(0,Date.now()-latest.header.captured_unix_ms) : 0,
      latency:latest?.latency || {}};
    reportFrames=0;appliedRevisions=0;reportStarted=now;reportBusy=true;
    try {
      await fetch('/mapping/render-stats',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(metrics),signal:AbortSignal.timeout(1500)});
    } catch (_) { /* Missing diagnostics never stop mapping or task controls. */ }
    finally {reportBusy=false;}
  },2000);
  connect();
  renderer.setAnimationLoop(() => {
    if (document.hidden || !inView) return;
    const now = performance.now();
    if (connected && now-lastMessage > 3500) { $('mapping-status').textContent = '地图心跳已过期'; }
    if (now-lastOverlay > 200) { drawOverlays(); drawDetection(); lastOverlay = now; }
    controls.update(); renderer.render(scene, camera); frameCount++; reportFrames++;
    if (latest?.needsFirstRender) {
      latest.latency.receive_to_first_render_ms=performance.now()-latest.observed.received;
      latest.latency.source_to_first_render_ms=Math.max(0,Date.now()-latest.header.captured_unix_ms);
      latest.needsFirstRender=false;
    }
    if (now-frameStart >= 1000) { $('mapping-render').textContent = `渲染：${Math.round(frameCount * 1000 / (now-frameStart))} FPS`; frameStart = now; frameCount = 0; }
  });
}

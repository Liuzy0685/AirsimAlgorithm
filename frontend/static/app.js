(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const COLORS = ["#55c9f4", "#a78bfa", "#8df0bf", "#ffd166", "#ff8d7a"];
  const TERMINAL_MISSION_STATES = new Set(["COMPLETED", "STOPPED", "FAILED", "INTERRUPTED"]);
  const ACTIVE_MISSION_STATES = new Set(["STARTING", "TAKING_OFF", "RUNNING", "STOPPING", "LANDING"]);
  const TERMINAL_OPERATION_STATES = new Set(["COMPLETED", "FAILED", "APPLIED", "APPLIED_TO_DRAFT", "REJECTED"]);

  function storedValue(key, fallback = "") {
    try {
      const value = localStorage.getItem(key);
      if (value !== null) return value;
    } catch (_) { /* Browser storage may be blocked; use the session fallback. */ }
    try { return sessionStorage.getItem(key) || fallback; } catch (_) { return fallback; }
  }

  function setStoredValue(key, value) {
    try {
      if (value) localStorage.setItem(key, value);
      else localStorage.removeItem(key);
    } catch (_) { /* Keep the in-memory value when persistent storage is unavailable. */ }
    try {
      if (value) sessionStorage.setItem(key, value);
      else sessionStorage.removeItem(key);
    } catch (_) { /* Best effort only. */ }
  }

  function storedJson(key, fallback) {
    try { return JSON.parse(storedValue(key, JSON.stringify(fallback))); }
    catch (_) { return fallback; }
  }

  const savedCameraSelection = storedJson("uav.camera.selection", { vehicle: "", view: "first" });
  const initialCameraSelection = Array.isArray(savedCameraSelection?.cameras)
    ? savedCameraSelection.cameras
    : [{ vehicle: savedCameraSelection?.vehicle || "", view: savedCameraSelection?.view || "first" }];

  const state = {
    apiBase: storedValue("uav.operator.apiBase", "http://127.0.0.1:8790/api/v1"),
    token: storedValue("uav.operator.token").trim(),
    cameraBase: storedValue("uav.camera.base"),
    savedVehicleNames: storedJson("uav.camera.vehicleNames", []),
    cameraSelection: { cameras: initialCameraSelection },
    cameraFps: Number(storedValue("uav.camera.fps", "5")),
    cameraStatus: {},
    cameraServiceOnline: false,
    cameraNamesKey: "",
    cameraRefreshBusy: false,
    cameraLastAttemptAt: -Infinity,
    cameraFrameAbort: null,
    cameraSelectionBusy: false,
    cameraActivationAttemptAt: -Infinity,
    cameraLightboxOpen: false,
    capabilities: null,
    map: null,
    mission: null,
    validation: null,
    validationSignature: "",
    operation: null,
    savedMissionId: storedValue("uav.operator.missionId"),
    requestIds: storedJson("uav.operator.requestIds", {}),
    requestSignatures: storedJson("uav.operator.requestSignatures", {}),
    operationTimer: null,
    missionTimer: null,
    eventAbort: null,
    telemetrySocket: null,
    telemetryDisconnected: false,
    telemetryFrame: null,
    runtimeFrame: null,
    trails: new Map(),
    lastStream: null,
    selectedVehicle: "",
    selectedGoal: null,
    spawnCurrent: null,
    spawnDraft: null,
    spawnItem: null,
    spawnConfigurationId: storedValue('uav.operator.spawnConfigurationId'),
    spawnBusy: false,
    spawnWatch: null,
    spawnDragging: null,
    suppressMapClickUntil: 0,
    formMissionId: "",
    // The map is rendered in the map's World NED bounds.  mapZoom changes the
    // visible projection as well as the click-to-NED conversion; it is not a
    // cosmetic button state.
    mapZoom: 1,
    eventSequence: Number(storedValue("uav.operator.eventSequence", "0")),
    backendLoading: false,
    backendOffline: false,
    healthBusy: false,
    connectionEpoch: 0,
    apiControllers: new Set(),
    operationWatch: null,
    formationBusy: false,
    operationSignatures: new Map(),
    missionPollBusy: false,
    preflightBusy: false,
    currentPage: location.hash.slice(1) || 'overview',
    recoveryNotice: storedJson("uav.operator.recoveryNotice", null),
  };

  $("api-base").value = state.apiBase;
  $("operator-token").value = state.token;
  $("camera-base").value = state.cameraBase;

  function setPill(id, online, text) {
    const node = $(id);
    node.textContent = text;
    node.className = `status-pill ${online ? "online" : "offline"}`;
  }

  function message(text, kind = "") {
    const node = $("operator-message");
    node.textContent = text;
    node.className = `message ${kind}`;
  }

  function requestMessage(text, kind = "") {
    const node = $("request-message");
    node.textContent = text;
    node.className = `message ${kind}`;
  }

  function renderRecoveryNotice() {
    const node = $("recovery-notice");
    if (!node) return;
    const notice = state.recoveryNotice;
    if (!notice) {
      node.hidden = true;
      node.replaceChildren();
      return;
    }
    const when = new Date(Number(notice.at || Date.now())).toLocaleString();
    node.hidden = false;
    node.className = `recovery-notice ${notice.kind === "error" ? "error" : "success"}`;
    node.innerHTML = `<div class="recovery-notice-heading"><strong>${notice.kind === "error" ? "安全恢复检查未通过" : "安全恢复检查记录"}</strong><span>${escapeHtml(when)}</span></div><div><strong>${escapeHtml(notice.code || "recovery")}</strong>：${escapeHtml(notice.message || "—")}</div>${notice.detail ? `<p class="muted">${escapeHtml(notice.detail)}</p>` : ""}<button id="clear-recovery-notice" class="text-button" type="button">清除这条记录</button>`;
    $("clear-recovery-notice").addEventListener("click", clearRecoveryNotice);
  }

  function setRecoveryNotice(kind, code, text, detail = "") {
    state.recoveryNotice = { kind, code, message: text, detail, at: Date.now() };
    setStoredValue("uav.operator.recoveryNotice", JSON.stringify(state.recoveryNotice));
    renderRecoveryNotice();
  }

  function clearRecoveryNotice() {
    state.recoveryNotice = null;
    setStoredValue("uav.operator.recoveryNotice", "");
    renderRecoveryNotice();
  }

  function persist() {
    setStoredValue("uav.operator.apiBase", state.apiBase);
    setStoredValue("uav.camera.base", state.cameraBase);
    setStoredValue("uav.operator.token", state.token);
    setStoredValue("uav.camera.vehicleNames", JSON.stringify(state.savedVehicleNames));
    setStoredValue("uav.camera.selection", JSON.stringify(state.cameraSelection));
    setStoredValue("uav.camera.fps", String(state.cameraFps));
    setStoredValue("uav.operator.requestIds", JSON.stringify(state.requestIds));
    setStoredValue("uav.operator.requestSignatures", JSON.stringify(state.requestSignatures));
    setStoredValue("uav.operator.eventSequence", String(state.eventSequence));
    if (state.recoveryNotice) setStoredValue("uav.operator.recoveryNotice", JSON.stringify(state.recoveryNotice));
    if (state.mission?.mission_id) setStoredValue("uav.operator.missionId", state.mission.mission_id);
  }

  function normalizeBase(value) {
    const trimmed = String(value || "").trim().replace(/\/+$/, "");
    if (!trimmed) throw new Error("任务 API 地址不能为空");
    return trimmed.endsWith("/api/v1") ? trimmed : `${trimmed}/api/v1`;
  }

  function apiError(status, body) {
    const error = new Error(body?.message || `任务 API 返回 HTTP ${status}`);
    error.status = status;
    error.code = body?.error || "http_error";
    error.payload = body;
    return error;
  }

  async function api(path, options = {}) {
    if (!state.token) throw new Error("请先输入操作令牌");
    const requestId = options.body?.request_id;
    const method = options.method || 'GET';
    if(state.backendOffline && method!=='GET' && !state.backendLoading)throw new Error('任务 API 失联，执行结果尚未确认。请重新连接并读取当前状态，不要重复发送操作。');
    const controller = new AbortController();
    const epoch=state.connectionEpoch;
    state.apiControllers.add(controller);
    const timeout = setTimeout(()=>controller.abort(),method==='GET'?8000:120000);
    const labels = {'/capabilities':'读取后端能力','/maps/current':'读取地图信息','/spawn-configurations/current':'读取当前出生点','/spawn-configurations/validate':'静态出生点校验','/spawn-configurations':'创建出生点配置','/missions/validate':'任务运行时预检','/missions':'创建任务','/recovery/check':'只读安全恢复检查'};
    const label = labels[path] || (path.endsWith('/apply')?'应用出生点并复核实际机位':path.endsWith('/verify')?'复核外部仿真':path.endsWith('/recovery-land')?'请求失败任务恢复降落':path.endsWith('/start')?'请求启动任务':path.endsWith('/stop')?'请求停止并降落':path.endsWith('/formation')?'提交队形配置':path.startsWith('/operations/')?'读取操作状态':'读取任务状态');
    const startedAt = performance.now();
    const progress = {id:crypto.randomUUID(),path,requestId,label,startedAt,interactive:method!=='GET'||state.backendLoading};
    window.dispatchEvent(new CustomEvent('uav:request',{detail:{...progress,phase:'start'}}));
    const headers = { Authorization: `Bearer ${state.token}` };
    if (options.body !== undefined) {
      headers["Content-Type"] = "application/json";
      options = { ...options, body: JSON.stringify(options.body) };
    }
    try {
      let response;
      try {
        response = await fetch(`${state.apiBase}${path}`, { ...options, signal:controller.signal, headers: { ...headers, ...(options.headers || {}) } });
      } catch (error) {
        if(epoch===state.connectionEpoch)markBackendOffline();
        throw new Error(error.name==='AbortError'?'任务 API 请求超时，结果未知。请重新连接查询原操作，不要直接重发。':`无法连接任务 API：${error.message}`);
      }
      const text = await response.text();
      if(epoch!==state.connectionEpoch){const cancelled=new Error('连接已切换，已忽略旧请求结果');cancelled.code='connection_changed';throw cancelled;}
      let body = null;
      try { body = text ? JSON.parse(text) : null; } catch (_) { body = { message: text || "空响应" }; }
      if (!response.ok) throw apiError(response.status, body);
      window.dispatchEvent(new CustomEvent('uav:request',{detail:{...progress,phase:'finish',ok:true,elapsedMs:performance.now()-startedAt}}));
      return body;
    } catch (error) {
      if(epoch!==state.connectionEpoch){error=new Error('连接已切换，已忽略旧请求结果');error.code='connection_changed';}
      if(controller.signal.aborted&&epoch===state.connectionEpoch)markBackendOffline();
      window.dispatchEvent(new CustomEvent('uav:request',{detail:{...progress,phase:'finish',ok:false,error:`${error.code||'请求失败'}：${error.message}`,elapsedMs:performance.now()-startedAt}}));
      throw error;
    } finally {clearTimeout(timeout);state.apiControllers.delete(controller);}
  }

  function invalidateApiRequests(){
    state.connectionEpoch++;
    state.operationWatch=null;
    for(const controller of state.apiControllers)controller.abort();
    state.apiControllers.clear();
  }

  function markBackendOffline(){
    state.backendOffline=true;
    $('effective-formation').textContent='未知 · API 失联';
    $('formation-settled').textContent='未知 · 最后结果不能确认当前收敛';
    $('formation-channel').textContent='B 配置通道未知 · API 失联';
    setPill('operator-connection',false,'任务 API 失联 · 历史状态');
    $('mission-state').textContent='连接失效 · 最后状态 '+readableState(state.mission?.state);
    ['validate-mission','create-mission','start-mission','stop-mission','apply-formation','recovery-check','recovery-land','spawn-apply','spawn-validate','spawn-verify','prepare-next-mission'].forEach(id=>setButton(id,false));
    message('任务 API 无响应。当前任务与清理结果仅为最后记录，不能确认已经停止或释放控制权。请重新连接查询；不会自动重发飞行操作。','error');
  }

  async function checkBackendHealth(){
    if(state.healthBusy||state.backendLoading||state.telemetryDisconnected||!state.capabilities||!state.token)return;
    state.healthBusy=true;
    const epoch=state.connectionEpoch;
    try{await api('/capabilities');}catch(_){if(epoch===state.connectionEpoch)markBackendOffline();}
    finally{state.healthBusy=false;}
  }

  function newRequestId(kind) {
    if (!state.requestIds[kind]) {
      state.requestIds[kind] = `${kind}-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
      persist();
    }
    return state.requestIds[kind];
  }

  function resetRequest(kind) {
    delete state.requestIds[kind];
    delete state.requestSignatures[kind];
    persist();
  }

  function formationRequestId(missionId, form, revision) {
    const key = `formation-${missionId}`;
    const signature = JSON.stringify({
      expected_revision: revision,
      formation: { shape: form.shape, spacing_m: form.spacing },
    });
    if (state.requestSignatures[key] !== signature) {
      state.requestIds[key] = `${key}-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
      state.requestSignatures[key] = signature;
      persist();
    }
    return state.requestIds[key];
  }

  function formatVector(value, digits = 2) {
    return Array.isArray(value) ? value.map((v) => Number(v).toFixed(digits)).join(", ") : "—";
  }

  function escapeHtml(value) {
    return String(value ?? "").replace(/[&<>"']/g, (character) => ({
      "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
    })[character]);
  }

  function formatFormation(value) {
    if (!value) return "—";
    return `${value.shape || "未知"} / ${Number(value.spacing_m || 0).toFixed(1)} m`;
  }

  function formatAge(receivedAt) {
    if (!Number.isFinite(Number(receivedAt))) return "未知";
    const ageMs = Math.max(0, Date.now() - Number(receivedAt));
    return ageMs < 1000 ? `${ageMs} ms 前` : `${(ageMs / 1000).toFixed(1)} s 前`;
  }

  function readableState(value) {
    return ({ READY: "待启动", STARTING: "启动中", TAKING_OFF: "起飞中", RUNNING: "飞行中", STOPPING: "停止中", LANDING: "降落中", COMPLETED: "已完成", STOPPED: "已停止", FAILED: "失败", INTERRUPTED: "已中断" })[value] || value || "未知";
  }

  function setButton(id, enabled) { $(id).disabled = !enabled || state.backendOffline; }

  function updateMissionEditingState() {
    const locked = state.backendOffline || ACTIVE_MISSION_STATES.has(state.mission?.state) || state.preflightBusy;
    ["goal-x", "goal-y", "goal-z", "formation-shape", "formation-spacing"].forEach((id) => {
      $(id).disabled = locked;
    });
    if (runtimeFormationEditable()) {
      $('formation-shape').disabled = false;
      $('formation-spacing').disabled = false;
    }
    if (state.capabilities?.supports?.initial_formation === false) {
      $("formation-shape").disabled = true;
      $("formation-spacing").disabled = true;
    }
    if (!state.capabilities) ['goal-x','goal-y','goal-z','formation-shape','formation-spacing'].forEach(id=>{$(id).disabled=true;});
    const startsReady = !state.capabilities?.supports?.spawn_edit ||
      (state.capabilities.spawn_verified === true && !spawnDraftChanged() && !state.spawnBusy);
    setButton("validate-mission", Boolean(state.capabilities) && !locked && startsReady);
    setButton("create-mission", Boolean(state.capabilities) && !locked && startsReady);
    if (state.capabilities?.supports?.initial_formation !== false && !state.capabilities?.shapes?.includes($('formation-shape').value)) {
      setButton('validate-mission',false);setButton('create-mission',false);
    }
    if (!startsReady && state.capabilities?.supports?.spawn_edit) setButton("start-mission", false);
    const note = $("goal-z-note");
    if (note && state.mission?.mission_id && !locked) {
      note.textContent = "当前任务终点已由后端记录；修改 X/Y 后请点击“创建任务”创建新任务。提交队形修改只修改队形，不修改终点。Z 仍由后端能力接口固定。";
    } else if (note && ACTIVE_MISSION_STATES.has(state.mission?.state)) {
      note.textContent = "任务执行中，终点已锁定；当前版本不支持飞行中修改终点。";
    } else if (note && state.preflightBusy) {
      note.textContent = '预检进行中，配置暂时锁定；请查看真实请求耗时与返回结果。';
    } else if (note) {
      note.textContent='终点可通过地图或 X/Y 输入修改；巡航 Z 和执行权限以能力接口为准。';
    }
    if (note && state.capabilities?.supports?.goal_edit === false) note.textContent = "城市单机使用已验证的 PlayerStart → MissionEnd；终点和巡航高度固定。";
    if (note && !startsReady) note.textContent = "五机起点尚未实际应用并复核。请先通过起点配置接口完成应用/验证，再重新读取后端能力。";
  }

  function runtimeFormationEditable() {
    return !state.backendOffline && !state.telemetryDisconnected && !state.preflightBusy
      && !state.formationBusy && state.mission?.state === 'RUNNING'
      && state.capabilities?.supports?.runtime_formation === 'requires_B_heartbeat'
      && state.mission.b_control_online === true && !state.mission.pending_formation
      && !state.mission.manual_intervention_required;
  }

  function formValues() {
    const caps = state.capabilities;
    const zDefault = caps?.cruise_z_ned_m ?? -2;
    const x = Number($("goal-x").value);
    const y = Number($("goal-y").value);
    const z = $("goal-z").value === "" ? Number(zDefault) : Number($("goal-z").value);
    const spacing = Number($("formation-spacing").value);
    if (![x, y, z, spacing].every(Number.isFinite)) throw new Error("终点坐标和队形间距必须是有效数字");
    if ($('goal-x').value.trim()==='' || $('goal-y').value.trim()==='') throw new Error('请先选择或输入终点坐标');
    if (caps?.supports?.initial_formation !== false && !caps?.shapes?.includes($('formation-shape').value)) throw new Error('当前后端未开放此队形');
    return { x, y, z, spacing, shape: $("formation-shape").value };
  }

  function missionBody(kind = "create") {
    if (!state.capabilities || !state.map) throw new Error("请先读取能力和地图");
    const form = formValues();
    const body = {
      request_id: '',
      map_id: state.map.map_id,
      map_revision: state.map.map_revision,
      vehicle_names: state.capabilities.vehicle_names,
      leader: state.capabilities.leader,
      leader_goal_ned_m: [form.x, form.y, form.z],
      formation: { shape: form.shape, spacing_m: form.spacing },
    };
    if (state.capabilities.supports?.spawn_edit) {
      if (!state.capabilities.spawn_verified || !state.capabilities.spawn_configuration_id || !Number.isInteger(state.capabilities.spawn_revision)) throw new Error("起点配置尚未实际应用并验证");
      body.spawn_configuration_id = state.capabilities.spawn_configuration_id;
      body.spawn_revision = state.capabilities.spawn_revision;
    }
    const signature = bodySignature(body);
    // Include map/spawn revisions, not just editable fields. Preserve the ID for exact retries.
    // Legacy stored IDs have no signature and must not be reused for new content.
    if (state.requestSignatures[kind] !== signature) resetRequest(kind);
    body.request_id = newRequestId(kind);
    state.requestSignatures[kind] = signature;
    persist();
    return body;
  }

  function bodySignature(body) {
    return JSON.stringify({ ...body, request_id: "" });
  }

  function renderCapabilities() {
    const caps = state.capabilities;
    if (!caps) return;
    $("fleet-summary").textContent = `${caps.vehicle_names.length} 机 / ${caps.leader} 领航`;
    $("fleet-fields").innerHTML = caps.vehicle_names.map((name) => `<span class="fleet-chip">${escapeHtml(name)}${name === caps.leader ? " · 领航" : " · 跟随"}</span>`).join("");
    $("formation-spacing").min = String(caps.spacing_m.min);
    $("formation-spacing").max = String(caps.spacing_m.max);
    $("formation-spacing").value = Math.max(caps.spacing_m.min, Math.min(caps.spacing_m.max, Number($("formation-spacing").value) || caps.spacing_m.min));
    const cruiseZ = Number(caps.cruise_z_ned_m);
    $("goal-z").value = Number.isFinite(cruiseZ) ? cruiseZ.toFixed(1) : "";
    if (caps.supports?.spawn_edit && Array.isArray(caps.default_goal_ned_m) && !state.mission
        && !$("goal-x").value && !$("goal-y").value) {
      $("goal-x").value = Number(caps.default_goal_ned_m[0]).toFixed(2);
      $("goal-y").value = Number(caps.default_goal_ned_m[1]).toFixed(2);
    }
    const altitudeEditable = Boolean(caps.supports?.speed_altitude_edit);
    $("goal-z").readOnly = !altitudeEditable;
    $("goal-z-note").textContent = altitudeEditable
      ? "当前后端允许修改 Z；直接点击地图会填写 X/Y，起点由后端预检返回 actual_start。"
      : `Z 由后端能力接口固定为巡航高度 ${Number.isFinite(cruiseZ) ? cruiseZ.toFixed(1) : "—"} m；当前版本不支持自由修改。直接点击地图会填写 X/Y。`;
    $("formation-limit").textContent = `安全距离 ${Number(caps.safety_distance_m).toFixed(1)} m；间距 ${Number(caps.spacing_m.min).toFixed(1)}–${Number(caps.spacing_m.max).toFixed(1)} m；巡航 Z=${Number.isFinite(cruiseZ) ? cruiseZ.toFixed(1) : "—"} m`;
    const supports = caps.supports || {};
    if (supports.initial_formation === false) {
      $("formation-shape").innerHTML = '<option value="single">单机</option>';
      $("formation-spacing").value = "0";
    } else {
      const selected = $('formation-shape').value;
      const names = {line:'横队',column:'纵队',vee:'V 字队',diamond:'菱形',ring:'环形',circle:'环形'};
      const choices=[...new Set([...['line','column','vee','diamond','ring'],...(caps.shapes||[])])];
      $('formation-shape').replaceChildren(...choices.map(shape=>{const option=document.createElement('option');option.value=shape;option.disabled=!caps.shapes?.includes(shape);option.textContent=`${names[shape]||shape}${option.disabled?' · 后端暂不可用':''}`;return option;}));
      $('formation-shape').value=caps.shapes?.includes(selected)?selected:(caps.shapes?.[0]||'');
    }
    document.querySelector('.formation-block').hidden = supports.initial_formation === false;
    ["goal-x", "goal-y"].forEach((id, i) => {
      $(id).readOnly = supports.goal_edit === false;
      if (supports.goal_edit === false && caps.default_goal_ned_m) $(id).value = Number(caps.default_goal_ned_m[i]).toFixed(2);
    });
    $("capabilities-detail").innerHTML = `
      <div class="capability-row"><span>飞行开关</span><strong>${caps.flight_enabled ? "已开启" : "未开启 --allow-flight"}</strong></div>
      <div class="capability-row"><span>机群与领航机</span><strong>${caps.vehicle_names.join(", ")} / ${caps.leader}</strong></div>
      <div class="capability-row"><span>队形</span><strong>${(caps.shapes || []).join(" / ")}</strong></div>
      <div class="capability-row"><span>可用功能</span><span class="capability-list">${Object.entries(supports).filter(([, v]) => v).map(([k]) => `<span class="capability-chip">${k}</span>`).join("") || "—"}</span></div>
      <div class="capability-row"><span>暂不支持</span><strong>${Object.entries(supports).filter(([, v]) => !v).map(([k]) => k).join(", ") || "—"}</strong></div>`;
    setButton("validate-mission", true);
    setButton("create-mission", true);
    $("recovery-check").hidden = false;
    setButton("recovery-check", !ACTIVE_MISSION_STATES.has(state.mission?.state));
    updateMissionEditingState();
    window.dispatchEvent(new CustomEvent('uav:capabilities',{detail:caps}));
  }

  function spawnEditable() {
    return Boolean(state.capabilities?.supports?.spawn_edit && state.map?.spawn_rules && state.spawnDraft);
  }

  function spawnLocked() {
    return state.backendOffline || state.spawnBusy || Boolean(state.spawnCurrent?.pending_spawn_configuration_id)
      || ['APPLYING','VERIFYING'].includes(state.spawnItem?.state)
      || state.preflightBusy || ACTIVE_MISSION_STATES.has(state.mission?.state);
  }

  function spawnDraftChanged() {
    if (!state.capabilities?.supports?.spawn_edit) return false;
    const active = state.spawnCurrent?.active?.vehicle_starts;
    return !active || JSON.stringify(state.spawnDraft) !== JSON.stringify(active);
  }

  function spawnDraftError() {
    if (!spawnEditable()) return '出生点接口未连接';
    const rules = state.map.spawn_rules;
    const names = state.capabilities.vehicle_names;
    const margin = Number(rules.takeoff_clearance_m);
    const points = [];
    for (const name of names) {
      const point = state.spawnDraft[name]?.position_ned_m;
      if (!Array.isArray(point) || point.length !== 3 || !point.every(Number.isFinite)) return `${name} 坐标无效`;
      if (!rules.regions.some(({ bounds_xy_m: b }) =>
        point[0] >= b[0] + margin && point[0] <= b[1] - margin &&
        point[1] >= b[2] + margin && point[1] <= b[3] - margin)) return `${name} 不在可编辑区域内`;
      if (points.some((other) => Math.hypot(point[0] - other[0], point[1] - other[1]) < rules.minimum_separation_m))
        return `${name} 与其他起点距离不足 ${rules.minimum_separation_m} m`;
      points.push(point);
    }
    return '';
  }

  function updateSpawnControls() {
    if (!spawnEditable()) return;
    const invalid = spawnDraftError();
    const locked = spawnLocked();
    $("spawn-validate").disabled = locked || Boolean(invalid);
    $("spawn-apply").disabled = locked || Boolean(invalid) ||
      (state.capabilities.spawn_verified && !spawnDraftChanged());
    $("spawn-reset").disabled = locked;
    $("spawn-verify").disabled = locked;
    const next=$('prepare-next-mission');
    const finished=TERMINAL_MISSION_STATES.has(state.mission?.state);
    if(next)next.disabled=locked||!finished||state.mission?.manual_intervention_required===true||!state.spawnCurrent?.active;
    const nextHint=$('next-mission-hint');
    if(nextHint)nextHint.textContent=state.mission?.manual_intervention_required
      ? '上轮清理尚未确认：请先完成失败任务恢复，不能重启仿真或准备下一轮。'
      : finished?'上轮已结束。点击“按已保存起点准备下一轮”将重启受控仿真；验证通过后重新预检、创建并手动启动新任务。'
        :'任务运行时不能重置起点。任务结束且清理确认后，可在此准备下一轮；不会自动起飞。';
    updateMissionEditingState();
    if (invalid) $("spawn-message").textContent = invalid;
  }

  function renderSpawn() {
    const enabled = spawnEditable();
    $("spawn-panel").hidden = !enabled;
    if (!enabled) return;
    const active = state.spawnCurrent.active;
    const item = state.spawnItem || active;
    const verified = state.capabilities.spawn_verified && active?.state === 'VERIFIED' && !spawnDraftChanged();
    const applying = ['APPLYING','VERIFYING'].includes(item?.state) || state.spawnCurrent.pending_spawn_configuration_id;
    setPill('spawn-status', verified, applying ? `${item?.state==='VERIFYING'?'复核中':'应用中'} · 等待后端确认` : verified ? `已实测验证 · v${active.revision}` :
      (['FAILED','INTERRUPTED'].includes(item?.state) ? `${item.state==='FAILED'?'应用失败':'应用已中断'} · 尚未验证` : spawnDraftChanged() ? '草稿待应用' : (item?.state || '候选位置')));
    $("spawn-verify").hidden = !item || !['AWAITING_RESTART', 'NEEDS_RECHECK', 'FAILED','INTERRUPTED'].includes(item.state);
    $("spawn-verify").textContent = '复核现有仿真';
    const fields = $("spawn-fields");
    fields.innerHTML = state.capabilities.vehicle_names.map((name) => {
      const point = state.spawnDraft[name]?.position_ned_m || [0, 0, 0];
      return `<div class="spawn-aircraft"><span class="spawn-name">${escapeHtml(name)}</span><div class="spawn-coordinate-row">` +
        `<label>X 北<input type="number" step="0.1" data-spawn-name="${escapeHtml(name)}" data-spawn-axis="0" value="${Number(point[0]).toFixed(2)}"></label>` +
        `<label>Y 东<input type="number" step="0.1" data-spawn-name="${escapeHtml(name)}" data-spawn-axis="1" value="${Number(point[1]).toFixed(2)}"></label>` +
        `</div></div>`;
    }).join('');
    fields.querySelectorAll('input').forEach((input) => { input.disabled = spawnLocked(); });
    if (!$("spawn-message").textContent || $("spawn-message").dataset.default === 'true') {
      $("spawn-message").textContent = verified ? '起点已实测验证。改动草稿后需重新应用。' :
        ['FAILED','INTERRUPTED'].includes(item?.state) ? `${item.state}：${item.reason || '上次应用未完成'}。当前未允许创建任务；仿真仍存在且匹配时可复核，否则需重新应用。` :
          '拖动地图上的起点或输入坐标；应用会重启受控仿真并复核，不会自动起飞。';
      $("spawn-message").dataset.default = 'true';
    }
    updateSpawnControls();
  }

  function resetSpawnDraft() {
    const source = state.spawnCurrent?.active?.vehicle_starts
      || (['APPLYING','VERIFYING','INTERRUPTED','FAILED','AWAITING_RESTART','NEEDS_RECHECK'].includes(state.spawnItem?.state) ? state.spawnItem.vehicle_starts : null)
      || state.spawnCurrent?.default_vehicle_starts;
    state.spawnDraft = source ? JSON.parse(JSON.stringify(source)) : null;
    resetRequest('spawn-validate'); resetRequest('spawn-create');
    $("spawn-message").dataset.default = 'true';
    renderSpawn(); renderMap();
  }

  function spawnBody(kind) {
    const problem = spawnDraftError();
    if (problem) throw new Error(problem);
    return { request_id: newRequestId(kind), map_id: state.map.map_id,
      map_revision: state.map.map_revision, vehicle_starts: JSON.parse(JSON.stringify(state.spawnDraft)) };
  }

  async function refreshSpawn(keepDraft = true) {
    const [caps, map, current] = await Promise.all([
      api('/capabilities'), api('/maps/current'), api('/spawn-configurations/current')]);
    state.capabilities = caps; state.map = map; state.spawnCurrent = current;
    if (!keepDraft || !state.spawnDraft) resetSpawnDraft();
    else { renderSpawn(); renderMap(); }
    renderCapabilities();
  }

  async function pollSpawnOperation(requestId, configurationId) {
    if (state.spawnWatch) return;
    const watch = {id:`spawn-watch-${configurationId}`,requestId,label:'出生点应用与物理复核',startedAt:performance.now(),interactive:true};
    state.spawnWatch=watch;
    state.spawnCurrent.pending_spawn_configuration_id=configurationId;
    window.dispatchEvent(new CustomEvent('uav:request',{detail:{...watch,phase:'start'}}));
    let completed=false,ended=false;
    try {
      // Read-only queries resume across a page refresh; no Apply or Verify is replayed.
      while (!state.telemetryDisconnected && state.spawnWatch===watch) {
        const item = await api(`/spawn-configurations/${encodeURIComponent(configurationId)}`);
        if (state.spawnWatch!==watch || state.telemetryDisconnected) return;
        state.spawnItem=item;
        const operation=requestId ? await api(`/operations/${encodeURIComponent(requestId)}`) : null;
        const terminal=['VERIFIED','FAILED','AWAITING_RESTART','INTERRUPTED','NEEDS_RECHECK'].includes(item.state);
        if (terminal) {
          completed=true;
          await refreshSpawn(item.state!=='VERIFIED');
          state.spawnItem=item;renderSpawn();
          if (['FAILED','INTERRUPTED'].includes(item.state)) {
            const error=new Error(operation?.reason || item.reason || '出生点应用未完成');error.code=item.error || 'spawn_application_failed';throw error;
          }
          $('spawn-message').dataset.default='false';
          $('spawn-message').textContent=item.state==='VERIFIED'
            ? '五机实际起点已验证，可以预检并创建任务。'
            : '仿真尚需复核；请查看具体状态，确认实例匹配后使用“复核现有仿真”。';
          window.dispatchEvent(new CustomEvent('uav:request',{detail:{...watch,phase:'finish',ok:true,elapsedMs:performance.now()-watch.startedAt}}));
          return;
        }
        renderSpawn();
        const seconds=((performance.now()-watch.startedAt)/1000).toFixed(1);
        $('spawn-message').dataset.default='false';
        $('spawn-message').textContent=`后端状态 ${item.state} · 已等待 ${seconds} s。等待实际机位与几何复核；尚未允许创建任务，请勿重复应用。`;
        await new Promise(resolve=>setTimeout(resolve,1000));
      }
    } catch(error) {
      ended=true;
      window.dispatchEvent(new CustomEvent('uav:request',{detail:{...watch,phase:'finish',ok:false,error:error.message,elapsedMs:performance.now()-watch.startedAt}}));
      throw error;
    } finally {
      if(!completed&&!ended) window.dispatchEvent(new CustomEvent('uav:request',{detail:{...watch,phase:'finish',ok:false,error:'状态查询已停止，尚未确认应用结果。重新连接只查询原配置，不重发应用。',elapsedMs:performance.now()-watch.startedAt}}));
      if(state.spawnWatch===watch)state.spawnWatch=null;
    }
  }

  async function runSpawnAction(action) {
    if (spawnLocked()) return;
    if(action==='next'){
      if(!TERMINAL_MISSION_STATES.has(state.mission?.state)||state.mission.manual_intervention_required||!state.spawnCurrent?.active)return;
      if(!window.confirm('将安全重启本服务管理的仿真，使无人机重新生成在已保存起点。不会飞回起点，也不会自动起飞。是否准备下一轮？'))return;
      state.spawnDraft=JSON.parse(JSON.stringify(state.spawnCurrent.active.vehicle_starts));
      resetRequest('spawn-validate');resetRequest('spawn-create');
      action='apply';
    }
    state.spawnBusy = true; updateSpawnControls();
    try {
      if (action === 'validate') {
        const result = await api('/spawn-configurations/validate', { method: 'POST', body: spawnBody('spawn-validate') });
        $("spawn-message").dataset.default = 'false';
        $("spawn-message").textContent = result.valid ? '静态候选校验通过；尚未应用到仿真。' : '静态候选校验未通过。';
      } else if (action === 'apply') {
        await api('/spawn-configurations/validate', { method: 'POST', body: spawnBody('spawn-validate') });
        const created = await api('/spawn-configurations', { method: 'POST', body: spawnBody('spawn-create') });
        state.spawnItem = created.spawn_configuration;
        const id = state.spawnItem.spawn_configuration_id;
        state.spawnConfigurationId = id; setStoredValue('uav.operator.spawnConfigurationId', id);
        const reply = await api(`/spawn-configurations/${encodeURIComponent(id)}/apply`, {
          method: 'POST', body: { request_id: newRequestId(`spawn-apply-${id}`), expected_revision: state.spawnItem.revision },
        });
        $("spawn-message").dataset.default = 'false';
        $("spawn-message").textContent = '应用请求已接受；等待实际机位复核。';
        await pollSpawnOperation(reply.request_id, id);
      } else if (action === 'verify' && state.spawnItem) {
        const id = state.spawnItem.spawn_configuration_id;
        const reply = await api(`/spawn-configurations/${encodeURIComponent(id)}/verify`, {
          method: 'POST', body: { request_id: newRequestId(`spawn-verify-${id}-${state.spawnItem.revision}`), expected_revision: state.spawnItem.revision },
        });
        await pollSpawnOperation(reply.request_id, id);
      }
    } catch (error) {
      $("spawn-message").dataset.default = 'false';
      $("spawn-message").textContent = `${error.code || '操作失败'}：${error.message}`;
      // A failed Apply must not replay an immutable old create/apply receipt on the next explicit retry.
      if (action === 'apply') { resetRequest('spawn-validate'); resetRequest('spawn-create'); }
    } finally { state.spawnBusy = false; renderSpawn(); }
  }

  function renderMap() {
    window.dispatchEvent(new CustomEvent('uav:map-overlays', { detail: {
      map: state.map, missionGoal: state.mission?.config?.leader_goal_ned_m || null,
      draftGoal: state.selectedGoal || state.validation?.config?.leader_goal_ned_m || null,
      slots: state.validation?.terminal_slots_preview || state.mission?.terminal_slots_preview || {},
    } }));
    const mapNode = $("map");
    mapNode.querySelectorAll(".map-marker, .trail-line, .map-empty").forEach((node) => node.remove());
    if (!state.map) {
      const empty = document.createElement("div"); empty.className = "map-empty"; empty.textContent = "连接任务 API 后读取真实地图"; mapNode.appendChild(empty); return;
    }
    const [dataMinX, dataMaxX, dataMinY, dataMaxY] = state.map.bounds_xy_m;
    const dataWidth = Math.max(0.001, dataMaxX - dataMinX);
    const dataHeight = Math.max(0.001, dataMaxY - dataMinY);
    const aspect = mapNode.clientWidth > 0 && mapNode.clientHeight > 0 ? mapNode.clientWidth / mapNode.clientHeight : 1;
    const centerX = (dataMinX + dataMaxX) / 2;
    const centerY = (dataMinY + dataMaxY) / 2;
    const viewWidth = Math.max(dataWidth, dataHeight * aspect) / state.mapZoom;
    const viewHeight = viewWidth / aspect;
    const minX = centerX - viewWidth / 2;
    const maxX = centerX + viewWidth / 2;
    const minY = centerY - viewHeight / 2;
    const maxY = centerY + viewHeight / 2;
    $("map-coverage").textContent = `数据覆盖：X ${dataMinX.toFixed(1)}–${dataMaxX.toFixed(1)} m / Y ${dataMinY.toFixed(1)}–${dataMaxY.toFixed(1)} m · 视图 ${state.mapZoom.toFixed(2)}× · ${state.map.coverage || "partial"}`;
    function point(value) { return [((value[0] - minX) / (maxX - minX)) * 100, ((maxY - value[1]) / (maxY - minY)) * 100]; }
    function place(node, value) { const [left, top] = point(value); node.style.left = `${left}%`; node.style.top = `${top}%`; }
    if (spawnEditable()) {
      for (const region of state.map.spawn_rules.regions) {
        const [x0, x1, y0, y1] = region.bounds_xy_m;
        const node = document.createElement('div'); node.className = 'map-marker spawn-region';
        place(node, [(x0 + x1) / 2, (y0 + y1) / 2]);
        node.style.width = `${(x1 - x0) / viewWidth * 100}%`;
        node.style.height = `${(y1 - y0) / viewHeight * 100}%`;
        mapNode.appendChild(node);
      }
    }
    for (const obstacle of state.map.obstacles || []) {
      const [loX, loY] = obstacle.min_ned_m; const [hiX, hiY] = obstacle.max_ned_m;
      const node = document.createElement("div"); node.className = "map-marker obstacle-marker";
      node.style.left = `${((loX + hiX) / 2 - minX) / viewWidth * 100}%`;
      node.style.top = `${(maxY - (loY + hiY) / 2) / viewHeight * 100}%`;
      node.style.width = `${(hiX - loX) / viewWidth * 100}%`; node.style.height = `${(hiY - loY) / viewHeight * 100}%`; node.title = `${obstacle.id || "obstacle"} · measured render mesh AABB`; mapNode.appendChild(node);
    }
    const starts = state.validation?.actual_start || state.spawnCurrent?.active?.actual_start || {};
    for (const [name, item] of Object.entries(starts)) {
      if (!Array.isArray(item.position_ned_m)) continue;
      const node = document.createElement("div"); node.className = "map-marker start-marker"; place(node, item.position_ned_m); node.title = `${name} 实测起点`; mapNode.appendChild(node);
    }
    if (spawnEditable()) {
      const invalid = spawnDraftError();
      for (const [name, item] of Object.entries(state.spawnDraft)) {
        const node = document.createElement('button'); node.type = 'button';
        node.className = `map-marker spawn-draft ${invalid ? 'invalid' : ''}`;
        node.dataset.spawnMarker = name; node.title = `${name} 候选出生点，拖动修改`;
        node.setAttribute('aria-label', `${name} 候选出生点`);
        node.innerHTML = `<span class="marker-label">${escapeHtml(name)}</span>`;
        place(node, item.position_ned_m); node.disabled = spawnLocked(); mapNode.appendChild(node);
      }
    }
    const preview = state.validation?.terminal_slots_preview || state.mission?.terminal_slots_preview || {};
    for (const [name, value] of Object.entries(preview)) {
      const node = document.createElement("div"); node.className = "map-marker slot-marker"; place(node, value); node.innerHTML = `<span class="marker-label">槽位 ${escapeHtml(name)}</span>`; mapNode.appendChild(node);
    }
    // A terminal mission can retain its last runtime snapshot after Unreal
    // has been restarted.  Keep that history in the status cards, but never
    // draw stale slot targets as if they were current aircraft positions.
    const currentSlots = state.mission?.formation_runtime_stale ? {} : (state.mission?.formation_runtime?.slot_targets_ned_m || {});
    for (const [name, value] of Object.entries(currentSlots)) {
      const node = document.createElement("div"); node.className = "map-marker slot-marker current-slot"; place(node, value); node.innerHTML = `<span class="marker-label">实际目标 ${escapeHtml(name)}</span>`; node.title = "B/A 当前回报的编队或临时跟随目标"; mapNode.appendChild(node);
    }
    const formGoal = ["goal-x", "goal-y", "goal-z"].map((id) => Number($(id).value));
    const formGoalIsValid = formGoal.every(Number.isFinite) && $("goal-x").value !== '' && $("goal-y").value !== '';
    const missionGoal = state.mission?.config?.leader_goal_ned_m;
    const draftGoal = state.selectedGoal
      || (formGoalIsValid && !ACTIVE_MISSION_STATES.has(state.mission?.state) ? formGoal : null);
    const sameGoal = (a, b) => Array.isArray(a) && Array.isArray(b) && a.length >= 3 && b.length >= 3
      && a.every((value, index) => Math.abs(Number(value) - Number(b[index])) < 0.001);
    const renderGoal = (value, className, title, label = "") => {
      const node = document.createElement("div");
      node.className = `map-marker ${className}`;
      node.style.pointerEvents = "none";
      place(node, value);
      node.title = title;
      if (label) node.innerHTML = `<span class="marker-label">${escapeHtml(label)}</span>`;
      mapNode.appendChild(node);
    };
    if (missionGoal) {
      renderGoal(missionGoal, "goal-marker", "当前任务终点（后端已记录）", "当前终点");
      if (draftGoal && !sameGoal(draftGoal, missionGoal)) {
        renderGoal(draftGoal, "draft-goal-marker", "待创建的新任务终点；提交队形修改不会使用此坐标", "待创建终点");
      }
    } else if (draftGoal) {
      renderGoal(draftGoal, "goal-marker", "待提交的领航机任务终点", "任务终点");
    }
    const telemetryLive = state.telemetryFrame && state.telemetryFrame.status !== "OFFLINE" && Object.keys(state.telemetryFrame.drones || {}).length;
    const runtimeLive = state.runtimeFrame && state.runtimeFrame.status !== "OFFLINE" && !state.runtimeFrame.stale && Object.keys(state.runtimeFrame.drones || {}).length;
    const liveFrame = telemetryLive ? state.telemetryFrame : (runtimeLive ? state.runtimeFrame : null);
    const drones = liveFrame?.drones || {};
    const names = Object.keys(drones);
    for (const [name, drone] of Object.entries(drones)) {
      if (!Array.isArray(drone.position_ned_m)) continue;
      const node = document.createElement("button"); node.type = "button"; node.className = `map-marker drone-marker ${drone.valid ? "" : "invalid"} ${state.selectedVehicle === name ? "selected" : ""}`; node.style.background = COLORS[names.indexOf(name) % COLORS.length]; place(node, drone.position_ned_m); node.title = `${name}：定位地图`; node.innerHTML = `<span class="marker-label">${escapeHtml(name)}</span>`; node.addEventListener("click", (event) => { event.stopPropagation(); state.selectedVehicle = name; $("map-coordinates").textContent = `${name} 当前位置：${formatVector(drone.position_ned_m)} NED · 数据${formatAge(drone.received_at_unix_ms)}`; renderMap(); }); mapNode.appendChild(node);
    }
    renderTrails(mapNode, point);
  }

  function renderTrails(mapNode, point) {
    for (const [name, points] of state.trails) {
      for (let i = 1; i < points.length; i += 1) {
        const a = point(points[i - 1]); const b = point(points[i]); const line = document.createElement("div"); line.className = "trail-line"; line.style.background = COLORS[Array.from(state.trails.keys()).indexOf(name) % COLORS.length];
        const dx = (b[0] - a[0]) * mapNode.clientWidth / 100; const dy = (b[1] - a[1]) * mapNode.clientHeight / 100; line.style.left = `${a[0]}%`; line.style.top = `${a[1]}%`; line.style.width = `${Math.sqrt(dx * dx + dy * dy)}px`; line.style.transform = `rotate(${Math.atan2(dy, dx)}rad)`; mapNode.appendChild(line);
      }
    }
  }

  function renderPreflight(result) {
    state.validation = result;
    state.validationSignature = result?.config ? bodySignature({ ...result.config, request_id: "" }) : "";
    const node = $("preflight-result");
    node.className = "preflight-result ok";
    const starts = Object.entries(result.actual_start || {}).map(([name, value]) => `<div class="preview-item"><strong>${escapeHtml(name)} 实测起点</strong>${formatVector(value.position_ned_m)}<br><span class="muted">yaw ${Number(value.yaw_rad || 0).toFixed(2)} rad</span></div>`).join("");
    const slots = Object.entries(result.terminal_slots_preview || {}).map(([name, value]) => `<div class="preview-item"><strong>${escapeHtml(name)} 名义槽位</strong>${formatVector(value)}</div>`).join("");
    node.innerHTML = `<strong>预检通过：只表示任务配置可提交，尚未启动飞行。</strong><div class="preview-grid">${starts}${slots}</div><p class="muted">${escapeHtml(result.preview_semantics || "名义槽位预览不等于无碰撞路径")}</p><p class="muted">${(result.warnings || []).map(escapeHtml).join(" ")}</p>`;
    $("preflight-status").textContent = "预检通过";
    renderMap();
  }

  function renderPreflightError(error) {
    const node = $("preflight-result"); node.className = "preflight-result error"; node.textContent = `${error.code || "请求失败"}：${error.message}`; $("preflight-status").textContent = "预检未通过"; state.validation = null; renderMap();
  }

  function renderMission(mission) {
    if (!mission) return;
    if(state.backendOffline)return;
    if(state.mission?.mission_id===mission.mission_id && Number(mission.revision)<Number(state.mission.revision))return;
    if (state.mission?.mission_id !== mission.mission_id) {
      state.selectedGoal = null;
      state.validation = null;
      state.validationSignature = '';
    }
    state.mission = mission;
    state.savedMissionId = mission.mission_id;
    persist();
    if (state.formMissionId !== mission.mission_id) {
      const goal = mission.config?.leader_goal_ned_m || [];
      if (goal.length >= 2) {
        $("goal-x").value = Number(goal[0]).toFixed(2);
        $("goal-y").value = Number(goal[1]).toFixed(2);
      }
      if (goal.length >= 3 && state.capabilities?.supports?.speed_altitude_edit) {
        $("goal-z").value = Number(goal[2]).toFixed(2);
      }
      const formation = mission.config?.formation || mission.requested_formation || {};
      if (formation.shape) $("formation-shape").value = formation.shape;
      if (Number.isFinite(Number(formation.spacing_m))) $("formation-spacing").value = Number(formation.spacing_m);
      state.formMissionId = mission.mission_id;
    }
    if (TERMINAL_MISSION_STATES.has(mission.state)) {
      resetRequest("create");
      $("create-mission").textContent = "创建新任务";
    } else {
      $("create-mission").textContent = "创建任务";
    }
    $("mission-state").textContent = readableState(mission.state);
    $("mission-id").textContent = mission.mission_id ? mission.mission_id.slice(0, 12) : "—";
    $("mission-revision").textContent = mission.revision ?? "—";
    $("requested-formation").textContent = formatFormation(mission.requested_formation);
    $("applied-formation").textContent = formatFormation(mission.applied_formation);
    if(mission.applied_revision!=null)$('applied-formation').textContent+=` · revision ${mission.applied_revision}`;
    const runtimeFormation = mission.formation_runtime;
    $("effective-formation").textContent = mission.formation_runtime_stale || !runtimeFormation ? "未知" : (runtimeFormation.effective_mode || "未知");
    const convergence = mission.formation_convergence;
    const currentSettlement=mission.state==='RUNNING'&&mission.b_control_online===true&&mission.formation_runtime_stale===false;
    $("formation-settled").textContent = convergence?.physical_settled && currentSettlement ? "已实际收敛" :
      (convergence ? `未确认（${convergence.reason || "等待稳定"}）` : "未知");
    $('formation-channel').textContent = mission.b_control_online === true ? 'B 配置通道在线' : mission.b_control_online === false ? 'B 配置通道离线' : 'B 配置通道未知';
    const bResult=mission.b_status;
    $('formation-status-reason').textContent = [
      mission.pending_formation ? `PENDING · 等待请求 revision ${mission.pending_formation.revision}` : '',
      bResult ? `最近 B 回执 ${bResult.state} · revision ${bResult.revision} · ${bResult.reason||'无附加原因'}` : '',
      mission.formation_runtime_stale ? '实际编队状态未接入或已过期' : '',
      runtimeFormation?.reason || '',
      'APPLIED 仅表示配置已采用；物理收敛以 A 的判定为准。'
    ].filter(Boolean).join('；');
    if(bResult)renderOperation({...bResult,kind:'formation',mission_id:mission.mission_id},false);
    if (state.capabilities?.supports?.initial_formation === false) {
      ["requested-formation", "applied-formation", "effective-formation", "formation-settled"].forEach((id) => { $(id).textContent = "单机，不适用"; });
      $("formation-status-reason").textContent = "城市单机由现有轨迹规划与安全网关控制。";
    }
    if (mission.reason) requestMessage(`后端：${mission.reason}`, ["FAILED","INTERRUPTED"].includes(mission.state) ? "error" : "success");
    if (mission.manual_intervention_required) {
      requestMessage(state.capabilities?.mission_mode === 'city_single' ? "城市任务清理未确认，已阻止再次起飞；需要独立核实落地、解除武装和控制进程退出，不能用只读检查代替。" : mission.state === "LANDING" ? "后端正在执行受控恢复，请等待各机清理结果。" :
        "任务清理未确认。仍在空中可请求失败任务恢复降落；已安全落地并释放控制权后可做只读恢复检查。", "error");
    }
    const cleanupResults = mission.recovery?.vehicle_results || mission.vehicle_results || {};
    const cleanupEntries = Object.entries(cleanupResults);
    $("vehicle-cleanup").innerHTML = cleanupEntries.length ? cleanupEntries.map(([name,result]) => {
      const value = result || {};
      if (value.control_never_acquired === true && value.cleanup_verified === true) return `<p><strong>${escapeHtml(name)}</strong>：起飞前取消，从未接管控制，无需降落或解除武装。</p>`;
      return `<p><strong>${escapeHtml(name)}</strong>：落地 ${value.landing_confirmed === true ? "已确认" : "未确认"}；电机解除武装 ${value.disarmed === true ? "已确认" : "未确认"}；API 释放 ${value.api_control_released === true ? "已确认" : "未确认"}${value.reason ? ` · ${escapeHtml(value.reason)}` : ""}</p>`;
    }).join("") : "尚无各机清理结果。";
    renderRuntime(mission.runtime);
    renderMap();
    const active = ACTIVE_MISSION_STATES.has(mission.state);
    const spawnMatches = !state.capabilities?.supports?.spawn_edit || (state.capabilities.spawn_verified === true && !spawnDraftChanged()
      && mission.config?.spawn_configuration_id === state.capabilities.spawn_configuration_id
      && mission.config?.spawn_revision === state.capabilities.spawn_revision);
    setButton("start-mission", mission.state === "READY" && Boolean(state.capabilities?.flight_enabled) && !mission.manual_intervention_required && spawnMatches);
    setButton("stop-mission", (active || mission.state === "INTERRUPTED") && mission.recovery?.state !== "RUNNING");
    $("recovery-check").hidden = false;
    setButton("recovery-check", !active);
    $("recovery-land").hidden = !(state.capabilities?.supports?.recovery_land
      && mission.manual_intervention_required && ["FAILED", "INTERRUPTED"].includes(mission.state));
    setButton("recovery-land", Boolean(state.capabilities?.flight_enabled) && !active);
    updateMissionEditingState();
    const supports = state.capabilities?.supports || {};
    updateSpawnControls();
    setButton("apply-formation", spawnMatches && !state.formationBusy && !state.preflightBusy && !mission.pending_formation && !mission.manual_intervention_required && supports.initial_formation !== false && Boolean(mission.mission_id) && (mission.state === "READY" || runtimeFormationEditable()) && state.capabilities?.shapes?.includes($('formation-shape').value));
    $('apply-formation').title = spawnMatches ? '只修改当前任务队形，不修改终点' : '当前任务绑定的出生点版本已过期，请重新创建任务';
    if (!spawnMatches && mission.state==='READY') requestMessage('当前显示的旧任务绑定了过期出生点版本，请在任务规划中重新创建任务。启动与队形提交已禁用。','error');
    $("apply-formation").hidden = supports.initial_formation === false;
    window.dispatchEvent(new CustomEvent('uav:mission',{detail:mission}));
  }

  function renderOperation(operation, updateCurrent = true) {
    if (!operation) return;
    if(updateCurrent){state.operation = operation;$("operation-state").textContent = `${operation.kind || "操作"}：${operation.state || "未知"}`;}
    const signature=JSON.stringify([operation.state,operation.reason,operation.revision]);
    const key=`${operation.mission_id||state.mission?.mission_id}:${operation.request_id||operation.kind}`;
    if(state.operationSignatures.get(key)===signature)return;
    state.operationSignatures.set(key,signature);
    if(state.operationSignatures.size>200)state.operationSignatures.delete(state.operationSignatures.keys().next().value);
    const log = $("operation-log");
    const item = document.createElement("div"); item.className = "operation-item"; item.innerHTML = `<strong>${escapeHtml(operation.kind || "operation")}</strong><span>${escapeHtml(operation.state || "—")}${operation.reason ? ` · ${escapeHtml(operation.reason)}` : ""}${operation.state==='APPLIED'?' · 配置已采用，不代表物理收敛':''}${operation.revision!=null?` · revision ${escapeHtml(operation.revision)}`:''}${operation.request_id?` · ${escapeHtml(operation.request_id)}`:''}</span>`;
    if(!log.querySelector('.operation-item'))log.replaceChildren();log.prepend(item);
    while(log.children.length>100)log.lastElementChild.remove();
    if (updateCurrent && TERMINAL_OPERATION_STATES.has(operation.state)) requestMessage(`后端已回报：${operation.state}${operation.reason ? `（${operation.reason}）` : ""}${operation.state==='APPLIED'?'；配置已采用，不代表物理收敛。':''}`, operation.state === "FAILED" || operation.state === "REJECTED" ? "error" : "success");
  }

  function renderRuntime(runtime) {
    if (!runtime || typeof runtime !== "object") return;
    // A completed job's last snapshot must not overwrite a fresh live stream.
    const liveAt = Number(state.telemetryFrame?.diagnostics?.received_at_unix_ms);
    const liveAge = Date.now() - liveAt;
    if (state.telemetryFrame?.status !== 'OFFLINE' && Number.isFinite(liveAt) && liveAge >= 0 && liveAge < 2000) return;
    const frame = { type: "telemetry", timestamp: runtime.timestamp_unix_ms, status: runtime.stale ? "PARTIAL_STATE" : "NORMAL", source: "operator-api/runtime", sequence_id: runtime.snapshot_id || "—", stream_id: runtime.stream_id || "runtime", drones: {}, coordination_state: "未知", snapshot: { collection_complete: runtime.collection_complete, collection_duration_s: null, max_receive_skew_s: null }, diagnostics: { received_at_unix_ms: runtime.timestamp_unix_ms, transport_latency_ms: null } };
    const coordination = runtime.coordination || {};
    const states = Object.values(coordination).map((item) => item?.state).filter(Boolean);
    if (states.length) frame.coordination_state = new Set(states).size === 1 ? states[0] : "MIXED";
    for (const [name, value] of Object.entries(runtime.vehicles || {})) {
      const stateValue = value.state || value;
      const status = coordination[name] || {};
      frame.drones[name] = { vehicle_name: name, valid: value.valid !== false && !value.validity_reason, validity_reason: value.validity_reason || "", position_ned_m: stateValue.position_ned_m || null, linear_velocity_ned_mps: stateValue.linear_velocity_ned_mps || stateValue.velocity_ned_mps || null, sim_timestamp_ns: stateValue.timestamp || stateValue.sim_timestamp_ns || null, received_at_unix_ms: runtime.timestamp_unix_ms, coordination_state: status.state || "UNKNOWN", coordination_reason: status.reason || "", active_command_id: status.active_command_id || null };
    }
    state.runtimeFrame = { ...frame, stale: Boolean(runtime.stale) };
    if (!state.telemetryFrame || state.telemetryFrame.status === "OFFLINE" || !Object.keys(state.telemetryFrame.drones || {}).length) renderTelemetry(frame, true);
  }

  function coordinationReasonText(reason) {
    const labels = {
      passage_wait: "窄通道让行，等待优先无人机通过",
      passage_timeout_no_verified_retreat: "通道等待超时，尚无安全退让路线",
      passage_retreat: "沿已检查的历史路线退让",
      navigation_blocked: "暂未找到可行局部路线",
      navigation_smooth_blocked: "平滑后的运动未通过净空检查，保持等待",
      leader_waiting_for_formation: "领航机等待编队跟上",
      formation_wait: "等待有效编队命令",
      lidar_unavailable_at_gateway: "点云不可用或已过期",
      authoritative_snapshot_unavailable: "权威状态不可用或已过期",
      formation_expired_before_dispatch: "编队命令在派发前已过期",
      final_velocity_lidar_clearance: "最终速度未通过点云净空检查",
    };
    return labels[reason] ? `${labels[reason]}（${reason}）` : (reason || "");
  }

  function renderTelemetry(frame, fromRuntime = false) {
    if (!frame) return;
    window.dispatchEvent(new CustomEvent('uav:telemetry', { detail: frame }));
    if (!fromRuntime) state.telemetryFrame = frame;
    if (frame.status === "OFFLINE") {
      $("data-status").textContent = "遥测离线";
      if (!fromRuntime) renderMap();
      return;
    }
    const frameFresh = Number.isFinite(Number(frame.timestamp)) && Date.now() - Number(frame.timestamp) <= 2000;
    $("data-status").textContent = !frameFresh ? "数据已过期" : (frame.status === "NORMAL" ? "状态正常" : "部分状态");
    $("telemetry-source").textContent = `来源：${frame.source || "—"}`;
    $("sequence").textContent = frame.sequence_id ?? "—";
    const snapshot = frame.snapshot || {}; const diagnostics = frame.diagnostics || {};
    $("collection-complete").textContent = snapshot.collection_complete == null ? "—" : (snapshot.collection_complete ? "是" : "否");
    $("collection-duration").textContent = snapshot.collection_duration_s == null ? "—" : `${Number(snapshot.collection_duration_s).toFixed(3)} s`;
    $("max-skew").textContent = snapshot.max_receive_skew_s == null ? "—" : `${Number(snapshot.max_receive_skew_s).toFixed(3)} s`;
    $("transport-latency").textContent = diagnostics.transport_latency_ms == null ? "—" : `${diagnostics.transport_latency_ms} ms`;
    const drones = frame.drones || {};
    if (state.lastStream !== frame.stream_id) { state.trails.clear(); state.lastStream = frame.stream_id; }
    for (const [name, drone] of Object.entries(drones)) { if (Array.isArray(drone.position_ned_m)) { const points = state.trails.get(name) || []; points.push(drone.position_ned_m); if (points.length > 120) points.shift(); state.trails.set(name, points); } }
    const list = $("drone-list"); const entries = Object.entries(drones); list.replaceChildren();
    if (!entries.length) { list.innerHTML = '<div class="empty-state">还没有收到无人机状态</div>'; } else for (const [name, drone] of entries) {
      const stale = Number.isFinite(Number(drone.received_at_unix_ms)) && Date.now() - Number(drone.received_at_unix_ms) > 2000;
      const card = document.createElement("article"); card.className = `drone-card ${state.selectedVehicle === name ? "selected" : ""}`; card.title = "点击在地图上定位"; card.addEventListener("click", () => { state.selectedVehicle = name; if (Array.isArray(drone.position_ned_m)) $("map-coordinates").textContent = `${name} 当前位置：${formatVector(drone.position_ned_m)} NED · 数据${formatAge(drone.received_at_unix_ms)}`; renderMap(); renderTelemetry(frame, fromRuntime); });
      const collectedAt = drone.received_at_unix_ms ? new Date(drone.received_at_unix_ms).toLocaleTimeString() : (drone.state_received_monotonic_seconds == null ? "—" : `${Number(drone.state_received_monotonic_seconds).toFixed(2)} s`);
      const badgeText = stale ? "过期" : (drone.valid ? "有效" : "失效");
      const reasonLines = [
        drone.active_command_id ? `当前命令：${drone.active_command_id}` : "",
        coordinationReasonText(drone.coordination_reason),
        drone.validity_reason || "",
      ].filter(Boolean).slice(0, 2);
      card.innerHTML = `<div class="drone-card-head"><span class="drone-name">${escapeHtml(name)}</span><span class="badge ${stale || !drone.valid ? "invalid" : "valid"}">${badgeText}</span></div><div class="drone-values"><div>位置 NED<strong>${formatVector(drone.position_ned_m)}</strong></div><div>速度 NED<strong>${formatVector(drone.linear_velocity_ned_mps)} m/s</strong></div><div>仿真时间<strong>${drone.sim_timestamp_ns == null ? "—" : escapeHtml(`${drone.sim_timestamp_ns} ns`)}</strong></div><div>采集时间<strong>${escapeHtml(collectedAt)}</strong></div><div>数据时效<strong>${escapeHtml(formatAge(drone.received_at_unix_ms))}</strong></div><div>协调/避障<strong>${escapeHtml(drone.coordination_state || "未知")}</strong></div></div><div class="drone-reasons">${reasonLines.map((line) => `<p class="reason" title="${escapeHtml(line)}">${escapeHtml(line)}</p>`).join("")}</div>`;
      list.appendChild(card);
    }
    renderMap(); renderCameras(state.capabilities?.vehicle_names || Object.keys(drones));
  }

  function cameraCardMarkup(name, view, base) {
    const safeName = escapeHtml(name); const encodedName = encodeURIComponent(name);
    const viewLabel = view === "first" ? "第一视角 · 机载前向" : "第三视角 · 后上方跟随";
    return `<div class="camera-card available" data-camera-name="${safeName}" data-camera-view="${view}"><span>${viewLabel}</span><div class="camera-frame-shell"><div class="camera-placeholder" data-camera-placeholder>正在连接相机服务…</div><img hidden loading="lazy" decoding="async" alt="${safeName} ${viewLabel}" data-camera-title="${safeName} · ${viewLabel}" data-camera-frame="${base}/frame/${encodedName}/${view}" /></div><span class="camera-time" data-camera-time>等待画面</span></div>`;
  }

  function renderCameras(names = []) {
    const list = $("camera-list"); const base = state.cameraBase.replace(/\/+$/, "");
    const vehicleNames = [...new Set(names.length ? names : (state.capabilities?.vehicle_names || state.savedVehicleNames || []))];
    const available = vehicleNames.flatMap((vehicle) => (state.sceneReadOnly ? (state.sceneCameraViews || ["first"]) : ["first", "third"]).map((view) => ({ vehicle, view })));
    const availableKeys = new Set(available.map(({ vehicle, view }) => `${vehicle}:${view}`));
    let selected = (Array.isArray(state.cameraSelection.cameras) ? state.cameraSelection.cameras : [])
      .filter((item) => item && availableKeys.has(`${item.vehicle}:${item.view}`))
      .map((item) => ({ vehicle: item.vehicle, view: item.view }));
    const seen = new Set();
    selected = selected.filter((item) => {
      const key = `${item.vehicle}:${item.view}`;
      if (seen.has(key)) return false;
      seen.add(key);
      return true;
    });
    if (!selected.length && available.length) selected = [available[0]];
    state.cameraSelection.cameras = selected;
    if (![1, 5, 10, 20].includes(state.cameraFps)) state.cameraFps = 5;
    persist();
    const selectionKey = selected.map(({ vehicle, view }) => `${vehicle}:${view}`).join(",");
    const key = `${base}|${vehicleNames.join(",")}|${selectionKey}|${state.cameraFps}`;
    if (key === state.cameraNamesKey) return;
    state.cameraNamesKey = key;
    const fps = $("camera-fps"); fps.value = String(state.cameraFps);
    const selectedKeys = new Set(selectionKey.split(",").filter(Boolean));
    $("camera-options").replaceChildren();
    for (const { vehicle, view } of available) {
      const label = document.createElement("label");
      label.className = "camera-option";
      const checkbox = document.createElement("input");
      checkbox.type = "checkbox";
      checkbox.dataset.cameraVehicle = vehicle;
      checkbox.dataset.cameraView = view;
      checkbox.checked = selectedKeys.has(`${vehicle}:${view}`);
      const text = document.createElement("span");
      text.textContent = `${vehicle} · ${view === "first" ? "第一视角" : "第三视角"}`;
      label.append(checkbox, text);
      $("camera-options").appendChild(label);
    }
    if (!vehicleNames.length) { list.innerHTML = '<div class="camera-card unavailable">能力接口尚未返回无人机列表。</div>'; $("camera-service-status").textContent = "等待无人机列表"; return; }
    list.querySelectorAll("img[data-object-url]").forEach((image) => {
      URL.revokeObjectURL(image.dataset.objectUrl);
    });
    list.innerHTML = vehicleNames.map(name=>`<article class="monitor-tile" data-vehicle="${escapeHtml(name)}" tabindex="0" role="button" aria-label="切换 ${escapeHtml(name)} 主画面"><h3 data-tile-title>${escapeHtml(name)}</h3>${['first','third'].map(view=>`<div data-display-view="${view}" class="camera-card-slot">${base&&selected.some(item=>item.vehicle===name&&item.view===view)?cameraCardMarkup(name,view,base):`<div class="camera-card unavailable"><span>${!base?'未配置图像服务。请前往系统设置。':`${view==='first'?'第一':'第三'}视角未采集，请在下方勾选；不自动开启五路图像。`}</span></div>`}</div>`).join('')}</article>`).join('');
    list.style.setProperty('--monitor-rows',String(Math.max(1,vehicleNames.length-1)));
    window.dispatchEvent(new CustomEvent('uav:camera-rendered',{detail:{selected}}));
    $("camera-refresh-label").textContent = `${selected.length} 路按需采集 · ${state.cameraFps} FPS`;
    $("camera-service-status").textContent = state.cameraSelectionBusy ? "正在切换摄像头…" : `已选择 ${selected.length} 路 · ${state.cameraFps} FPS`;
    if (!base) {$('camera-service-status').textContent='未配置图像服务';return;}
    void activateCameraSelection();
    void refreshCameraStatus();
    void refreshCameraFrames();
  }

  async function refreshCameraFrames() {
    if (state.cameraRefreshBusy || state.cameraLightboxOpen || document.hidden) return;
    const now = performance.now();
    const interval = 1000 / ([1, 5, 10, 20].includes(state.cameraFps) ? state.cameraFps : 1);
    if (now - state.cameraLastAttemptAt < interval) return;
    const images = [...document.querySelectorAll("img[data-camera-frame]")];
    if (!images.length) return;
    state.cameraLastAttemptAt = now;
    const controller = new AbortController();
    state.cameraFrameAbort = controller;
    state.cameraRefreshBusy = true;
    const requestTimeout = setTimeout(() => controller.abort(), 4000);
    try {
      await Promise.all(images.map(async (image) => {
        try {
          const response = await fetch(`${image.dataset.cameraFrame}?t=${Date.now()}`, { cache: "no-store", signal: controller.signal });
          if (!response.ok) throw new Error(`HTTP ${response.status}`);
          const blob = await response.blob();
          if (state.cameraLightboxOpen || controller.signal.aborted) return;
          const nextUrl = URL.createObjectURL(blob);
          const previousUrl = image.dataset.objectUrl;
          image.src = nextUrl;
          image.hidden = false;
          const placeholder = image.closest(".camera-frame-shell")?.querySelector("[data-camera-placeholder]");
          if (placeholder) placeholder.hidden = true;
          image.dataset.objectUrl = nextUrl;
          if (previousUrl) URL.revokeObjectURL(previousUrl);
        } catch (error) {
          if (error.name === "AbortError") return;
          const placeholder = image.closest(".camera-frame-shell")?.querySelector("[data-camera-placeholder]");
          if (!image.dataset.objectUrl && placeholder) { placeholder.hidden = false; placeholder.textContent = "正在等待相机画面…"; }
        }
      }));
    } finally {
      clearTimeout(requestTimeout);
      if (state.cameraFrameAbort === controller) state.cameraFrameAbort = null;
      state.cameraRefreshBusy = false;
    }
  }

  async function refreshCameraStatusLegacy() {
    const base = state.cameraBase.replace(/\/+$/, ""); if (!base) return;
    try {
      const response = await fetch(`${base}/api/cameras`, { cache: "no-store" });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const cameras = await response.json();
      for (const [name, views] of Object.entries(cameras)) for (const view of ["first", "third"]) {
        const key = `${name}-${view}`.replace(/[&<>"']/g, "_"); const node = document.querySelector(`[data-camera-time="${key}"]`); const item = views?.[view];
        if (!node) continue;
        node.textContent = item?.captured_at_unix_ms ? `${item.status === "online" ? "画面" : "断流"}：${new Date(item.captured_at_unix_ms).toLocaleTimeString()}${item.error ? ` · ${item.error}` : ""}` : (item?.status === "offline" ? `离线 · ${item.error || "无画面"}` : "等待画面");
      }
    } catch (error) {
      document.querySelectorAll(".camera-time").forEach((node) => { node.textContent = `图像服务离线：${error.message}`; });
    }
  }

  async function refreshCameraStatus() {
    const base = state.cameraBase.replace(/\/+$/, ""); if (!base) return;
    try {
      const response = await fetch(`${base}/api/cameras`, { cache: "no-store" });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const cameras = await response.json();
      state.cameraStatus = cameras;
      state.cameraServiceOnline = true;
      const activeFps = Number(response.headers.get("X-Camera-Fps") || cameras?._meta?.fps);
      const fpsLabel = [1, 5, 10, 20].includes(activeFps) ? ` · ${activeFps} FPS` : "";
      const cards = document.querySelectorAll(".camera-card[data-camera-name]");
      cards.forEach((card) => {
        const item = cameras?.[card.dataset.cameraName]?.[card.dataset.cameraView];
        const node = card.querySelector("[data-camera-time]");
        const capturedAt = Number(item?.captured_at_unix_ms);
        const ageMs = Number.isFinite(capturedAt) ? Math.max(0, Date.now() - capturedAt) : Infinity;
        const budgetFps = Number(item?.effective_fps_limit);
        const stale = ageMs > (budgetFps > 0 ? Math.max(3000, Math.min(30000, 3000 / budgetFps)) : 3000);
        if (!node) return;
        if (item?.status === "offline") node.textContent = `断流 · ${item.error || "相机采集失败"}`;
        else if (item?.active && !item?.captured_at_unix_ms) node.textContent = "采集中 · 等待第一帧";
        else if (item?.active && stale) node.textContent = `画面过期 · ${formatAge(capturedAt)}`;
        else if (item?.active && capturedAt) node.textContent = `在线 · ${new Date(capturedAt).toLocaleTimeString()} · ${formatAge(capturedAt)}`;
        else node.textContent = "未采集 · 选择后启动";
      });
      const selected = state.cameraSelection.cameras || [];
      const activeCount = selected.filter(({ vehicle, view }) => cameras?.[vehicle]?.[view]?.active).length;
      const offlineCount = selected.filter(({ vehicle, view }) => cameras?.[vehicle]?.[view]?.status === "offline").length;
      const statusText = offlineCount ? `${offlineCount} 路断流` : `${activeCount}/${selected.length} 路采集中`;
      const limits = selected.map(({ vehicle, view }) => cameras?.[vehicle]?.[view])
        .filter((item) => item?.active && item?.throttled)
        .map((item) => Number(item.effective_fps_limit)).filter((value) => Number.isFinite(value) && value > 0);
      const budgetLabel = limits.length ? ` · 单路预算上限 ${Math.min(...limits).toFixed(1)} FPS` : "";
      $("camera-service-status").textContent = `${statusText}${fpsLabel}${budgetLabel}`;
      const needsActivation = selected.some(({ vehicle, view }) => {
        const item = cameras?.[vehicle]?.[view];
        return item?.active === false && item?.status !== 'offline';
      });
      if (needsActivation && !state.cameraSelectionBusy && Date.now() - state.cameraActivationAttemptAt >= 5000) {
        void activateCameraSelection();
      }
    } catch (error) {
      state.cameraServiceOnline = false;
      document.querySelectorAll(".camera-time").forEach((node) => { node.textContent = `图像服务离线 · ${error.message}`; });
      document.querySelectorAll("[data-camera-placeholder]").forEach((node) => { node.hidden = false; node.textContent = "暂时无法连接相机服务，请检查服务是否启动"; });
      $("camera-service-status").textContent = "图像服务离线";
    }
  }

  async function activateCameraSelection() {
    const base = state.cameraBase.replace(/\/+$/, "");
    const cameras = state.cameraSelection.cameras || [];
    if (!base || !cameras.length) return;
    state.cameraSelectionBusy = true;
    state.cameraActivationAttemptAt = Date.now();
    try {
      const response = await fetch(`${base}/api/cameras/active`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ mode: "custom", cameras, fps: state.cameraFps }),
      });
      const text = await response.text();
      let body = null; try { body = text ? JSON.parse(text) : null; } catch (_) { body = null; }
      if (!response.ok) throw new Error(body?.error || body?.message || `HTTP ${response.status}`);
      state.cameraSelectionBusy = false;
      $("camera-service-status").textContent = `已启动 ${cameras.length} 路采集 · ${state.cameraFps} FPS`;
      await refreshCameraStatus();
      await refreshCameraFrames();
    } catch (error) {
      state.cameraSelectionBusy = false;
      $("camera-service-status").textContent = `视角切换失败 · ${error.message}`;
      document.querySelectorAll(".camera-time").forEach((node) => { node.textContent = "尚未开始采集，请确认相机服务已启动"; });
      document.querySelectorAll("[data-camera-placeholder]").forEach((node) => { node.hidden = false; node.textContent = "暂时无法加载画面，请检查相机服务是否启动"; });
    }
  }

  function closeCameraLightbox() {
    const lightbox = $("camera-lightbox");
    state.cameraLightboxOpen = false;
    lightbox.hidden = true;
    const preview = $("camera-lightbox-image");
    preview.style.display = "none";
    preview.removeAttribute("src");
    $("camera-lightbox-message").textContent = "正在加载画面…";
  }

  $("camera-options").addEventListener("change", (event) => {
    const checkbox = event.target.closest("input[data-camera-vehicle]");
    if (!checkbox) return;
    const checked = [...$("camera-options").querySelectorAll("input[data-camera-vehicle]:checked")];
    if (!checked.length) {
      checkbox.checked = true;
      $("camera-service-status").textContent = "至少选择一个摄像头";
      return;
    }
    state.cameraSelection.cameras = checked.map((item) => ({ vehicle: item.dataset.cameraVehicle, view: item.dataset.cameraView }));
    state.cameraNamesKey = "";
    persist();
    renderCameras(state.capabilities?.vehicle_names || state.savedVehicleNames);
  });
  $("camera-fps").addEventListener("change", (event) => {
    state.cameraFps = [1, 5, 10, 20].includes(Number(event.target.value)) ? Number(event.target.value) : 5;
    state.cameraNamesKey = "";
    persist();
    renderCameras(state.capabilities?.vehicle_names || state.savedVehicleNames);
  });
  // Click/double-click enlargement is owned by console-shell and stays in the live monitor frame.
  $("camera-lightbox-close").addEventListener("click", closeCameraLightbox);
  $("camera-lightbox").addEventListener("click", (event) => { if (event.target === $("camera-lightbox")) closeCameraLightbox(); });
  document.addEventListener("keydown", (event) => { if (event.key === "Escape" && !$("camera-lightbox").hidden) closeCameraLightbox(); });

  async function loadBackend() {
    if (state.backendLoading) return;
    state.backendLoading = true;
    invalidateApiRequests();
    const epoch=state.connectionEpoch;
    state.eventAbort?.abort();
    try {
      state.telemetryDisconnected = false;
      state.apiBase = normalizeBase($("api-base").value); state.token = $("operator-token").value.trim(); state.cameraBase = $("camera-base").value.trim(); persist();
      const [caps, map] = await Promise.all([api("/capabilities"), api("/maps/current")]);
      if(epoch!==state.connectionEpoch)return;
      state.capabilities = caps; state.map = map; state.savedVehicleNames = [...(caps.vehicle_names || [])]; persist();
      state.backendOffline=false;
      if (caps.supports?.spawn_edit) {
        state.spawnCurrent = await api('/spawn-configurations/current');
        state.spawnItem = state.spawnCurrent.active;
        if (state.spawnCurrent.pending_spawn_configuration_id) {
          state.spawnItem=await api(`/spawn-configurations/${encodeURIComponent(state.spawnCurrent.pending_spawn_configuration_id)}`);
        }
        if (!state.spawnItem && state.spawnConfigurationId) {
          try { state.spawnItem = await api(`/spawn-configurations/${encodeURIComponent(state.spawnConfigurationId)}`); }
          catch (error) { if (error.status !== 404) throw error; }
        }
        resetSpawnDraft();
      }
      renderCapabilities(); renderMap(); renderCameras();
      setPill("operator-connection", true, "任务 API 已连接"); message("能力和真实地图已读取。", "success");
      if (!state.mission) $('mission-state').textContent='待创建任务';
      if (state.savedMissionId) {
        try {
          await loadMission(state.savedMissionId);
          startMissionPolling();
          await recoverPendingOperation(state.savedMissionId);
        } catch (error) {
          if (error.code !== 'mission_not_found') throw error;
          state.savedMissionId = null; state.mission = null; persist();
        }
      }
      if(epoch!==state.connectionEpoch)return;
      startEventLoop();
      if (state.spawnCurrent?.pending_spawn_configuration_id && !state.spawnWatch) {
        const pendingId=state.spawnCurrent.pending_spawn_configuration_id;
        void pollSpawnOperation(null,pendingId).catch(error=>{$('spawn-message').dataset.default='false';$('spawn-message').textContent=`${error.code||'状态查询失败'}：${error.message}`;});
      }
      if (!state.telemetrySocket || state.telemetrySocket.readyState > 1) connectTelemetry();
    } catch (error) {
      if(epoch!==state.connectionEpoch)return;
      state.capabilities=null;updateMissionEditingState();['start-mission','apply-formation'].forEach(id=>setButton(id,false));
      window.dispatchEvent(new CustomEvent('uav:capabilities',{detail:null}));
      setPill("operator-connection", false, "任务 API 连接失败"); message(`${error.code || "连接失败"}：${error.message}`, "error");
    } finally {
      state.backendLoading = false;
    }
  }

  function disconnectOperator() {
    invalidateApiRequests();
    if (state.eventAbort) {
      state.eventAbort.abort();
      state.eventAbort = null;
    }
    if (state.missionTimer) {
      clearInterval(state.missionTimer);
      state.missionTimer = null;
    }
    if (state.operationTimer) {
      clearTimeout(state.operationTimer);
      state.operationTimer = null;
    }
    state.telemetryDisconnected = true;
    state.spawnWatch = null;
    if (state.telemetrySocket) {
      state.telemetrySocket.close();
      state.telemetrySocket = null;
    }
    state.capabilities = null;
    state.map = null;
    state.spawnCurrent = null; state.spawnDraft = null; state.spawnItem = null;
    $("spawn-panel").hidden = true;
    state.mission = null;
    state.selectedGoal = null;
    state.formMissionId = "";
    state.validation = null;
    state.operation = null;
    state.telemetryFrame = null;
    state.runtimeFrame = null;
    setPill("operator-connection", false, "任务 API 未连接");
    setPill("telemetry-connection", false, "遥测未连接");
    $("mission-state").textContent = "未连接";
    $("fleet-summary").textContent = "—";
    $("mission-id").textContent = "—";
    $("mission-revision").textContent = "—";
    ['requested-formation','applied-formation','effective-formation','formation-settled'].forEach(id=>{$(id).textContent='未知 · 已断开';});
    $('formation-channel').textContent='B 配置通道未知 · 已断开';
    $('formation-status-reason').textContent='重新连接后读取真实任务状态。';
    $("data-status").textContent = "等待数据";
    $("drone-list").innerHTML = '<div class="empty-state">已断开，重新连接后读取无人机状态</div>';
    $("camera-list").innerHTML = '<div class="camera-card unavailable">已断开任务连接；相机服务仍可独立运行。</div>';
    $("recovery-check").hidden = true;
    $("recovery-land").hidden = true;
    setButton("recovery-land", false);
    $("vehicle-cleanup").textContent = "尚无各机清理结果。";
    setButton("recovery-check", false);
    updateMissionEditingState();
    ['start-mission','stop-mission','apply-formation'].forEach(id=>setButton(id,false));
    renderMap();
    window.dispatchEvent(new CustomEvent('uav:disconnected'));
    message("已断开网页与任务 API、遥测的连接。令牌仍保留在浏览器中，重新连接时无需再次输入。", "success");
  }

  async function loadMission(missionId) {
    if (!missionId) return;
    try {
      const result=await api(`/missions/${encodeURIComponent(missionId)}`);
      // An old polling request may finish after a new mission has been created.
      if(state.telemetryDisconnected || state.savedMissionId!==missionId)return;
      if(state.mission?.mission_id===missionId && Number(result.revision)<Number(state.mission.revision))return;
      renderMission(result);
    } catch (error) {
      if(state.savedMissionId!==missionId)return;
      if (error.status === 404) { state.savedMissionId = ""; setStoredValue("uav.operator.missionId", ""); } else message(`查询任务失败：${error.message}`, "error");
    }
  }

  async function recoverPendingOperation(missionId) {
    const requestIds = ["stop", "start", "formation"]
      .map((kind) => state.requestIds[`${kind}-${missionId}`])
      .filter(Boolean).concat(Object.entries(state.requestIds)
        .filter(([key]) => key.startsWith(`recovery-land-${missionId}-`)).map(([,value]) => value).reverse());
    for (const requestId of requestIds) {
      try {
        const operation = await api(`/operations/${encodeURIComponent(requestId)}`);
        renderOperation(operation);
        if (!TERMINAL_OPERATION_STATES.has(operation.state)) {
          requestMessage("已恢复未完成操作的状态查询，没有重新发送飞行指令。", "success");
          void pollOperation(requestId);
          return;
        }
      } catch (error) {
        if (error.status !== 404) requestMessage(`恢复操作状态失败：${error.message}`, "error");
      }
    }
  }

  function startMissionPolling() {
    if (state.missionTimer) clearInterval(state.missionTimer);
    state.missionTimer = setInterval(async () => {
      if(state.missionPollBusy||!state.mission?.mission_id||state.backendOffline)return;
      state.missionPollBusy=true;
      try{await loadMission(state.mission.mission_id);}finally{state.missionPollBusy=false;}
    }, 1000);
  }

  async function pollOperation(requestId) {
    if (state.operationTimer) clearTimeout(state.operationTimer);
    const watch={requestId,epoch:state.connectionEpoch};state.operationWatch=watch;
    const current=()=>state.operationWatch===watch&&state.connectionEpoch===watch.epoch&&!state.telemetryDisconnected&&!state.backendOffline;
    const poll = async () => {
      if(!current())return;
      try {
        const operation = await api(`/operations/${encodeURIComponent(requestId)}`);
        if(!current())return;
        renderOperation(operation);
        if (TERMINAL_OPERATION_STATES.has(operation.state)) {
          state.operationTimer=null;state.operationWatch=null;
          if(state.mission?.mission_id)await loadMission(state.mission.mission_id);
          return;
        }
      } catch (error) { if(current())requestMessage(`查询操作结果失败：${error.message}`, "error"); }
      if(current())state.operationTimer=setTimeout(poll,1000);
    };
    await poll();
  }

  async function validateMission() {
    if (state.preflightBusy) return;
    state.preflightBusy=true;updateMissionEditingState();renderSpawn();
    let failure = null;
    try {
      const body = missionBody("validate"); const result = await api("/missions/validate", { method: "POST", body }); renderPreflight(result);
    } catch (error) { failure=error;renderPreflightError(error); }
    finally {state.preflightBusy=false;updateMissionEditingState();renderSpawn();message(failure?`${failure.code||'预检失败'}：${failure.message}`:'后端预检通过，可以创建任务。',failure?'error':'success');}
  }

  async function createMission() {
    if(state.preflightBusy)return;
    state.preflightBusy=true;updateMissionEditingState();renderSpawn();
    try {
      const body = missionBody("create"); const result = await api("/missions", { method: "POST", body }); renderMission(result.mission); requestMessage("请求已接受，任务仍处于后端回报的状态。", "success"); message("任务已创建，尚未启动飞行。", "success"); startMissionPolling();
    } catch (error) {
      if(error.code==='spawn_geometry_changed'){
        try{await refreshSpawn(true);state.spawnItem=state.spawnCurrent?.active||state.spawnItem;renderSpawn();}catch(_){/* Keep the original rejection visible if the follow-up read fails. */}
        message('场景几何与上次验证记录不一致，创建任务已被阻止。请在出生点区域点击“复核现有仿真”；复核通过后重新预检、创建任务。','error');
      }else message(`${error.code || "创建失败"}：${error.message}`, "error");
    }finally{state.preflightBusy=false;updateMissionEditingState();renderSpawn();}
  }

  async function startMission() {
    if (!state.mission) return;
    try {
      const requestId = newRequestId(`start-${state.mission.mission_id}`); const reply = await api(`/missions/${encodeURIComponent(state.mission.mission_id)}/start`, { method: "POST", body: { request_id: requestId, expected_revision: state.mission.revision } });
      renderOperation({ request_id: requestId, mission_id: state.mission.mission_id, kind: "start", state: "ACCEPTED" }); requestMessage("请求已接受，等待后端回报启动中、起飞中和飞行中状态。", "success"); await pollOperation(requestId);
    } catch (error) { requestMessage(`${error.code || "启动请求失败"}：${error.message}`, "error"); }
  }

  async function stopMission() {
    if (!state.mission) return;
    try {
      const requestId = newRequestId(`stop-${state.mission.mission_id}`); await api(`/missions/${encodeURIComponent(state.mission.mission_id)}/stop`, { method: "POST", body: { request_id: requestId } });
      renderOperation({ request_id: requestId, mission_id: state.mission.mission_id, kind: "stop", state: "ACCEPTED" }); requestMessage("请求已接受，等待后端确认降落、解锁和控制释放。", "success"); await pollOperation(requestId);
    } catch (error) { requestMessage(`${error.code || "停止请求失败"}：${error.message}`, "error"); }
  }

  async function verifyRecovery() {
    try {
      const requestId = newRequestId(`recovery-${state.mission?.mission_id || "all"}`);
      requestMessage("正在检查无人机是否已落地、解锁并释放控制权，请等待后端回报。", "success");
      const result = await api("/recovery/check", { method: "POST", body: { request_id: requestId } });
      const text = `已解除 ${result.cleared_mission_ids?.length || 0} 个旧任务的启动锁。`;
      setRecoveryNotice("success", "recovery_check_passed", text, "后端已完成只读检查，未发送飞行指令。");
      requestMessage(`安全恢复检查通过，${text}`, "success");
      if (state.savedMissionId) await loadMission(state.savedMissionId);
    } catch (error) {
      const code = error.code || "recovery_check_failed";
      const detail = code === 'spawn_not_applied'
        ? '尚无已应用的出生点配置，未执行物理恢复检查。请先到任务规划完成出生点配置流程；仅查看界面无需运行恢复检查。'
        : ['invalid_request','invalid_fields'].includes(code)
          ? '后端未能处理本次请求，不能据此判断无人机是否已落地或释放控制权。请保留错误码并检查接口与服务版本。'
          : ['simulator_unavailable','simulation_paused','runtime_fleet_mismatch','runtime_settings_mismatch'].includes(code)
            ? '仿真连接或运行配置未满足检查条件。请先检查仿真服务、地图与机群配置；本次未确认落地或控制权释放。'
            : '请先在 Unreal/AirSim 中确认所有无人机已落地、速度接近 0 且 API 控制已释放；前端不会绕过此安全条件。';
      setRecoveryNotice("error", code, error.message, detail);
      requestMessage(`${code}：${error.message}`, "error");
    }
  }

  async function recoveryLand() {
    if (!state.mission) return;
    const mission = state.mission;
    try {
      const requestId = newRequestId(`recovery-land-${mission.mission_id}-${mission.revision}`);
      const reply = await api(`/missions/${encodeURIComponent(mission.mission_id)}/recovery-land`, {
        method: "POST", body: { request_id: requestId, expected_revision: mission.revision },
      });
      requestMessage("恢复请求已接受。后端将检查原控制进程与独占锁，再确认降落、解锁和控制权释放。", "success");
      renderOperation({ request_id: requestId, mission_id: mission.mission_id, kind: "recovery_land", state: "RUNNING" });
      await loadMission(mission.mission_id);
      await pollOperation(reply.request_id);
    } catch (error) {
      setRecoveryNotice("error", error.code || "recovery_land_failed", error.message,
        "未确认落地或控制权释放时，人工处理标记会保留；后端不会抢占仍在运行的控制器。");
      requestMessage(`${error.code || "恢复降落失败"}：${error.message}`, "error");
    }
  }

  async function applyFormation() {
    if (!state.mission || state.formationBusy) return;
    if(state.mission.state==='RUNNING'&&!runtimeFormationEditable()){requestMessage('当前不可变队：请检查 B 通道、待处理请求及任务状态。','error');return;}
    state.formationBusy=true;updateMissionEditingState();setButton('apply-formation',false);
    try {
      if(state.capabilities?.supports?.spawn_edit && (!state.capabilities.spawn_verified || spawnDraftChanged()
        || state.mission.config?.spawn_configuration_id!==state.capabilities.spawn_configuration_id
        || state.mission.config?.spawn_revision!==state.capabilities.spawn_revision)) {
        throw new Error('当前任务绑定的出生点版本已过期，请重新预检并创建任务后再提交队形。');
      }
      const form = formValues(); const revision = state.mission.revision; const requestId = formationRequestId(state.mission.mission_id, form, revision); const reply = await api(`/missions/${encodeURIComponent(state.mission.mission_id)}/formation`, { method: "PUT", body: { request_id: requestId, expected_revision: revision, formation: { shape: form.shape, spacing_m: form.spacing } } });
      if (reply.operation) renderOperation(reply.operation); requestMessage("请求已接受，等待 B 回报；配置采用与物理收敛分别确认。", "success"); if (reply.terminal_slots_preview) { state.validation = { ...(state.validation || {}), terminal_slots_preview: reply.terminal_slots_preview, config: { ...(state.validation?.config || state.mission.config), formation: form } }; renderMap(); }
      await loadMission(state.mission.mission_id); if (reply.operation?.request_id) await pollOperation(reply.operation.request_id);
    } catch (error) { requestMessage(`${error.code || "队形请求失败"}：${error.message}`, "error"); }
    finally {state.formationBusy=false;if(state.mission&&!state.telemetryDisconnected)renderMission(state.mission);else updateMissionEditingState();}
  }

  async function startEventLoop() {
    if (state.eventAbort) state.eventAbort.abort();
    const controller = new AbortController(); state.eventAbort = controller;
    while (!controller.signal.aborted) {
      try {
        const response = await fetch(`${state.apiBase}/events?after=${state.eventSequence}`, { headers: { Authorization: `Bearer ${state.token}` }, signal: controller.signal });
        if (!response.ok) throw apiError(response.status, await response.json().catch(() => null));
        const reader = response.body.getReader(); const decoder = new TextDecoder(); let buffer = "";
        while (!controller.signal.aborted) {
          const part = await reader.read(); if(controller.signal.aborted)break;if (part.done) break; buffer += decoder.decode(part.value, { stream: true });
          const blocks = buffer.split("\n\n"); buffer = blocks.pop() || "";
          for (const block of blocks) {
            if(controller.signal.aborted)break;
            const line=block.split("\n").find(item=>item.startsWith("data: "));
            if(!line)continue;
            const payload=JSON.parse(line.slice(6));
            state.eventSequence=payload.sequence||state.eventSequence;persist();
            if(payload.reset_required)await loadMission(state.savedMissionId);
            if(controller.signal.aborted)break;
            for(const event of payload.events||[]){
              if(event.mission?.mission_id!==state.savedMissionId)continue;
              if(Number(event.mission.revision)<Number(state.mission?.revision))continue;
              renderMission(event.mission);
            }
          }
        }
        // A proxy may close a successful stream immediately. Bound reconnects on EOF too.
        if (!controller.signal.aborted) await new Promise((resolve) => setTimeout(resolve, 1000));
      } catch (error) { if (!controller.signal.aborted) await new Promise((resolve) => setTimeout(resolve, 1000)); }
    }
  }

  function connectTelemetry() {
    if(state.telemetryDisconnected)return;
    if (state.telemetrySocket) state.telemetrySocket.close();
    const protocol = location.protocol === "https:" ? "wss" : "ws";
    const socket = new WebSocket(`${protocol}://${location.host}/ws/telemetry`); state.telemetrySocket = socket;
    const current=()=>state.telemetrySocket===socket&&!state.telemetryDisconnected;
    socket.onopen = () => {if(current())setPill("telemetry-connection", true, "遥测已连接");};
    socket.onmessage = (event) => { if(!current())return;try { const frame = JSON.parse(event.data); if (frame.source?.includes("demo")) $("demo-badge").classList.remove("hidden"); renderTelemetry(frame); } catch (_) { setPill("telemetry-connection", false, "收到无效遥测"); } };
    socket.onclose = () => { if(!current())return;setPill("telemetry-connection", false, "遥测重连中");setTimeout(()=>{if(current())connectTelemetry();},1000); };
    socket.onerror = () => socket.close();
  }

  function resetFormRequests() { state.validation = null; state.validationSignature = ""; resetRequest("validate"); resetRequest("create"); $("preflight-status").textContent = "尚未预检"; $("preflight-result").className = "preflight-result empty-state"; $("preflight-result").textContent = "预检结果会显示实测起点、名义终点槽位和后端警告。"; updateMissionEditingState(); renderMap(); }

  $("connect-operator").addEventListener("click", loadBackend);
  $("disconnect-operator").addEventListener("click", disconnectOperator);
  $("operator-token").addEventListener("input", () => {
    state.token = $("operator-token").value.trim();
    persist();
  });
  $("spawn-reset").addEventListener('click', resetSpawnDraft);
  $("spawn-validate").addEventListener('click', () => { void runSpawnAction('validate'); });
  $("spawn-apply").addEventListener('click', () => { void runSpawnAction('apply'); });
  $("spawn-verify").addEventListener('click', () => { void runSpawnAction('verify'); });
  $('prepare-next-mission').addEventListener('click',()=>{void runSpawnAction('next');});
  $("spawn-fields").addEventListener('change', (event) => {
    const input = event.target.closest('input[data-spawn-name]');
    if (!input || !spawnEditable() || spawnLocked()) return;
    const point = state.spawnDraft[input.dataset.spawnName]?.position_ned_m;
    if (!point) return;
    point[Number(input.dataset.spawnAxis)] = input.value.trim() === '' ? NaN : Number(input.value);
    resetRequest('spawn-validate'); resetRequest('spawn-create');
    resetFormRequests(); updateSpawnControls();
  });
  function mapPointFromEvent(event) {
    const rect = $("map").getBoundingClientRect();
    const [loX, hiX, loY, hiY] = state.map.bounds_xy_m;
    const aspect = rect.width / rect.height;
    const width = Math.max(hiX - loX, (hiY - loY) * aspect) / state.mapZoom;
    const height = width / aspect;
    return [(loX + hiX - width) / 2 + (event.clientX - rect.left) / rect.width * width,
      (loY + hiY + height) / 2 - (event.clientY - rect.top) / rect.height * height];
  }
  $("map").addEventListener('pointerdown', (event) => {
    if (state.currentPage !== 'planning') return;
    const marker = event.target.closest('.spawn-draft');
    if (!marker || !spawnEditable() || spawnLocked()) return;
    state.spawnDragging = marker.dataset.spawnMarker;
    event.preventDefault(); event.stopPropagation();
  });
  document.addEventListener('pointermove', (event) => {
    if (!state.spawnDragging || !spawnEditable()) return;
    const [x, y] = mapPointFromEvent(event);
    const margin = Number(state.map.spawn_rules.takeoff_clearance_m);
    const regions = state.map.spawn_rules.regions.map(({ bounds_xy_m: b }) => [
      Math.max(b[0] + margin, Math.min(b[1] - margin, x)),
      Math.max(b[2] + margin, Math.min(b[3] - margin, y))]);
    const nearest = regions.sort((a, b) => Math.hypot(a[0] - x, a[1] - y) - Math.hypot(b[0] - x, b[1] - y))[0];
    state.spawnDraft[state.spawnDragging].position_ned_m.splice(0, 2, ...nearest.map((v) => Number(v.toFixed(2))));
    renderMap();
    $("map-coordinates").textContent = `${state.spawnDragging} 候选起点：${nearest[0].toFixed(2)}, ${nearest[1].toFixed(2)} NED`;
  });
  document.addEventListener('pointerup', () => {
    if (!state.spawnDragging) return;
    state.spawnDragging = null; state.suppressMapClickUntil = Date.now() + 250;
    resetRequest('spawn-validate'); resetRequest('spawn-create');
    resetFormRequests(); renderSpawn();
  });
  ["goal-x", "goal-y", "goal-z", "formation-shape", "formation-spacing"].forEach((id) => $(id).addEventListener("input", () => {
    if (["goal-x", "goal-y", "goal-z"].includes(id)) state.selectedGoal = null;
    resetFormRequests();
    if(state.mission)renderMission(state.mission);
  }));
  $("validate-mission").addEventListener("click", validateMission); $("create-mission").addEventListener("click", createMission); $("start-mission").addEventListener("click", startMission); $("stop-mission").addEventListener("click", stopMission); $("recovery-check").addEventListener("click", verifyRecovery); $("recovery-land").addEventListener("click", recoveryLand); $("apply-formation").addEventListener("click", applyFormation);
  $("camera-base").addEventListener("change", () => { state.cameraBase = $("camera-base").value.trim(); state.cameraNamesKey = ""; persist(); renderCameras(Object.keys(state.telemetryFrame?.drones || {})); });
  $("clear-trails").addEventListener("click", () => { state.trails.clear(); renderMap(); });
  $("zoom-in").addEventListener("click", () => { state.mapZoom = Math.min(8, state.mapZoom * 1.25); renderMap(); }); $("zoom-out").addEventListener("click", () => { state.mapZoom = Math.max(0.25, state.mapZoom / 1.25); renderMap(); }); $("zoom-reset").addEventListener("click", () => { state.mapZoom = 1; renderMap(); });
  $("map").addEventListener("click", (event) => {
    if (state.currentPage !== 'planning') return;
    // Vehicle markers are interactive for map定位.  The goal marker is
    // pointer-transparent so clicking it still selects a new endpoint.
    if (event.target.closest(".drone-marker, .spawn-draft") || state.preflightBusy || state.spawnBusy || Date.now() < state.suppressMapClickUntil || ACTIVE_MISSION_STATES.has(state.mission?.state)) return;
    if (!state.map) return;
    if (state.capabilities?.supports?.goal_edit === false) {
      $("map-coordinates").textContent = "城市单机终点固定为场景中的 MissionEnd";
      return;
    }
    const rect = $("map").getBoundingClientRect(); const [dataMinX, dataMaxX, dataMinY, dataMaxY] = state.map.bounds_xy_m; const centerX = (dataMinX + dataMaxX) / 2; const centerY = (dataMinY + dataMaxY) / 2; const aspect = rect.width / rect.height; const viewWidth = Math.max(dataMaxX - dataMinX, (dataMaxY - dataMinY) * aspect) / state.mapZoom; const viewHeight = viewWidth / aspect; const minX = centerX - viewWidth / 2; const maxY = centerY + viewHeight / 2; const x = minX + ((event.clientX - rect.left) / rect.width) * viewWidth; const y = maxY - ((event.clientY - rect.top) / rect.height) * viewHeight; if (x < dataMinX || x > dataMaxX || y < dataMinY || y > dataMaxY) { $("map-coordinates").textContent = "选点超出地图数据覆盖范围"; return; } const z = Number($("goal-z").value); state.selectedGoal = [x, y, Number.isFinite(z) ? z : Number(state.capabilities?.cruise_z_ned_m ?? -2)]; $("goal-x").value = x.toFixed(2); $("goal-y").value = y.toFixed(2); $("map-coordinates").textContent = `已选择领航机终点：${x.toFixed(2)}, ${y.toFixed(2)} NED`; resetFormRequests();
  });
  window.addEventListener("online", () => { if (state.savedMissionId) loadMission(state.savedMissionId); });
  window.addEventListener('uav:page',event=>{state.currentPage=event.detail.page;renderMap();});
  window.addEventListener('resize',()=>{if (state.currentPage==='planning'||state.currentPage==='formation')renderMap();});
  document.addEventListener("visibilitychange", () => { if (!document.hidden && state.savedMissionId) loadMission(state.savedMissionId); });

  startMissionPolling();
  setInterval(checkBackendHealth,3000);
  connectTelemetry();
  renderRecoveryNotice();
  updateMissionEditingState();
  renderCameras(state.savedVehicleNames);
  // Reconnect only for read-only capability, map, mission, and camera state.
  // No flight operation is sent during page restoration.
  if (state.token) setTimeout(() => { void loadBackend(); }, 250);
  // Frames run at about 5 FPS; the status endpoint stays at 1 Hz to keep
  // camera metadata and error polling from competing with image requests.
  setInterval(refreshCameraFrames, 50);
  setInterval(refreshCameraStatus, 1000);
  void (async () => {
    try {
      const response = await fetch('/scene/status', { cache: 'no-store' });
      if (!response.ok) return;
      const scene = await response.json();
      if (scene.mode !== 'city_readonly') return;
      state.sceneReadOnly = true;
      state.sceneCameraViews = (scene.camera_views || ['first']).filter((view) => ['first','third'].includes(view));
      state.cameraBase = window.location.origin;
      state.cameraFps = 1;
      const savedViews = (state.cameraSelection.cameras || []).filter((item) => item.vehicle === 'Drone1' && state.sceneCameraViews.includes(item.view));
      state.cameraSelection = { cameras: savedViews.length ? savedViews : [{ vehicle: 'Drone1', view: 'first' }] };
      state.savedVehicleNames = ['Drone1'];
      state.cameraNamesKey = '';
      $('camera-base').value = state.cameraBase;
      $('operator-token').placeholder = '读取 runs/city_operator/operator.token';
      const notice = document.createElement('p');
      notice.textContent = '城市单机：连接任务 API 后可预检、启动和停止避障任务，查看降落与控制权释放结果。令牌位于 runs/city_operator/operator.token；终点固定为 MissionEnd。视角按共享配置开放，每路 1 FPS、总预算最多 2 FPS。';
      notice.setAttribute('role', 'status');
      document.querySelector('main')?.prepend(notice);
      $('camera-fps').disabled = true;
      renderCameras(['Drone1']);
    } catch (_) { /* The standard multi-UAV dashboard has no city endpoint. */ }
  })();
})();

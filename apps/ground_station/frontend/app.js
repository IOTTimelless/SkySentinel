const app = document.getElementById("app");
const S = {
  page: "flight", lang: "zh", online: false, data: {}, targets: [],
  selected: new Set(), waypoints: [], plan: null, activeRoute: null, view: "2D", busy: false, notice: "", recording: false, health: null,
};
const T = (zh, en) => S.lang === "zh" ? zh : en;
const byId = id => document.getElementById(id);
const fields = ["x", "y", "z", "yaw"];
const workspace = [
  ["flight", "飞行台", "Flight deck"], ["plan", "任务规划", "Mission planner"],
  ["archive", "巡检档案", "Inspection archive"],
];
const fmt = value => Number.isFinite(value) ? value.toFixed(2) : "N/A";
const xyz = value => value ? fields.slice(0, 3).map(k => fmt(value[k])).join(", ") : "N/A";

function card(title, body) {
  return `<section class="card"><div class="card-head"><h2>${title}</h2></div><div class="card-body">${body}</div></section>`;
}
function controls(kind, commands) {
  return `<div class="actions">${commands.map(([cmd, zh, en]) =>
    `<button data-${kind}="${cmd}">${T(zh, en)}</button>`).join("")}</div>`;
}
function mapCard(pick = false) {
  return card(T("实时地图", "Live map"), `<div class="actions">
    <button id="view">2D / 3D</button><span id="map-label" class="mono"></span></div>
    <div class="map-viewport ${pick ? 'pick' : ''}">
      <canvas id="waypoint-map" aria-label="${T('世界坐标点云地图', 'World frame point cloud')}"></canvas>
    </div><p class="caption">${T('橙：点云 · 红：占据切片 · 青：规划 · 绿：运动反馈', 'Amber: cloud · Red: occupied slice · Cyan: plan · Green: feedback')}</p>`);
}
function flight() {
  return `<div class="flight-control">${controls("command", [
    ["TAKEOFF", "起飞", "Takeoff"], ["HOVER", "悬停", "Hover"], ["PAUSE", "暂停", "Pause"],
    ["RESUME", "恢复", "Resume"], ["CANCEL_PATH", "取消航线", "Cancel route"], ["LAND", "降落", "Land"],
  ])}</div><div class="flight-grid"><div class="stack">${mapCard()}</div><div class="stack">
    ${card(T("实时状态", "Live status"), '<div id="motion" class="mono"></div>')}
    ${card(T("载荷 · RGB", "Payload · RGB"), '<canvas id="rgb-frame" class="camera-frame" hidden></canvas><div id="camera-empty" class="empty">RGB · N/A</div><div class="actions"><button id="capture-frame">拍照归档 / Capture</button><button id="record-start">开始录像 / Record</button><button id="record-stop" disabled>停止录像 / Stop</button></div><p id="payload-result" class="caption"></p>')}
    <details class="card"><summary class="card-body">${T('系统诊断', 'Diagnostics')}</summary><div id="health-reasons" class="card-body"></div><div id="health-modules" class="card-body mono"></div><div id="sources" class="card-body"></div></details>
    </div></div>`;
}
function planner() {
  return `<div class="plan-grid">${mapCard(true)}<div class="stack">${card(T("航点", "Waypoints"), `
    <p class="caption">${T("在二维地图点选目标，或手动添加。XYZ 单位为米，yaw 单位为弧度。", "Pick on the 2D map or add a target manually. XYZ in meters, yaw in radians.")}</p>
    <div id="waypoint-list"></div>
    <div class="actions"><button id="add-waypoint">${T('添加航点', 'Add waypoint')}</button>
    <button id="plan-path" class="primary">${T('规划预览', 'Preview route')}</button>
    <button id="plan-return">${T('预览返航', 'Preview return')}</button>
    <button id="execute-path">${T('确认执行', 'Confirm execution')}</button></div>
    <p id="plan-result" class="caption"></p>`)}
    ${card(T("自主探索", "Autonomous exploration"),
      controls("explore", [["START", "启动探索", "Start exploration"], ["CANCEL", "取消探索", "Cancel exploration"]]) +
      '<pre id="exploration"></pre>')}</div></div>`;
}
function archive() {
  return `<div class="archive-grid">${card(T("巡检设备", "Inspection targets"), '<div id="targets"></div><p id="archive-capture-result" class="caption"></p>')}
    ${card(T("任务状态", "Mission status"), '<pre id="mission"></pre>' + controls("mission", [
      ["START", "启动多设备任务", "Start mission"], ["PAUSE", "暂停", "Pause"],
      ["RESUME", "恢复", "Resume"], ["CANCEL", "取消", "Cancel"],
    ]))}${card(T("历史档案", "Archive"), '<div id="archive-list">N/A</div>')}</div>`;
}

function render() {
  app.innerHTML = `<header class="header"><div class="brand"><span class="brand-icon">◇</span>
    <div><strong>SkySentinel</strong><small>GROUND CONTROL</small></div></div><nav class="nav">${workspace.map(
      ([id, zh, en]) => `<button data-page="${id}" class="${S.page === id ? 'current' : ''}">${T(zh, en)}</button>`,
    ).join("")}</nav><div class="header-right"><span id="connection" class="pill"></span>
    <button id="lang">${T('EN', '中')}</button></div></header>
    <main class="wrap"><div class="heading"><h1>${T(...workspace.find(([id]) => id === S.page).slice(1))}</h1>
    <output id="notice" class="caption" aria-live="polite"></output></div>
    ${S.page === 'flight' ? flight() : S.page === 'plan' ? planner() : archive()}</main>`;
  app.querySelectorAll("[data-page]").forEach(button => button.onclick = () => {
    S.page = button.dataset.page;
    render();
  });
  byId("lang").onclick = () => { S.lang = T("en", "zh"); render(); };
  const view = byId("view");
  if (view) view.onclick = () => { S.view = S.view === "2D" ? "3D" : "2D"; update(); };
  if (S.page === "plan") {
    drawWaypoints();
    byId("add-waypoint").onclick = () => addWaypoint(S.data.motion?.world_pose);
    byId("waypoint-map").onclick = event => {
      if (S.view !== "2D") return;
      const rect = event.currentTarget.getBoundingClientRect();
      const [x, y] = planBounds().unproject(event.clientX - rect.left, event.clientY - rect.top);
      addWaypoint({x: Number(x.toFixed(2)), y: Number(y.toFixed(2)), z: S.data.motion?.world_pose?.z ?? 1.33});
    };
    const preview = payload => submit("/api/plan/path", payload, result => {
      S.plan = result.feasible ? result : null;
      byId("plan-result").textContent = result.feasible
        ? `${result.waypoints.length} pts · ${fmt(result.length_m)} m · Δ ${fmt(result.min_clearance_m)} m · ${result.map_version}`
        : `WP ${result.failed_waypoint ?? "–"} · ${result.error || result.message}`;
    });
    byId("plan-path").onclick = () => preview({waypoints: S.waypoints});
    byId("plan-return").onclick = () => preview({return_home: true});
    byId("execute-path").onclick = () => {
      if (S.plan) {
        const plan = S.plan;
        submit("/api/control/path", {plan_id: plan.plan_id}, result => {
          if (result.accepted) S.activeRoute = {...plan, start: S.data.motion?.world_pose, revision: result.active_revision};
          S.plan = null;
        });
      }
    };
  }
  if (S.page === "archive") drawTargets();
  if (byId("capture-frame")) byId("capture-frame").onclick = () => submit("/api/payload/capture", {device_id: "UNASSIGNED", inspect: true}, result => {
    const box = byId("payload-result");
    if (box) box.textContent = result.inspection ? `${result.asset?.asset_id || "capture"} · ${result.inspection.result?.diagnostic_status || result.inspection.message}` : result.error || "capture failed";
  });
  if (byId("record-start")) byId("record-start").onclick = () => submit("/api/payload/record/start", {}, result => {
    if (result.recording) { S.recording = true; update(); }
  });
  if (byId("record-stop")) byId("record-stop").onclick = () => submit("/api/payload/record/stop", {}, result => {
    if (!result.recording) { S.recording = false; update(); }
  });
  if (S.page === "archive") loadArchive();
  for (const kind of ["command", "explore", "mission"]) {
    app.querySelectorAll(`[data-${kind}]`).forEach(button => button.onclick = () => {
      const endpoint = {command: "command", explore: "exploration", mission: "mission"}[kind];
      submit("/api/control/" + endpoint, {
        command: button.dataset[kind], request_id: crypto.randomUUID(),
        ...(kind === "mission" ? {target_ids: [...S.selected]} : {}),
      });
    });
  }
  update();
}

async function loadArchive() {
  const box = byId("archive-list");
  if (!box) return;
  try {
    const response = await fetch("/api/archive/missions", {signal: AbortSignal.timeout(1500)});
    const data = await response.json();
    box.innerHTML = (data.missions || []).map(m => `<div class="target-row"><button data-open-mission="${m.mission_id}">${m.mission_id}</button> · ${m.status} · ${m.started_utc}</div>`).join("") || "N/A";
    box.querySelectorAll("[data-open-mission]").forEach(button => button.onclick = () => loadMission(button.dataset.openMission));
  } catch { box.textContent = "N/A"; }
}

async function loadMission(missionId) {
  const box = byId("archive-list");
  try {
    const response = await fetch(`/api/archive/mission/${encodeURIComponent(missionId)}`, {signal: AbortSignal.timeout(2000)});
    const mission = await response.json();
    box.innerHTML = `<button id="archive-back">← ${T('返回任务列表', 'Back to missions')}</button><h3>${mission.mission_id} · ${mission.status}</h3>`;
    const report = document.createElement('div'); report.className = 'target-row';
    const reportButton = document.createElement('button'); reportButton.textContent = T('生成巡检报告', 'Generate report');
    reportButton.onclick = () => submit('/api/archive/report', {mission_id: mission.mission_id}, result => {
      if (result.html_url && result.json_url) {
        report.innerHTML = `<a href="${result.html_url}" target="_blank">HTML</a> · <a href="${result.json_url}" target="_blank">JSON</a>`;
      }
    });
    report.appendChild(reportButton); box.appendChild(report);
    (mission.inspections || []).forEach(item => {
      const row = document.createElement("div");
      row.className = "target-row";
      row.innerHTML = `<b>${item.device_id}</b> · ${item.device_type} · ${item.status} · ${item.diagnostic_status || "N/A"} · ${fmt(Number(item.confidence))}`;
      (item.media || []).forEach(media => {
        if (String(media.mime_type || '').startsWith('image/')) {
          const image = document.createElement('img'); image.className = 'archive-thumb'; image.alt = `${item.device_id} ${media.kind}`;
          image.src = `/api/archive/media/${encodeURIComponent(media.asset_id)}`; row.appendChild(image);
        }
      });
      if (item.status === 'FAILED' || item.status === 'ANOMALY_DETECTED') {
        const review = document.createElement('button'); review.textContent = T('人工复核通过', 'Accept review');
        review.onclick = () => submit('/api/archive/review', {inspection_id: item.inspection_id, reviewer: 'operator', decision: 'ACCEPT', comment: 'Reviewed in GCS'});
        row.appendChild(review);
      }
      box.appendChild(row);
    });
    byId('archive-back').onclick = loadArchive;
  } catch { box.textContent = T('任务详情不可用', 'Mission details unavailable'); }
}

function addWaypoint(pose) {
  if (S.waypoints.length >= 12) return;
  S.waypoints.push({x: pose?.x ?? 5.72, y: pose?.y ?? 13.77, z: pose?.z ?? 1.33, yaw: 0});
  editWaypoints();
}
function editWaypoints(redraw = true) {
  S.plan = null;
  const result = byId("plan-result");
  if (result) result.textContent = "";
  if (redraw) drawWaypoints();
  update();
}
function drawWaypoints() {
  const list = byId("waypoint-list");
  list.replaceChildren();
  S.waypoints.forEach((point, index) => {
    const row = document.createElement("div");
    row.className = "wp-edit";
    row.innerHTML = `<b>WP${index + 1}</b>${fields.map(axis => `<input data-axis="${axis}" aria-label="WP${index + 1} ${axis}" type="number" step="any">`).join("")}
      <button data-up aria-label="${T('上移', 'Move up')}">↑</button><button data-remove aria-label="${T('删除', 'Remove')}">×</button>`;
    row.querySelectorAll("input").forEach(input => {
      input.value = point[input.dataset.axis];
      input.oninput = () => { point[input.dataset.axis] = input.valueAsNumber; editWaypoints(false); };
    });
    const moveUp = row.querySelector("[data-up]");
    moveUp.disabled = index === 0;
    moveUp.onclick = () => {
      [S.waypoints[index - 1], S.waypoints[index]] = [S.waypoints[index], S.waypoints[index - 1]];
      editWaypoints();
    };
    row.querySelector("[data-remove]").onclick = () => { S.waypoints.splice(index, 1); editWaypoints(); };
    list.append(row);
  });
}
function drawTargets() {
  const box = byId("targets");
  box.replaceChildren();
  S.targets.forEach(target => {
    const row = document.createElement("label");
    row.className = "target-row";
    const input = document.createElement("input");
    input.type = "checkbox";
    input.checked = S.selected.has(target.device_id);
    input.onchange = () => {
      if (input.checked) S.selected.add(target.device_id);
      else S.selected.delete(target.device_id);
      update();
    };
    row.append(input, document.createTextNode(`${target.device_id} · ${target.device_type}`));
    const capture = document.createElement('button'); capture.textContent = T('拍照识别', 'Capture & inspect');
    capture.onclick = event => { event.preventDefault(); submit('/api/payload/capture', {device_id: target.device_id, device_type: target.device_type, inspect: true}, result => {
      const box = byId('archive-capture-result'); if (box) box.textContent = result.inspection ? `${target.device_id} · ${result.inspection.result?.detection_status || result.inspection.message}` : (result.error || 'capture failed');
    }); };
    row.appendChild(capture);
    box.append(row);
  });
}

function planBounds() {
  const canvas = byId("waypoint-map");
  const {clientWidth: w, clientHeight: h} = canvas;
  const center = S.data.motion?.world_pose || {x: 5.5, y: 14.5};
  const scale = Math.min(w, h) / 8;
  return {
    project: (x, y, z = 0) => S.view === "2D"
      ? [w / 2 + (x - center.x) * scale, h / 2 - (y - center.y) * scale]
      : [w / 2 + ((x - center.x) - (y - center.y)) * scale * 0.78,
        h * 0.62 - ((x - center.x + y - center.y) * 0.38 + z) * scale],
    unproject: (x, y) => [center.x + (x - w / 2) / scale, center.y - (y - h / 2) / scale],
  };
}
function drawMap() {
  const canvas = byId("waypoint-map");
  if (!canvas) return;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w || !h) return;
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  const ctx = canvas.getContext("2d");
  const {project} = planBounds();
  ctx.clearRect(0, 0, w, h);
  const cloud = S.data.pointcloud;
  const motion = S.data.motion;
  const map = S.data.map_slice;
  if (map) {
    const [ox, oy, z] = map.origin;
    const cell = map.resolution;
    ctx.fillStyle = "#a34b5b99";
    for (const index of map.occupied) {
      const x = ox + (index % map.width) * cell, y = oy + Math.floor(index / map.width) * cell;
      ctx.beginPath();
      ctx.moveTo(...project(x, y, z));
      ctx.lineTo(...project(x + cell, y, z));
      ctx.lineTo(...project(x + cell, y + cell, z));
      ctx.lineTo(...project(x, y + cell, z));
      ctx.fill();
    }
  }
  ctx.fillStyle = "#d39f5a";
  for (const point of cloud?.points ?? []) {
    const [x, y] = project(...point);
    ctx.fillRect(x, y, 2, 2);
  }
  const line = (points, color) => {
    if (points.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    points.forEach((p, index) => ctx[index ? "lineTo" : "moveTo"](...project(p.x, p.y, p.z)));
    ctx.stroke();
  };
  line(S.data.world_trajectory || [], "#56d49b");
  const route = S.plan || S.activeRoute;
  if (route && motion) line([route.start || motion.world_pose, ...route.waypoints], "#42d5db");
  ctx.fillStyle = "#b8eff5";
  S.waypoints.forEach((p, index) => {
    if (fields.some(key => !Number.isFinite(p[key]))) return;
    const [x, y] = project(p.x, p.y, p.z);
    ctx.fillText(`WP${index + 1}`, x + 4, y - 4);
    ctx.fillRect(x - 2, y - 2, 4, 4);
  });
  if (motion) {
    const p = motion.world_pose;
    const q = motion.orientation;
    const yaw = q ? Math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)) : 0;
    line([p, {x: p.x + 0.35 * Math.cos(yaw), y: p.y + 0.35 * Math.sin(yaw), z: p.z}], "#fff");
    const [x, y] = project(p.x, p.y, p.z);
    ctx.fillRect(x - 3, y - 3, 6, 6);
  }
  const mapVersion = map?.map_version ?? route?.map_version;
  byId("map-label").textContent = `${S.view} · world · ${cloud?.display_frame ? cloud.count + " pts" : "N/A"}`
    + (mapVersion ? ` · ${mapVersion.slice(0, 12)}` : "")
    + (map ? ` · Z ${fmt(map.origin[2])} m` : "")
    + (route ? ` · REV ${route.revision ?? route.path_revision}` : "");
}

function update() {
  if (S.online && typeof S.data.recording === "boolean") S.recording = S.data.recording;
  byId("connection").textContent = S.online
    ? `${S.data.gateway?.mode ?? "ROS Gateway"} · ${S.health?.system_state || "INITIALIZING"}`
    : "OFFLINE";
  byId("notice").textContent = S.notice;
  const motion = S.data.motion;
  if (byId("motion")) byId("motion").textContent = motion
    ? `${motion.motion_state} · ${motion.goal_status || "–"} · ${xyz(motion.world_pose)} m · ${xyz(motion.velocity)} m/s · REV ${motion.active_path_revision} · ${motion.active_waypoint_index}/${motion.total_waypoints}`
    : "N/A";
  if (byId("health-reasons")) { const health = S.health; byId("health-reasons").textContent = health ? `${health.ok ? 'OK' : 'DEGRADED'} · ${(health.reasons || []).join(', ') || 'all required sources and services ready'}` : 'health unavailable'; }
  if (byId("health-modules")) {
    const modules = S.health?.modules || {};
    byId("health-modules").textContent = Object.entries(modules).map(([name, item]) =>
      `${name} · ${item.status || 'unknown'}${item.reason ? ` · ${item.reason}` : ''}`).join('\n') || 'module diagnostics unavailable';
  }
  if (byId("sources")) byId("sources").textContent = Object.entries(S.data.sources || {}).map(([key, source]) =>
    `${key} · ${source.topic} · ${source.online ? fmt(source.age_s) + "s" : "stale"}`).join("\n");
  if (byId("mission")) {
    const mission = S.data.mission_state || S.data.mission_request || S.data.mission;
    byId("mission").textContent = mission ? JSON.stringify(mission, null, 2) : "N/A";
  }
  if (byId("exploration")) {
    const { exploration, map_handover: handover } = S.data;
    byId("exploration").textContent = exploration || handover
      ? JSON.stringify({ exploration, handover }, null, 2) : "N/A";
  }
  const ready = S.online && S.data.gateway?.mode === "KINEMATIC" && motion?.health_ok && !S.busy;
  app.querySelectorAll("[data-command], [data-explore], [data-mission]").forEach(button => {
    const command = button.dataset.command;
    const allowed = {
      TAKEOFF: ["LANDED"], LAND: ["READY_HOVER"], PAUSE: ["EXECUTING_PATH"], RESUME: ["PAUSED"],
      CANCEL_PATH: ["EXECUTING_PATH", "PAUSED"],
    }[command];
    button.disabled = !ready || Boolean(allowed && !allowed.includes(motion?.motion_state))
      || (["TAKEOFF", "LAND"].includes(command) && !S.data.gateway?.vertical_pad)
      || (button.dataset.mission === "START" && !S.selected.size);
  });
  if (byId("plan-path")) byId("plan-path").disabled = !ready || motion?.motion_state !== "READY_HOVER"
    || !S.waypoints.length || S.waypoints.some(p => fields.some(k => !Number.isFinite(p[k])));
  if (byId("plan-return")) byId("plan-return").disabled = !ready || motion?.motion_state !== "READY_HOVER"
    || !S.data.gateway?.return_home_available;
  if (byId("execute-path")) byId("execute-path").disabled = !ready || !S.plan;
  if (byId("record-start")) byId("record-start").disabled = !ready || S.recording;
  if (byId("record-stop")) byId("record-stop").disabled = !ready || !S.recording;
  if (!S.online || !S.data.camera?.available) clearImage();
  drawMap();
}

async function submit(url, data, onResult) {
  S.busy = true;
  S.notice = T("等待机器人回复…", "Awaiting robot response…");
  update();
  try {
    const response = await fetch(url, {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(data),
      signal: AbortSignal.timeout(35000),
    });
    const result = await response.json();
    S.notice = result.error || result.message || String(response.status);
    onResult?.(result);
  } catch {
    S.notice = T("请求结果未知，请检查机器人反馈", "Request result unknown. Check robot feedback.");
  } finally {
    S.busy = false;
    update();
  }
}
function clearImage() {
  if (!byId("rgb-frame")) return;
  byId("rgb-frame").hidden = true;
  byId("camera-empty").hidden = false;
}
async function cameraTick() {
  const canvas = byId("rgb-frame");
  if (canvas && S.online && S.data.camera?.available) {
    try {
      const response = await fetch("/api/camera/frame", {signal: AbortSignal.timeout(1500)});
      if (!response.ok) throw Error("frame unavailable");
      const width = +response.headers.get("X-Image-width");
      const height = +response.headers.get("X-Image-height");
      const step = +response.headers.get("X-Image-step");
      const bgr = response.headers.get("X-Image-encoding") === "bgr8";
      const pixels = new Uint8Array(await response.arrayBuffer());
      if (canvas !== byId("rgb-frame") || !S.online || !S.data.camera?.available) return;
      if (!width || !height || step < width * 3 || pixels.length !== step * height) throw Error("invalid frame");
      const rgba = new Uint8ClampedArray(width * height * 4);
      for (let row = 0; row < height; row++) {
        for (let col = 0; col < width; col++) {
          const src = row * step + col * 3, dst = (row * width + col) * 4;
          rgba[dst] = pixels[src + (bgr ? 2 : 0)];
          rgba[dst + 1] = pixels[src + 1];
          rgba[dst + 2] = pixels[src + (bgr ? 0 : 2)];
          rgba[dst + 3] = 255;
        }
      }
      if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height; }
      canvas.getContext("2d").putImageData(new ImageData(rgba, width, height), 0, 0);
      canvas.hidden = false;
      byId("camera-empty").hidden = true;
    } catch { if (canvas === byId("rgb-frame")) clearImage(); }
    finally { setTimeout(cameraTick, 200); }
  } else setTimeout(cameraTick, 200);
}

render();
cameraTick();
async function healthTick() {
  try {
    const response = await fetch("/api/health", {signal: AbortSignal.timeout(1200)});
    S.health = await response.json();
  } catch { S.health = {ok: false, reasons: ["gateway:offline"]}; }
  update();
  setTimeout(healthTick, 1000);
}
healthTick();
const stream = new EventSource("/events");
let streamDeadline;
function markOffline() {
  clearTimeout(streamDeadline);
  S.online = false;
  S.data = {};
  S.plan = null;
  S.activeRoute = null;
  update();
}

stream.onmessage = event => {
  const data = JSON.parse(event.data).data;
  clearTimeout(streamDeadline);
  streamDeadline = setTimeout(markOffline, 2500);
  if (JSON.stringify(data.mission_targets) !== JSON.stringify(S.targets)) {
    S.targets = data.mission_targets || [];
    if (S.page === "archive") drawTargets();
  }
  if (S.data.gateway?.started_at !== data.gateway?.started_at) {
    S.plan = null;
    S.activeRoute = null;
  }
  if (S.activeRoute && data.motion && data.motion.active_path_revision > S.activeRoute.revision) S.activeRoute = null;
  S.online = true;
  S.data = data;
  update();
};
stream.onerror = markOffline;
window.addEventListener("resize", drawMap);

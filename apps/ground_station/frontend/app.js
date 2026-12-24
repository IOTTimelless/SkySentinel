import { ErrorCenter, escapeHtml } from "./js/errors.js";
import { flightLogPage, bindFlightLog } from "./js/flight_log.js";
import { TacticalMap, drawIrisModel, loadIrisMesh, pointInPolygon } from "./js/map_renderer.js";

const app = document.getElementById("app");
const mapEngine = new TacticalMap();

const PAGES = [
  { id: "flight", label: "飞行监控", icon: "◉" },
  { id: "plan", label: "任务规划", icon: "◈" },
  { id: "explore", label: "自主探索", icon: "◫" },
  { id: "inspect", label: "自动巡检", icon: "◎" },
  { id: "archive", label: "巡检档案", icon: "▤" },
  { id: "flight-log", label: "飞行分析", icon: "≋" },
  { id: "system", label: "系统管理", icon: "⚙" },
];

const RUNTIME_META = {
  IDLE: { tone: "muted", label: "待机" },
  STARTING: { tone: "warn", label: "启动中" },
  READY: { tone: "ok", label: "就绪" },
  SWITCHING: { tone: "accent", label: "切换中" },
  STOPPING: { tone: "warn", label: "停止中" },
  ERROR: { tone: "danger", label: "异常" },
  OFFLINE: { tone: "danger", label: "离线" },
};

const S = {
  page: "flight",
  flightLayout: "map", // map | split | camera | pip
  sidebarCollapsed: false,
  online: false,
  diagnosticEvents: [],
  diagnosticSearch: "",
  prevOnline: null,
  busy: false,
  data: {},
  health: null,
  runtime: null,
  runtimeSessionId: null,
  prevRuntimeState: null,
  scenes: [],
  targets: [],
  selectedTargets: new Set(),
  waypoints: [],
  failedWaypointIndex: null,
  plan: null,
  activeRoute: null,
  recording: false,
  cursorWorld: null,
  // 探索区域状态
  exploreMode: "autonomous", // autonomous | coverage | waypoint
  exploreDrawTool: null, // null | rect | poly
  exploreZone: { type: "default", points: [], valid: true, reason: "使用 A 区默认探索边界" },
  // 档案状态
  missions: [],
  missionFilter: "ALL",
  selectedMissionId: null,
  selectedMission: null,
  lastCaptureText: "",
  // 地图交互状态
  dragWpIndex: -1,
  dragExploreIndex: -1,
  panStart: null,
  rectStart: null,
  layersLoading: false,
  lastLayersVersion: null,
  lastActionRetry: null,
};

const byId = id => document.getElementById(id);
const fmt = (v, d = 2) => (v != null && Number.isFinite(Number(v)) ? Number(v).toFixed(d) : "—");
const fmtTime = iso => {
  if (!iso) return "—";
  const d = new Date(iso);
  return Number.isNaN(d.getTime()) ? String(iso) : d.toLocaleString("zh-CN", { hour12: false });
};
const missionName = id => {
  if (!id) return "未命名任务";
  if (id.startsWith("gcs2_")) return `自动巡检 #${id.slice(5, 11).toUpperCase()}`;
  return id;
};
const missionStatusMeta = st => ({
  COMPLETED: ["ok", "已完成"],
  RUNNING: ["accent", "执行中"],
  REQUESTED: ["warn", "已提交"],
  PAUSED: ["warn", "已暂停"],
  CANCELLED: ["muted", "已取消"],
  INTERRUPTED: ["warn", "已中断"],
  FAILED: ["danger", "失败"],
  ANOMALY_DETECTED: ["danger", "发现异常"],
  NORMAL: ["ok", "正常"],
  ANOMALY_SUSPECTED: ["warn", "疑似异常"],
  IDLE: ["muted", "空闲"],
}[st] || ["muted", st || "未知"]);

const errorCenter = new ErrorCenter(
  byId("modal-root"),
  byId("toast-container"),
  (action, info) => {
    if (action === "open_system") switchPage("system");
    else if (action === "switch_zone_a") requestRuntimeAction("SWITCH", "zone_a_exploration", "KINEMATIC");
    else if (action === "fit_map") {
      const c = byId("tactical-map");
      if (c) mapEngine.fitToMapOrPose(c, S.data.motion);
    } else if (action === "highlight_wp") {
      switchPage("plan");
    } else if (action === "retry" && S.lastActionRetry) {
      S.lastActionRetry();
    }
  },
);

loadIrisMesh().then(mesh => {
  if (mesh) mapEngine.setIrisMesh(mesh);
});

async function fetchScenes() {
  try {
    const r = await fetch("/api/scenes", { signal: AbortSignal.timeout(2000) });
    if (r.ok) {
      const d = await r.json();
      S.scenes = d.scenes || [];
      if (S.page === "system" || S.page === "explore") render();
    }
  } catch { /* ignore */ }
}

async function fetchMapLayers(force = false) {
  if (S.layersLoading) return;
  const metaVer = S.data.map_layers_meta?.map_version || S.data.map_slice?.map_version;
  if (!force && metaVer && metaVer === S.lastLayersVersion && mapEngine.layersData) return;
  S.layersLoading = true;
  try {
    const r = await fetch("/api/map/layers", { signal: AbortSignal.timeout(4000) });
    if (!r.ok) return;
    const d = await r.json();
    if (d.available && d.layers?.length) {
      const firstLoad = !mapEngine.layersData;
      mapEngine.setLayersPayload(d);
      S.lastLayersVersion = d.map_version;
      if (firstLoad) {
        const c = byId("tactical-map");
        if (c) mapEngine.fitToMapOrPose(c, S.data.motion);
      }
      renderMapHeightSelector();
      if (S.page === "plan") renderWaypointRows();
    }
  } catch { /* ignore */ }
  finally { S.layersLoading = false; }
}

const EXPLORE_PROFILES = new Set(["zone_a_exploration", "aws_warehouse", "ltu_cave"]);

function getExploreBounds() {
  const pid = S.runtime?.active_profile;
  if (pid === "aws_warehouse") {
    return { x_min: -6.0, x_max: 6.0, y_min: -9.5, y_max: 9.5, label: "AWS 工业仓储探索边界" };
  }
  if (pid === "ltu_cave") {
    return { x_min: -2.0, x_max: 22.0, y_min: -31.5, y_max: -11.5, label: "LTU 复杂洞穴探索边界" };
  }
  if (pid === "zone_a_exploration" || !pid) {
    return { x_min: 1.0, x_max: 16.0, y_min: 10.0, y_max: 18.0, label: "A区可探索物理边界" };
  }
  const b = mapEngine.layersData?.bounds_world;
  if (b) {
    return { x_min: b.x_min, x_max: b.x_max, y_min: b.y_min, y_max: b.y_max, label: "当前地图有效范围" };
  }
  return { x_min: 1.0, x_max: 16.0, y_min: 10.0, y_max: 18.0, label: "A区参考边界" };
}

function defaultExplorePoints() {
  const pid = S.runtime?.active_profile;
  if (pid === "aws_warehouse") {
    return [{ x: -5.0, y: -8.0 }, { x: 5.0, y: -8.0 }, { x: 5.0, y: 8.0 }, { x: -5.0, y: 8.0 }];
  }
  if (pid === "ltu_cave") {
    return [{ x: 0.0, y: -30.0 }, { x: 20.0, y: -30.0 }, { x: 20.0, y: -13.0 }, { x: 0.0, y: -13.0 }];
  }
  return [
    { x: 2.0, y: 11.5 }, { x: 11.0, y: 11.5 },
    { x: 11.0, y: 16.5 }, { x: 2.0, y: 16.5 },
  ];
}

function validateExploreZone(zone) {
  if (!zone?.points?.length) return { valid: true, reason: "使用当前场景默认探索边界" };
  if (zone.points.length < 3) return { valid: false, reason: "请至少绘制 3 个顶点构成封闭区域" };
  let area = 0;
  for (let i = 0, j = zone.points.length - 1; i < zone.points.length; j = i++) {
    area += (zone.points[j].x + zone.points[i].x) * (zone.points[j].y - zone.points[i].y);
  }
  area = Math.abs(area) * 0.5;
  if (area < 2.0) return { valid: false, reason: `所选区域面积过小 (${area.toFixed(1)} m²)，建议 ≥ 2 m²` };
  const eb = getExploreBounds();
  if (eb && EXPLORE_PROFILES.has(S.runtime?.active_profile)) {
    const out = zone.points.filter(p => p.x < eb.x_min || p.x > eb.x_max || p.y < eb.y_min || p.y > eb.y_max);
    if (out.length) {
      return { valid: false, reason: `有 ${out.length} 个顶点超出 ${eb.label} (X:${eb.x_min}–${eb.x_max}, Y:${eb.y_min}–${eb.y_max})` };
    }
  }
  return { valid: true, reason: `区域有效 · 面积 ${area.toFixed(1)} m²（注：底层 FUEL 节点当前按启动配置边界运行）` };
}

function switchPage(page) {
  if (S.page === page) return;
  S.page = page;
  S.exploreDrawTool = null;
  render();
  if (page === "archive") loadArchive();
  if (page === "system") fetchScenes();
}

function renderHeader() {
  const rt = S.runtime;
  const rtState = !S.online ? "OFFLINE" : (rt?.runtime_state || "IDLE");
  const meta = RUNTIME_META[rtState] || RUNTIME_META.IDLE;
  const modeLabel = ({OBSERVE_ONLY:"只读观察", KINEMATIC:"运动学仿真", SITL_CONTROL:"PX4 SITL"})[S.online ? (rt?.active_mode || S.data.gateway?.mode) : null] || "N/A";
  const activeScene = S.scenes.find(s => s.id === rt?.active_profile);
  const sceneName = activeScene?.label_zh || (rt?.active_profile || "未启动");

  return `
    <header class="topbar">
      <div class="brand">
        <div class="brand-mark">◈</div>
        <div>
          <strong>SkySentinel</strong>
          <small>INDUSTRIAL GCS</small>
        </div>
      </div>
      <nav class="nav" aria-label="主功能导航">
        ${PAGES.map(p => `
          <button class="nav-item ${S.page === p.id ? "active" : ""}" data-page="${p.id}">
            <span>${p.icon}</span><span>${p.label}</span>
          </button>`).join("")}
      </nav>
      <div class="topbar-right">
        <span id="rt-scene" class="pill muted" title="当前活动场景">${escapeHtml(sceneName)}</span>
        <span id="rt-pill" class="pill ${meta.tone}"><span class="dot"></span>${meta.label}</span>
        <span id="rt-mode" class="pill muted">${modeLabel}</span>
        <button class="btn btn-sm btn-ghost notify-btn" id="hdr-notify" title="通知与故障记录">
          通知${errorCenter.history.length ? ` <span class="notify-badge">${Math.min(99, errorCenter.history.length)}</span>` : ""}
        </button>
        <button class="btn btn-sm" id="hdr-runtime-action" disabled>${meta.label}</button>
      </div>
    </header>
    <div id="rt-banner" class="rt-banner" hidden></div>`;
}

function renderMapStage({ pickMode = false, showFlightDock = false, showLayoutSwitch = false } = {}) {
  const heights = mapEngine.layersData?.layers || [];
  const activeZ = mapEngine.activeLayer()?.z_world;
  const layout = showLayoutSwitch ? S.flightLayout : "map";
  return `
    <section class="map-stage layout-${layout}">
      <div class="map-toolbar">
        <div class="map-tool-group">
          <button class="map-chip ${mapEngine.view === "2D" ? "active" : ""}" id="map-2d">2D 平面</button>
          <button class="map-chip ${mapEngine.view === "3D" ? "active" : ""}" id="map-3d">3D 视角</button>
          <button class="map-chip" id="map-fit" title="缩放以显示完整地图">适应地图</button>
          <button class="map-chip" id="map-focus" title="居中跟随无人机">聚焦无人机</button>
        </div>
        ${showLayoutSwitch ? `
        <div class="map-tool-group" role="group" aria-label="视图布局">
          <button class="map-chip ${layout === "map" ? "active" : ""}" data-flayout="map">地图</button>
          <button class="map-chip ${layout === "split" ? "active" : ""}" data-flayout="split">分屏</button>
          <button class="map-chip ${layout === "camera" ? "active" : ""}" data-flayout="camera">相机</button>
          <button class="map-chip ${layout === "pip" ? "active" : ""}" data-flayout="pip">画中画</button>
        </div>` : ""}
        <div class="map-tool-group" id="map-layer-controls">
          <button class="map-chip ${mapEngine.showSafe ? "active" : ""}" id="toggle-safe">可通行区</button>
          <button class="map-chip ${mapEngine.showUnknown ? "active" : ""}" id="toggle-unknown">未知区</button>
          <button class="map-chip ${mapEngine.showCloud ? "active" : ""}" id="toggle-cloud">点云</button>
          <span class="muted" style="font-size:11px;margin-left:4px;">切片高度</span>
          <select id="map-z-select" style="height:24px;font-size:11px;padding:0 5px;">
            ${heights.length
              ? heights.map(l => `<option value="${l.z_world}" ${Math.abs(l.z_world - activeZ) < 0.02 ? "selected" : ""}>${l.z_world.toFixed(2)} m</option>`).join("")
              : `<option value="">等待地图</option>`}
          </select>
        </div>
      </div>
      <div class="stage-viewports">
        <div class="stage-map-pane">
          <canvas id="tactical-map" class="${pickMode ? "mode-pick" : ""} ${S.exploreDrawTool ? "mode-draw" : ""}" aria-label="世界坐标战术地图"></canvas>
        </div>
        ${showLayoutSwitch && layout !== "map" ? `
        <div class="stage-cam-pane ${layout === "pip" ? "is-pip" : ""}">
          <canvas id="rgb-frame-stage" hidden></canvas>
          <div id="camera-empty-stage" class="camera-empty">相机画面暂不可用<br><span class="muted">请确认仿真已就绪</span></div>
          <span class="camera-badge" id="cam-res-stage" hidden>RGB</span>
          ${layout === "pip" ? `<button class="pip-expand" data-flayout="camera" title="切换为相机主视图">⤢</button>` : ""}
        </div>` : ""}
      </div>
      ${showFlightDock ? `
        <div class="flight-dock" role="toolbar" aria-label="飞行控制栏">
          <button class="btn btn-sm" data-cmd="TAKEOFF">起飞</button>
          <button class="btn btn-sm btn-primary" data-cmd="HOVER" title="中断当前航线并在当前位置原地悬停就绪（不可恢复，需重新规划）">悬停</button>
          <button class="btn btn-sm" data-cmd="PAUSE" title="暂停当前航线，稍后可点击“恢复”继续">暂停</button>
          <button class="btn btn-sm" data-cmd="RESUME" title="从暂停位置继续执行当前航线">恢复</button>
          <button class="btn btn-sm btn-danger" data-cmd="CANCEL_PATH">取消航线</button>
          <button class="btn btn-sm" data-cmd="LAND">降落</button>
        </div>` : ""}
      <div class="map-legend">
        <span class="legend-item"><i class="swatch" style="background:rgba(28,115,86,0.9)"></i>可通行(FREE)</span>
        <span class="legend-item"><i class="swatch" style="background:rgba(214,74,82,0.95)"></i>障碍物/墙体</span>
        <span class="legend-item"><i class="swatch" style="background:#2c3648;border:1px solid #475569"></i>未知/净空不足</span>
        <span class="legend-item"><i class="swatch" style="background:#e59a28"></i>点云</span>
        <span class="legend-item"><i class="swatch" style="background:#38bdf8"></i>规划</span>
        <span class="legend-item"><i class="swatch" style="background:#2fbf71"></i>轨迹</span>
      </div>
      <div class="map-cursor-readout" id="cursor-readout">世界坐标: —</div>
      <button class="collapse-handle" id="sidebar-toggle" title="折叠/展开侧栏">${S.sidebarCollapsed ? "‹" : "›"}</button>
    </section>`;
}

function renderFlightSidebar() {
  return `
    <aside class="sidebar ${S.sidebarCollapsed ? "collapsed" : ""}">
      <section class="panel">
        <div class="panel-head"><h2>无人机遥测</h2><span id="motion-state-pill" class="pill muted">—</span></div>
        <div class="panel-body">
          <div class="drone-3d-box">
            <canvas id="drone-preview" width="124" height="92"></canvas>
            <div class="drone-meta">
              <strong>Iris Mid-360</strong>
              <span id="drone-mode">运动模式: N/A</span>
              <span id="drone-yaw" class="mono">航向: —</span>
              <span id="drone-goal-status" class="mono">航点: —</span>
            </div>
          </div>
          <div class="telemetry-grid">
            <div class="metric"><div class="metric-label">位置 X (m)</div><div class="metric-val" id="m-x">—</div></div>
            <div class="metric"><div class="metric-label">位置 Y (m)</div><div class="metric-val" id="m-y">—</div></div>
            <div class="metric"><div class="metric-label">高度 Z (m)</div><div class="metric-val accent" id="m-z">—</div></div>
            <div class="metric"><div class="metric-label">地速 (m/s)</div><div class="metric-val" id="m-spd">—</div></div>
            <div class="metric"><div class="metric-label">地图版本</div><div class="metric-val" id="m-map">—</div></div>
            <div class="metric"><div class="metric-label">航线进度</div><div class="metric-val" id="m-wp">—</div></div>
          </div>
          <div class="telemetry-grid" style="margin-top:8px">
            <div class="metric"><div class="metric-label">Roll (°)</div><div id="m-roll" class="metric-val">—</div></div>
            <div class="metric"><div class="metric-label">Pitch (°)</div><div id="m-pitch" class="metric-val">—</div></div>
            <div class="metric"><div class="metric-label">Yaw (°)</div><div id="m-yaw" class="metric-val">—</div></div>
            <div class="metric"><div class="metric-label">垂速 (m/s)</div><div id="m-vz" class="metric-val">—</div></div>
            <div class="metric"><div class="metric-label">角速度 XYZ (rad/s)</div><div id="m-rates" class="mono">—</div></div>
            <div class="metric"><div class="metric-label">状态时效 (ms)</div><div id="m-age" class="metric-val">—</div></div>
            <div class="metric"><div class="metric-label">电池 / 解锁</div><div id="m-power" class="mono">N/A</div></div>
            <div class="metric"><div class="metric-label">三轴速度 (m/s)</div><div id="m-velocity" class="mono">—</div></div>
            <div class="metric"><div class="metric-label">运行时长 (s)</div><div id="m-run-time" class="mono">—</div></div>
            <div class="metric"><div class="metric-label">定位</div><div id="m-loc" class="mono">—</div></div>
            <div class="metric"><div class="metric-label">Motion 接收频率 (Hz)</div><div id="m-hz" class="mono">—</div></div>
            <div class="metric"><div class="metric-label">相对高度 / 延迟</div><div class="mono">N/A</div></div>
          </div><canvas id="attitude-horizon" width="240" height="88" style="width:100%;margin-top:8px" aria-label="人工地平仪"></canvas>
          <div id="motion-guide" class="muted" style="font-size:11px;line-height:1.45;">当前 KINEMATIC 仿真出生即悬停（READY_HOVER），无垂直起降台时“起飞/降落”默认锁定。</div>
        </div>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>机载 RGB 相机</h2><span id="cam-status-pill" class="pill muted">待机</span></div>
        <div class="panel-body">
          <div class="camera-box">
            <canvas id="rgb-frame" hidden></canvas>
            <div id="camera-empty" class="camera-empty">相机画面暂不可用<br><span class="muted">请确认仿真已就绪</span></div>
            <span class="camera-badge" id="cam-res" hidden>RGB</span>
          </div>
          <div class="btn-row">
            <button class="btn btn-sm" id="capture-frame">拍照归档</button>
            <button class="btn btn-sm" id="record-start">开始录像</button>
            <button class="btn btn-sm btn-danger" id="record-stop" disabled>停止录像</button>
          </div>
          <div id="payload-result" class="muted" style="font-size:11.5px;">${escapeHtml(S.lastCaptureText)}</div>
        </div>
      </section>
    </aside>`;
}

function renderPlanSidebar() {
  const b = mapEngine.layersData?.bounds_world;
  const zHint = b ? `有效高度范围: ${b.z_min_slice.toFixed(2)} – ${b.z_max_slice.toFixed(2)} m` : "等待地图加载后显示有效范围";
  return `
    <aside class="sidebar wide ${S.sidebarCollapsed ? "collapsed" : ""}">
      <section class="panel">
        <div class="panel-head"><h2>航点任务规划</h2><button class="btn btn-sm btn-ghost" id="clear-wps">清空</button></div>
        <div class="panel-body">
          <div class="callout">${escapeHtml(zHint)}。在左侧绿色<strong>可通行区</strong>点击即可添加航点，拖动圆点可调整位置。</div>
          <div class="wp-table-wrap">
            <div class="wp-grid-head">
              <span>航点</span><span>X (m)</span><span>Y (m)</span><span>Z (m)</span><span>偏航(rad)</span><span style="text-align:right">操作</span>
            </div>
            <div id="wp-rows"></div>
          </div>
          <div class="btn-row">
            <button class="btn btn-sm" id="add-wp">+ 当前位置</button>
            <button class="btn btn-sm btn-primary" id="btn-plan">规划预览</button>
            <button class="btn btn-sm" id="btn-return">预览返航</button>
            <button class="btn btn-sm btn-primary" id="btn-exec">确认执行</button>
          </div>
          <div id="plan-feedback"></div>
        </div>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>规划安全说明</h2></div>
        <div class="panel-body">
          <div class="muted" style="font-size:11.5px;line-height:1.55;">
            · 路径规划与前端地图使用同一份三态体素切片（UNKNOWN / FREE / OCCUPIED）。<br>
            · 当您编辑航点、切换高度层、地图版本变更或规划失败时，旧预览路径会自动失效。<br>
            · 系统不会降低安全净空半径（约 0.45 m）来强行通过非法航点。
          </div>
        </div>
      </section>
    </aside>`;
}

function renderExploreSidebar() {
  const isZoneA = EXPLORE_PROFILES.has(S.runtime?.active_profile);
  const exp = S.data.exploration || {};
  const cov = exp.coverage?.coverage_ratio != null ? `${(exp.coverage.coverage_ratio * 100).toFixed(1)}%` : "—";
  const area = exp.coverage?.covered_area_m2 != null && exp.coverage?.total_box_area_m2 != null
    ? `${exp.coverage.covered_area_m2.toFixed(1)} / ${exp.coverage.total_box_area_m2.toFixed(0)} m²` : "—";
  const pathLen = exp.coverage?.path_length_m != null ? `${exp.coverage.path_length_m.toFixed(1)} m` : "—";
  const hoObj = S.data.map_handover || {};
  const ho = hoObj.state || "未开始";
  const hoLabelMap = {
    WAITING_FOR_EXPLORATION: "等待探索结束",
    PROBING: "正在探测安全交接点",
    RELEASING: "正在释放控制权",
    WAITING_FOR_HOVER: "等待悬停交接",
    CAPTURING: "正在保存地图快照",
    READY: "交接成功 · 可规划",
    FAILED: "交接失败",
  };
  const hoText = hoLabelMap[ho] || ho;
  const hoDetail = ho === "FAILED" ? (hoObj.last_probe_error || hoObj.reason || "") : "";
  const termReason = exp.termination_reason || "";
  const termMap = {
    COVERAGE_TARGET_REACHED: ["ok", "探索已完成（达到覆盖率目标）"],
    NO_FRONTIER_IDLE: ["ok", "探索已完成（无剩余前沿）"],
    PLANNING_STALL: ["warn", "探索已停止（规划停滞/原地循环）"],
    MAX_DURATION_REACHED: ["warn", "探索已停止（达到最大时长）"],
    CANCELLED_BY_GCS: ["warn", "探索已手动取消"],
    SAFETY_VIOLATION: ["danger", "探索已中止（安全隔离异常）"],
  };
  const [expTone, expTitle] = exp.terminated
    ? (termMap[termReason] || ["warn", `探索已结束（${termReason || "未知原因"}）`])
    : exp.triggered
    ? ["", "自主探索运行中…"]
    : ["", "尚未启动自主探索"];
  const eb = getExploreBounds();
  const maxArea = ((eb.x_max - eb.x_min) * (eb.y_max - eb.y_min)).toFixed(0);
  return `
    <aside class="sidebar wide ${S.sidebarCollapsed ? "collapsed" : ""}">
      <section class="panel">
        <div class="panel-head"><h2>任务模式区分</h2></div>
        <div class="panel-body">
          <div class="btn-row">
            <button class="btn btn-sm ${S.exploreMode === "autonomous" ? "btn-primary" : ""}" data-exmode="autonomous">未知自主探索</button>
            <button class="btn btn-sm ${S.exploreMode === "coverage" ? "btn-primary" : ""}" data-exmode="coverage">区域覆盖</button>
            <button class="btn btn-sm ${S.exploreMode === "waypoint" ? "btn-primary" : ""}" data-exmode="waypoint">航点导航</button>
          </div>
          <div class="muted" style="font-size:11.5px;">
            ${S.exploreMode === "autonomous"
              ? "基于 FUEL / Mode A 在未知环境中主动寻找 Frontier 前沿点，自动建图并交接给 Navigation。"
              : S.exploreMode === "coverage"
              ? "在指定多边形/矩形区域内生成往复覆盖航点（当前支持前端绘制与校验，可执行航点生成需配合已建图区域）。"
              : "请前往“任务规划”页面进行指定航点的 3D 避障规划。"}
          </div>
        </div>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>探索区域设置</h2></div>
        <div class="panel-body">
          ${!isZoneA ? `
            <div class="callout warn">
              <strong>当前场景不支持 Mode A 自主探索</strong><br>
              当前运行场景为 <b>${escapeHtml(S.runtime?.active_profile || "未启动")}</b>，未加载 FUEL 探索栈。
              <div class="btn-row" style="margin-top:8px;">
                <button class="btn btn-sm btn-primary" id="btn-switch-a">切换至 A 区自主探索</button>
              </div>
            </div>` : `
            <div class="callout ok">当前处于 <b>A区自主探索</b> 场景，可直接使用默认区域一键探索或绘制边界预览。</div>`}
          <div class="callout" style="font-size:11.5px;line-height:1.55;">
            <strong>可绘制区域说明</strong>（地图黄色虚线框已标出）<br>
            · ${escapeHtml(eb.label)}：<span class="mono">X: ${eb.x_min.toFixed(1)}–${eb.x_max.toFixed(1)} m</span> · <span class="mono">Y: ${eb.y_min.toFixed(1)}–${eb.y_max.toFixed(1)} m</span>（最大 <span class="mono">${maxArea} m²</span>）<br>
            · 推荐默认：<span class="mono">X: 2.0–11.0 m</span> · <span class="mono">Y: 11.5–16.5 m</span>（<span class="mono">45.0 m²</span>），最小有效面积 <span class="mono">≥ 2.0 m²</span>
          </div>
          <div class="btn-row">
            <button class="btn btn-sm" id="ez-default">默认探索区域</button>
            <button class="btn btn-sm ${S.exploreDrawTool === "rect" ? "btn-primary" : ""}" id="ez-rect">绘制矩形</button>
            <button class="btn btn-sm ${S.exploreDrawTool === "poly" ? "btn-primary" : ""}" id="ez-poly">绘制多边形</button>
            <button class="btn btn-sm btn-ghost" id="ez-clear">清除区域</button>
          </div>
          <div class="callout ${S.exploreZone.valid ? "" : "danger"}" id="ez-status">${escapeHtml(S.exploreZone.reason || "未设置自定义区域")}</div>
          <div class="btn-row">
            <button class="btn btn-sm btn-primary" id="btn-explore-start" ${isZoneA ? "" : `disabled title="请先切换至 A区自主探索 场景"`}>启动自主探索</button>
            <button class="btn btn-sm btn-danger" id="btn-explore-cancel" ${isZoneA ? "" : `disabled title="当前场景未加载 Mode A 探索栈"`}>取消探索</button>
          </div>
        </div>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>探索进度与地图交接</h2></div>
        <div class="panel-body">
          <div class="callout ${expTone}" id="explore-result-callout" style="font-size:12px;">
            <strong>${escapeHtml(expTitle)}</strong>
            ${exp.termination_detail ? `<br><span class="muted">${escapeHtml(exp.termination_detail)}</span>` : ""}
          </div>
          <div class="telemetry-grid">
            <div class="metric"><div class="metric-label">2D覆盖率</div><div class="metric-val accent" id="explore-cov-val">${cov}</div></div>
            <div class="metric"><div class="metric-label">已覆盖面积</div><div class="metric-val" style="font-size:11px;" id="explore-area-val">${area}</div></div>
            <div class="metric"><div class="metric-label">飞行距离</div><div class="metric-val" style="font-size:11px;" id="explore-dist-val">${pathLen}</div></div>
            <div class="metric"><div class="metric-label">地图交接</div><div class="metric-val" style="font-size:11px;" id="explore-ho-val">${escapeHtml(hoText)}</div></div>
            <div class="metric"><div class="metric-label">已知/未知</div><div class="metric-val" style="font-size:11px;">${mapEngine.activeLayer() ? `${mapEngine.activeLayer().free_cells}/${mapEngine.activeLayer().unknown_cells}` : "—"}</div></div>
          </div>
          ${hoDetail ? `<div class="callout danger" style="font-size:11px;">交接失败原因：${escapeHtml(hoDetail)}</div>` : ""}
          ${ho === "READY" ? `<div class="btn-row"><button class="btn btn-sm btn-primary" onclick="S.page='plan';render();">前往任务规划</button></div>` : ""}
          <div class="muted" style="font-size:11px;">说明：2D覆盖率按 0.5m 水平栅格与雷达射线计算，不同于 3D 体积探索率；小空间内雷达扫一圈可能快速达标。</div>
        </div>
      </section>
    </aside>`;
}

function renderInspectSidebar() {
  const mState = S.data.mission_state?.state || S.data.mission_request?.state || "IDLE";
  const mActive = Boolean(S.data.mission_state?.active) || ["RUNNING", "REQUESTED", "PAUSED"].includes(mState);
  const [mTone, mLabel] = missionStatusMeta(mState);
  const ho = S.data.map_handover?.state || "";
  const hoReady = ho === "READY";
  const customMode = !S.targets.length;
  const hoLabel = hoReady ? "地图已就绪" : ho === "FAILED" ? "交接失败" : ho ? `交接中 (${ho})` : "待探索建图";
  const hoTone = hoReady ? "ok" : ho === "FAILED" ? "danger" : "warn";
  const listHtml = customMode
    ? `
      <div class="callout ${hoReady ? "ok" : ho === "FAILED" ? "danger" : ""}" style="margin-bottom:8px;">
        <strong>本场景巡检模式</strong> · <span class="pill ${hoTone}">${escapeHtml(hoLabel)}</span><br>
        <span class="muted">${hoReady ? "已绑定本场景探索地图，可直接用地图航点执行自动巡检（导航+悬停+自动返航）。" : "完成本场景自主探索并交接地图（READY）后，即可直接在此场景启动自动巡检。"}</span>
      </div>
      ${S.waypoints.length ? S.waypoints.map((w, i) => `
        <div class="device-card selected">
          <div class="device-info">
            <div>
              <strong>PT${i + 1} · 自定义巡检点</strong>
              <span>坐标: ${Number(w.x).toFixed(2)}, ${Number(w.y).toFixed(2)}, ${Number(w.z).toFixed(2)} m</span>
            </div>
          </div>
          <button class="btn btn-sm" data-del-insp-wp="${i}">移除</button>
        </div>`).join("") : `<div class="empty-state">尚未添加巡检点<br><button class="btn btn-sm" id="insp-goto-plan" style="margin-top:8px;">前往任务规划点选</button></div>`}`
    : S.targets.map(t => {
        const pos = t.world_position || [];
        const checked = S.selectedTargets.has(t.device_id);
        return `
          <div class="device-card ${checked ? "selected" : ""}">
            <label class="device-info" style="cursor:pointer;">
              <input type="checkbox" data-target="${escapeHtml(t.device_id)}" ${checked ? "checked" : ""}>
              <div>
                <strong>${escapeHtml(t.device_id)} · ${escapeHtml(t.device_type === "valve" ? "工业阀门" : t.device_type)}</strong>
                <span>坐标: ${pos.length >= 3 ? pos.slice(0, 3).map(v => Number(v).toFixed(1)).join(", ") : "—"} m</span>
              </div>
            </label>
            <button class="btn btn-sm" data-cap-target="${escapeHtml(t.device_id)}">拍照识别</button>
          </div>`;
      }).join("");
  return `
    <aside class="sidebar wide ${S.sidebarCollapsed ? "collapsed" : ""}">
      <section class="panel">
        <div class="panel-head"><h2>${customMode ? "本场景巡检点" : "巡检设备清单"}</h2><span class="muted" style="font-size:11px;">已选 ${customMode ? S.waypoints.length : S.selectedTargets.size} 个</span></div>
        <div class="panel-body">
          ${listHtml}
        </div>
      </section>
      <section class="panel">
        <div class="panel-head"><h2>任务调度与状态</h2><span class="pill ${mTone}">${mLabel}</span></div>
        <div class="panel-body">
          <div class="btn-row">
            <button class="btn btn-sm btn-primary" id="ms-start">启动巡检任务</button>
            <button class="btn btn-sm" id="ms-pause" ${mActive && mState !== "PAUSED" ? "" : "disabled"}>暂停</button>
            <button class="btn btn-sm" id="ms-resume" ${mState === "PAUSED" ? "" : "disabled"}>恢复</button>
            <button class="btn btn-sm btn-danger" id="ms-cancel" ${mActive ? "" : "disabled"}>取消任务</button>
          </div>
          <div class="callout">${S.data.mission_state?.message ? escapeHtml(S.data.mission_state.message) : customMode ? `当前任务状态：${mLabel}。在“任务规划”地图点选巡检点后点击“启动巡检任务”。` : `当前任务状态：${mLabel}。勾选设备后点击“启动巡检任务”。`}</div>
        </div>
      </section>
    </aside>`;
}

function renderArchivePage() {
  const filtered = S.missions.filter(m => S.missionFilter === "ALL" || m.status === S.missionFilter);
  const detail = S.selectedMission;
  return `
    <div class="page-scroll">
      <div style="display:flex;align-items:center;justify-content:space-between;gap:12px;">
        <div style="display:flex;align-items:center;gap:10px;">
          <h1 style="margin:0;font-size:17px;">巡检档案与报告</h1>
          <select id="archive-filter">
            <option value="ALL" ${S.missionFilter === "ALL" ? "selected" : ""}>全部状态</option>
            <option value="COMPLETED" ${S.missionFilter === "COMPLETED" ? "selected" : ""}>已完成</option>
            <option value="FAILED" ${S.missionFilter === "FAILED" ? "selected" : ""}>失败</option>
            <option value="INTERRUPTED" ${S.missionFilter === "INTERRUPTED" ? "selected" : ""}>已中断</option>
          </select>
        </div>
        <button class="btn btn-sm" id="archive-refresh">刷新档案</button>
      </div>
      <div class="archive-grid">
        <section class="panel">
          <div class="panel-head"><h2>任务记录 (${filtered.length})</h2></div>
          <div style="max-height:70vh;overflow-y:auto;">
            ${filtered.length ? filtered.map(m => {
              const [tone, label] = missionStatusMeta(m.status);
              return `
                <div class="mission-item ${S.selectedMissionId === m.mission_id ? "active" : ""}" data-open-mission="${escapeHtml(m.mission_id)}">
                  <div class="mission-item-top">
                    <strong>${escapeHtml(missionName(m.mission_id))}</strong>
                    <span class="pill ${tone}">${label}</span>
                  </div>
                  <div class="mission-item-time">${escapeHtml(fmtTime(m.started_utc))}</div>
                </div>`;
            }).join("") : `<div class="empty-state">暂无匹配的历史巡检记录</div>`}
          </div>
        </section>
        <section class="panel">
          <div class="panel-head">
            <h2>${detail ? `${escapeHtml(missionName(detail.mission_id))} · 详情` : "任务详情"}</h2>
            ${detail ? `<button class="btn btn-sm btn-primary" id="gen-report">生成巡检报告</button>` : ""}
          </div>
          <div class="panel-body">
            ${!detail ? `<div class="empty-state">请选择一条历史巡检任务查看设备识别图像、复核状态与报告。</div>` : `
              <div id="report-links" class="callout">任务编号：<span class="mono">${escapeHtml(detail.mission_id)}</span> · 开始时间：${escapeHtml(fmtTime(detail.started_utc))}</div>
              ${(detail.inspections || []).length ? detail.inspections.map(item => {
                const [stTone, stLabel] = missionStatusMeta(item.diagnostic_status || item.status);
                const sortedMedia = [...(item.media || [])]
                  .filter(m => String(m.mime_type || "").startsWith("image/"))
                  .sort((a, b) => (a.kind === "raw_image" ? -1 : b.kind === "raw_image" ? 1 : 0));
                return `
                  <div class="insp-card">
                    <div style="display:flex;flex-direction:column;gap:8px;">
                      <div style="display:flex;align-items:center;gap:8px;">
                        <strong style="font-size:14px;">${escapeHtml(item.device_id)}</strong>
                        <span class="tag">${escapeHtml(item.device_type === "valve" ? "工业阀门" : item.device_type)}</span>
                        <span class="pill ${stTone}">${stLabel}</span>
                        <span class="muted mono" style="font-size:11px;">置信度 ${fmt(Number(item.confidence), 2)}</span>
                      </div>
                      <div class="thumb-pair">
                        ${sortedMedia.map(m => `
                          <div class="thumb-box">
                            <img src="/api/archive/media/${encodeURIComponent(m.asset_id)}" data-zoom="/api/archive/media/${encodeURIComponent(m.asset_id)}" alt="${escapeHtml(item.device_id)}">
                            <span>${m.kind === "raw_image" ? "原始图像" : "标注图像"}</span>
                          </div>`).join("") || `<span class="muted">无图像附件</span>`}
                      </div>
                    </div>
                    <div style="display:flex;flex-direction:column;gap:6px;align-items:flex-end;">
                      ${["FAILED", "ANOMALY_DETECTED", "ANOMALY_SUSPECTED"].includes(item.status) || ["ANOMALY_SUSPECTED"].includes(item.diagnostic_status)
                        ? `<button class="btn btn-sm btn-primary" data-review="${escapeHtml(item.inspection_id)}">人工复核通过</button>`
                        : `<span class="tag ok">无需复核</span>`}
                    </div>
                  </div>`;
              }).join("") : `<div class="empty-state">该任务暂无设备检测记录</div>`}
            `}
          </div>
        </section>
      </div>
    </div>`;
}

function renderSystemPage() {
  const rt = S.runtime;
  const rtState = rt?.runtime_state || "IDLE";
  const steps = rt?.steps || [];
  const modules = S.health?.modules || {};
  const sources = S.data.sources || {};
  const sceneCards = S.scenes.length ? S.scenes : (rt?.allowed_profiles || []).map(p => ({
    id: p.id, label_zh: p.label_zh, description_zh: "", supports_exploration: p.id === "zone_a_exploration", supports_inspection: p.id === "zone_c_inspection", external_ready: true, status: "ready",
  }));

  return `
    <div class="page-scroll">
      <div style="display:flex;align-items:center;justify-content:space-between;">
        <h1 style="margin:0;font-size:17px;">系统管理与运行生命周期</h1>
        <div class="btn-row">
          <select id="sys-mode">
            <option value="KINEMATIC" ${(rt?.active_mode || "KINEMATIC") === "KINEMATIC" ? "selected" : ""}>运动学仿真 (KINEMATIC)</option>
            <option value="OBSERVE_ONLY" ${rt?.active_mode === "OBSERVE_ONLY" ? "selected" : ""}>只读观察 (OBSERVE_ONLY)</option>
          </select>
          <button class="btn btn-sm" id="sys-restart" ${["READY", "ERROR"].includes(rtState) ? "" : "disabled"}>重启当前场景</button>
          <button class="btn btn-sm btn-danger" id="sys-stop" ${["READY", "ERROR"].includes(rtState) ? "" : "disabled"}>停止仿真</button>
        </div>
      </div>

      <section class="panel">
        <div class="panel-head"><h2>场景管理</h2><span class="muted" style="font-size:11px;">切换场景将安全退出上一 Gazebo 会话，历史巡检档案保持完整</span></div>
        <div class="panel-body">
          <div class="scene-grid">
            ${sceneCards.map(sc => {
              const isActive = rt?.active_profile === sc.id;
              const isCachedExternal = sc.status === "external_cached" || (sc.external_ready === false && sc.cached);
              const isExternal = sc.external_ready === false;
              return `
                <div class="scene-card ${isActive ? "active" : ""}">
                  <div style="display:flex;justify-content:space-between;align-items:center;">
                    <strong style="font-size:13.5px;">${escapeHtml(sc.label_zh || sc.id)}</strong>
                    ${isActive ? `<span class="pill ok">运行中</span>` : isCachedExternal ? `<span class="pill accent">已拉取·待接入</span>` : isExternal ? `<span class="pill warn">待拉取资源</span>` : `<span class="pill muted">可用</span>`}
                  </div>
                  <div class="muted" style="font-size:11.5px;">${escapeHtml(sc.description_zh || "标准仿真场景")}</div>
                  <div class="scene-tags">
                    ${sc.supports_inspection ? `<span class="tag ok">自动巡检</span>` : ""}
                    ${sc.supports_exploration ? `<span class="tag ok">自主探索</span>` : ""}
                    ${sc.supports_navigation ? `<span class="tag">3D 导航</span>` : ""}
                    ${sc.license ? `<span class="tag">${escapeHtml(sc.license)}</span>` : ""}
                  </div>
                  <div class="btn-row" style="margin-top:auto;">
                    ${isExternal
                      ? `<button class="btn btn-sm" data-scene-info="${escapeHtml(sc.id)}">${isCachedExternal ? "查看资源与接入说明" : "查看获取指引"}</button>`
                      : isActive
                      ? `<button class="btn btn-sm" disabled>当前场景</button>`
                      : `<button class="btn btn-sm btn-primary" data-scene-switch="${escapeHtml(sc.id)}" ${["STARTING", "SWITCHING", "STOPPING"].includes(rtState) ? "disabled" : ""}>${rtState === "READY" ? "切换至此场景" : "启动此场景"}</button>`}
                  </div>
                </div>`;
            }).join("")}
          </div>
        </div>
      </section>

      <div class="sys-grid">
        <section class="panel">
          <div class="panel-head"><h2>生命周期阶段进度</h2><span class="mono muted" style="font-size:11px;">${rt?.progress ?? 0}%</span></div>
          <div class="panel-body">
            <div class="step-list">
              ${steps.length ? steps.map(st => {
                const icon = st.status === "done" ? "✓" : st.status === "running" ? "…" : st.status === "failed" ? "✗" : "○";
                return `
                  <div class="step-row ${st.status}">
                    <span>${icon}</span>
                    <span><strong>${escapeHtml(st.label_zh || st.id)}</strong>${st.detail ? ` <span class="muted">· ${escapeHtml(st.detail)}</span>` : ""}</span>
                    <span class="mono muted">${st.elapsed_s != null ? `${st.elapsed_s}s` : ""}</span>
                  </div>`;
              }).join("") : `<div class="empty-state">尚未发起运行状态切换</div>`}
            </div>
          </div>
        </section>

        <section class="panel">
          <div class="panel-head"><h2>模块与数据源健康</h2></div>
          <div class="panel-body" style="padding:0;">
            <table class="health-table">
              <thead><tr><th>模块 / 数据源</th><th>状态</th><th>详情</th></tr></thead>
              <tbody>
                ${Object.entries(modules).map(([k, v]) => `
                  <tr>
                    <td class="mono">${escapeHtml(k)}</td>
                    <td><span class="pill ${v.status === "online" || v.status === "ready" ? "ok" : "warn"}">${escapeHtml(v.status)}</span></td>
                    <td class="muted">${escapeHtml(v.reason || "正常")}</td>
                  </tr>`).join("")}
                ${Object.entries(sources).map(([k, v]) => `
                  <tr>
                    <td class="mono">${escapeHtml(k)}</td>
                    <td><span class="pill ${v.online ? "ok" : "danger"}">${v.online ? "在线" : "离线"}</span></td>
                    <td class="muted mono">${v.online ? `延迟 ${fmt(v.age_s, 2)}s` : "无数据"}</td>
                  </tr>`).join("")}
                ${!Object.keys(modules).length && !Object.keys(sources).length ? `<tr><td colspan="3" class="empty-state">等待仿真桥接连接…</td></tr>` : ""}
              </tbody>
            </table>
          </div>
        </section>
      </div>

      <section class="panel">
        <div class="panel-head"><h2>结构化系统事件</h2><button id="diag-export" class="btn btn-sm">导出 JSON</button></div>
        <div class="panel-body"><input id="diag-search" placeholder="搜索模块、任务、级别或错误" aria-label="搜索事件"><div id="diag-events"></div></div>
      </section>
      ${errorCenter.history.length ? `
        <section class="panel">
          <div class="panel-head"><h2>最近故障记录 (${errorCenter.history.length})</h2></div>
          <div class="panel-body">
            ${errorCenter.history.slice(0, 8).map(e => `
              <div class="callout danger" style="padding:7px 10px;">
                <strong>[${escapeHtml(e.time)}] ${escapeHtml(e.title)}</strong> · ${escapeHtml(e.summary)}
              </div>`).join("")}
          </div>
        </section>` : ""}
    </div>`;
}

function renderStatusBar() {
  const b = mapEngine.layersData?.bounds_world;
  const pts = S.data.pointcloud?.count ?? 0;
  return `
    <footer class="statusbar">
      <div class="statusbar-group">
        <span>连接: ${S.online ? "SSE 在线" : "离线"}</span>
        <span>Domain: ${S.runtime?.ros_domain_id ?? "—"}</span>
        <span>点云: ${pts} pts</span>
        <span>地图: ${b ? `${(b.x_max - b.x_min).toFixed(1)}×${(b.y_max - b.y_min).toFixed(1)} m` : "未加载"}</span>
      </div>
      <div class="statusbar-group">
        <span>SkySentinel GCS v2.1</span>
        <span>KINEMATIC 仿真 · 仅本地回环</span>
      </div>
    </footer>`;
}

function render() {
  let body = "";
  if (S.page === "flight") body = `<main class="workspace">${renderMapStage({ showFlightDock: true, showLayoutSwitch: true })}${renderFlightSidebar()}</main>`;
  else if (S.page === "plan") body = `<main class="workspace">${renderMapStage({ pickMode: true })}${renderPlanSidebar()}</main>`;
  else if (S.page === "explore") body = `<main class="workspace">${renderMapStage({})}${renderExploreSidebar()}</main>`;
  else if (S.page === "inspect") body = `<main class="workspace">${renderMapStage({})}${renderInspectSidebar()}</main>`;
  else if (S.page === "archive") body = `<main class="workspace">${renderArchivePage()}</main>`;
  else if (S.page === "flight-log") body = `<main class="workspace">${flightLogPage()}</main>`;
  else body = `<main class="workspace">${renderSystemPage()}</main>`;

  app.innerHTML = `${renderHeader()}${body}${renderStatusBar()}`;
  bindEvents();
  bindFlightLog();
  if (S.page === "plan") renderWaypointRows();
  updateLiveUI();
}

function bindEvents() {
  app.querySelectorAll("[data-page]").forEach(btn => {
    btn.onclick = () => switchPage(btn.dataset.page);
  });
  byId("hdr-runtime-action")?.addEventListener("click", () => {
    if (!S.online) return;
    if (S.runtime?.runtime_state === "READY") requestRuntimeAction("STOP");
    else if (["IDLE", "ERROR"].includes(S.runtime?.runtime_state)) requestRuntimeAction("START", S.runtime?.active_profile || "zone_c_inspection", S.runtime?.active_mode || "KINEMATIC");
  });
  byId("hdr-notify")?.addEventListener("click", openNotificationModal);
  byId("sidebar-toggle")?.addEventListener("click", () => { S.sidebarCollapsed = !S.sidebarCollapsed; render(); });
  app.querySelectorAll("[data-flayout]").forEach(btn => {
    btn.onclick = () => { S.flightLayout = btn.dataset.flayout; render(); };
  });

  // 地图工具栏
  byId("map-2d")?.addEventListener("click", () => { mapEngine.view = "2D"; render(); });
  byId("map-3d")?.addEventListener("click", () => { mapEngine.view = "3D"; render(); });
  byId("map-fit")?.addEventListener("click", () => { mapEngine.fitToMapOrPose(byId("tactical-map"), S.data.motion); });
  byId("map-focus")?.addEventListener("click", () => { mapEngine.focusDrone(S.data.motion); });
  byId("toggle-safe")?.addEventListener("click", () => { mapEngine.showSafe = !mapEngine.showSafe; render(); });
  byId("toggle-unknown")?.addEventListener("click", () => { mapEngine.showUnknown = !mapEngine.showUnknown; render(); });
  byId("toggle-cloud")?.addEventListener("click", () => { mapEngine.showCloud = !mapEngine.showCloud; render(); });
  byId("map-z-select")?.addEventListener("change", e => {
    const z = Number(e.target.value);
    if (Number.isFinite(z)) {
      mapEngine.selectedZ = z;
      if (S.page === "plan") renderWaypointRows();
    }
  });

  bindMapCanvas();

  // 飞行控制
  app.querySelectorAll("[data-cmd]").forEach(btn => {
    btn.onclick = () => {
      const cmd = btn.dataset.cmd;
      const wasExecuting = S.data.motion?.motion_state === "EXECUTING_PATH";
      submitPost("/api/control/command", { command: cmd, request_id: crypto.randomUUID() }, "飞行控制", res => {
        if (res.accepted) {
          if (cmd === "HOVER") {
            S.activeRoute = null;
            errorCenter.toast(
              "已原地悬停就绪",
              "info",
              wasExecuting ? "原航线已中断，可前往「任务规划」重新规划或「自动巡检」启动任务" : "当前处于悬停待命状态，可前往「任务规划」选点飞行",
            );
          } else if (cmd === "PAUSE") {
            errorCenter.toast("航线已暂停", "warn", "点击下方「恢复」按钮可继续执行当前航线");
          } else if (cmd === "RESUME") {
            errorCenter.toast("航线已恢复执行", "ok");
          } else if (cmd === "CANCEL_PATH") {
            S.activeRoute = null;
            errorCenter.toast("航线已取消", "info");
          }
        }
      });
    };
  });
  byId("capture-frame")?.addEventListener("click", () => {
    submitPost("/api/payload/capture", { device_id: "UNASSIGNED", inspect: true }, "拍照归档", res => {
      S.lastCaptureText = res.inspection ? `已归档 · ${res.inspection.result?.diagnostic_status || "完成"}` : (res.error || "拍照失败");
      const el = byId("payload-result");
      if (el) el.textContent = S.lastCaptureText;
    });
  });
  byId("record-start")?.addEventListener("click", () => submitPost("/api/payload/record/start", {}, "开始录像", res => { if (res.recording) S.recording = true; }));
  byId("record-stop")?.addEventListener("click", () => submitPost("/api/payload/record/stop", {}, "停止录像", res => { if (!res.recording) S.recording = false; }));

  // 规划页
  byId("clear-wps")?.addEventListener("click", () => { S.waypoints = []; S.plan = null; S.failedWaypointIndex = null; renderWaypointRows(); });
  byId("add-wp")?.addEventListener("click", () => {
    const p = S.data.motion?.world_pose || { x: 15, y: 18.5, z: mapEngine.selectedZ ?? 2.055 };
    addWaypoint(p.x, p.y, mapEngine.selectedZ ?? p.z);
  });
  byId("btn-plan")?.addEventListener("click", () => runPlan({ waypoints: S.waypoints }));
  byId("btn-return")?.addEventListener("click", () => runPlan({ return_home: true }));
  byId("btn-exec")?.addEventListener("click", () => {
    if (!S.plan) return;
    const plan = S.plan;
    submitPost("/api/control/path", { plan_id: plan.plan_id }, "执行航线", res => {
      if (res.accepted) {
        S.activeRoute = { ...plan, start: S.data.motion?.world_pose, revision: res.active_revision };
        S.plan = null;
        errorCenter.toast("航线已下发", "ok", `版本号 REV ${res.active_revision}`);
      }
    });
  });

  // 探索页
  app.querySelectorAll("[data-exmode]").forEach(btn => { btn.onclick = () => { S.exploreMode = btn.dataset.exmode; render(); }; });
  byId("btn-switch-a")?.addEventListener("click", () => requestRuntimeAction("SWITCH", "zone_a_exploration", "KINEMATIC"));
  byId("ez-default")?.addEventListener("click", () => {
    S.exploreDrawTool = null;
    S.exploreZone = { type: "default", points: defaultExplorePoints(), ...validateExploreZone({ points: defaultExplorePoints() }) };
    render();
  });
  byId("ez-rect")?.addEventListener("click", () => { S.exploreDrawTool = S.exploreDrawTool === "rect" ? null : "rect"; render(); });
  byId("ez-poly")?.addEventListener("click", () => {
    S.exploreDrawTool = S.exploreDrawTool === "poly" ? null : "poly";
    if (S.exploreDrawTool === "poly") S.exploreZone = { type: "poly", points: [], valid: false, reason: "请在地图上依次点击至少 3 个顶点" };
    render();
  });
  byId("ez-clear")?.addEventListener("click", () => {
    S.exploreDrawTool = null;
    S.exploreZone = { type: "none", points: [], valid: true, reason: "已清除自定义区域，将使用默认边界" };
    render();
  });
  byId("btn-explore-start")?.addEventListener("click", () => {
    submitPost("/api/control/exploration", { command: "START", request_id: crypto.randomUUID() }, "启动探索");
  });
  byId("btn-explore-cancel")?.addEventListener("click", () => {
    submitPost("/api/control/exploration", { command: "CANCEL", request_id: crypto.randomUUID() }, "取消探索");
  });

  // 巡检页
  app.querySelectorAll("[data-target]").forEach(cb => {
    cb.onchange = () => {
      if (cb.checked) S.selectedTargets.add(cb.dataset.target);
      else S.selectedTargets.delete(cb.dataset.target);
      render();
    };
  });
  app.querySelectorAll("[data-cap-target]").forEach(btn => {
    btn.onclick = () => submitPost("/api/payload/capture", { device_id: btn.dataset.capTarget, inspect: true }, "设备拍照识别", res => {
      errorCenter.toast("拍照识别已返回", res.inspection ? "ok" : "warn", `${btn.dataset.capTarget} · ${res.inspection?.result?.diagnostic_status || res.error || "完成"}`);
    });
  });
  byId("insp-goto-plan")?.addEventListener("click", () => { S.page = "plan"; render(); });
  app.querySelectorAll("[data-del-insp-wp]").forEach(btn => {
    btn.onclick = () => {
      S.waypoints.splice(Number(btn.dataset.delInspWp), 1);
      render();
    };
  });
  byId("ms-start")?.addEventListener("click", () => {
    if (S.targets.length) {
      if (!S.selectedTargets.size) {
        errorCenter.report("unknown or repeated target ID", { context: "启动巡检任务" });
        return;
      }
      submitPost("/api/control/mission", { command: "START", request_id: crypto.randomUUID(), target_ids: [...S.selectedTargets] }, "启动巡检任务");
    } else {
      if (!S.waypoints.length) {
        errorCenter.report("custom_targets must contain 1..64 points", { context: "启动巡检任务" });
        return;
      }
      const custom_targets = S.waypoints.map((w, i) => ({
        device_id: `PT${i + 1}`,
        device_type: "waypoint",
        x: Number(w.x),
        y: Number(w.y),
        z: Number(w.z),
        yaw: Number(w.yaw || 0),
      }));
      submitPost("/api/control/mission", { command: "START", request_id: crypto.randomUUID(), custom_targets }, "启动巡检任务");
    }
  });
  byId("ms-pause")?.addEventListener("click", () => submitPost("/api/control/mission", { command: "PAUSE", request_id: crypto.randomUUID() }, "暂停任务"));
  byId("ms-resume")?.addEventListener("click", () => submitPost("/api/control/mission", { command: "RESUME", request_id: crypto.randomUUID() }, "恢复任务"));
  byId("ms-cancel")?.addEventListener("click", () => submitPost("/api/control/mission", { command: "CANCEL", request_id: crypto.randomUUID() }, "取消任务"));

  // 档案页
  byId("archive-filter")?.addEventListener("change", e => { S.missionFilter = e.target.value; render(); });
  byId("archive-refresh")?.addEventListener("click", loadArchive);
  app.querySelectorAll("[data-open-mission]").forEach(el => { el.onclick = () => loadMissionDetail(el.dataset.openMission); });
  byId("gen-report")?.addEventListener("click", () => {
    if (!S.selectedMissionId) return;
    submitPost("/api/archive/report", { mission_id: S.selectedMissionId }, "生成巡检报告", res => {
      const links = byId("report-links");
      if (links && res.html_url) {
        links.innerHTML = `报告已生成：<a href="${res.html_url}" target="_blank" style="color:var(--accent)">打开 HTML 报告</a> · <a href="${res.json_url}" target="_blank" style="color:var(--accent)">下载 JSON 数据</a>`;
      }
      errorCenter.toast("巡检报告已生成", "ok");
    });
  });
  app.querySelectorAll("[data-review]").forEach(btn => {
    btn.onclick = () => submitPost("/api/archive/review", { inspection_id: btn.dataset.review, reviewer: "operator", decision: "ACCEPT", comment: "地面站人工复核通过" }, "人工复核", () => {
      errorCenter.toast("人工复核已提交", "ok");
      loadMissionDetail(S.selectedMissionId);
    });
  });
  app.querySelectorAll("[data-zoom]").forEach(img => {
    img.onclick = () => {
      const root = byId("modal-root");
      root.hidden = false;
      root.innerHTML = `<div class="modal-backdrop" id="lb-close"></div><img class="lightbox-img" src="${img.dataset.zoom}" style="position:relative;z-index:2;cursor:zoom-out;">`;
      root.onclick = () => { root.hidden = true; root.innerHTML = ""; };
    };
  });

  // 系统管理页
  if (byId("diag-search")) {
    byId("diag-search").value = S.diagnosticSearch;
    byId("diag-search").oninput = e => { S.diagnosticSearch = e.target.value; renderDiagnosticEvents(); };
    byId("diag-export").onclick = () => {
      const url = URL.createObjectURL(new Blob([JSON.stringify(filteredDiagnosticEvents(), null, 2)], {type:"application/json"}));
      const link = document.createElement("a"); link.href=url;link.download="diagnostic-events.json";link.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
    };
    renderDiagnosticEvents();
  }
  byId("sys-restart")?.addEventListener("click", () => requestRuntimeAction("RESTART"));
  byId("sys-stop")?.addEventListener("click", () => requestRuntimeAction("STOP"));
  app.querySelectorAll("[data-scene-switch]").forEach(btn => {
    btn.onclick = () => {
      const id = btn.dataset.sceneSwitch;
      const mode = byId("sys-mode")?.value || S.runtime?.active_mode || "KINEMATIC";
      const act = S.runtime?.runtime_state === "READY" ? "SWITCH" : "START";
      requestRuntimeAction(act, id, mode);
    };
  });
  app.querySelectorAll("[data-scene-info]").forEach(btn => {
    btn.onclick = () => {
      const sc = S.scenes.find(s => s.id === btn.dataset.sceneInfo);
      const isCached = Boolean(sc?.cached);
      errorCenter.confirm({
        title: `${sc?.label_zh || btn.dataset.sceneInfo} · 外部场景资源`,
        body: isCached
          ? "该开源静态场景资源已拉取至本地缓存目录（.cache/external_worlds/），但尚未绑定 SkySentinel 地图与 KINEMATIC 启动适配器，因此暂不可直接一键切换。"
          : "该开源场景体积较大，按仓库规范不直接提交至 Git 主分支，需通过脚本按需拉取至本地缓存目录。",
        consequences: isCached
          ? [
              `缓存目录: .cache/external_worlds/${sc?.id || ""}`,
              `World 文件: ${sc?.world_entry || "见 config/external_worlds/manifest.json"}`,
              `Models 目录: ${sc?.models_dir || "见 manifest.json"}`,
              `开源许可: ${sc?.license || "详见外部仓库 LICENSE"}`,
            ]
          : [
              `来源仓库: ${sc?.source_url || "见 config/external_worlds/manifest.json"}`,
              `开源许可: ${sc?.license || "详见外部仓库 LICENSE"}`,
              `拉取命令: ./scripts/fetch_external_world.sh ${sc?.id || ""}`,
            ],
        confirmLabel: "知道了",
      });
    };
  });
}

function openNotificationModal() {
  const root = byId("modal-root");
  if (!root) return;
  const items = errorCenter.history || [];
  root.hidden = false;
  root.onclick = null;
  root.innerHTML = `
    <div class="modal-backdrop" id="notif-close-bg"></div>
    <div class="modal-card" role="dialog" aria-modal="true" aria-label="通知与故障记录">
      <div class="modal-head">
        <h3>通知中心 (${items.length})</h3>
        <div class="btn-row">
          ${items.length ? `<button class="btn btn-sm btn-ghost" id="notif-clear">清空</button>` : ""}
          <button class="icon-btn" id="notif-close" aria-label="关闭">×</button>
        </div>
      </div>
      <div class="modal-body" style="max-height:55vh;overflow-y:auto;">
        ${items.length ? items.map(e => `
          <div class="callout danger" style="padding:8px 10px;">
            <div style="display:flex;justify-content:space-between;gap:8px;">
              <strong>${escapeHtml(e.title)}</strong>
              <span class="mono muted" style="font-size:10.5px;">${escapeHtml(e.time)}</span>
            </div>
            <div class="muted" style="font-size:11.5px;margin-top:3px;">${escapeHtml(e.summary)}</div>
          </div>`).join("") : `<div class="empty-state">当前无异常或故障通知</div>`}
      </div>
    </div>`;
  const close = () => { root.hidden = true; root.innerHTML = ""; };
  byId("notif-close")?.addEventListener("click", close);
  byId("notif-close-bg")?.addEventListener("click", close);
  byId("notif-clear")?.addEventListener("click", () => {
    errorCenter.history = [];
    close();
    render();
  });
}

function bindMapCanvas() {
  const canvas = byId("tactical-map");
  if (!canvas) return;
  let moved = false;
  canvas.onwheel = e => {
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.15 : 0.87;
    mapEngine.scale = Math.max(8, Math.min(180, mapEngine.scale * factor));
  };
  canvas.onmousedown = e => {
    const rect = canvas.getBoundingClientRect();
    const px = e.clientX - rect.left, py = e.clientY - rect.top;
    const tf = mapEngine.getTransform(canvas, S.data.motion);
    const [wx, wy] = tf.unproject(px, py);
    moved = false;

    if (S.page === "explore" && S.exploreDrawTool === "rect" && mapEngine.view === "2D") {
      S.rectStart = { x: wx, y: wy };
      return;
    }
    // 命中已有航点 -> 拖拽
    if (S.page === "plan" && mapEngine.view === "2D") {
      const hit = S.waypoints.findIndex(wp => {
        const [hx, hy] = tf.project(wp.x, wp.y, wp.z);
        return Math.hypot(hx - px, hy - py) <= 12;
      });
      if (hit >= 0) { S.dragWpIndex = hit; return; }
    }
    S.panStart = { px, py, cx: mapEngine.center.x, cy: mapEngine.center.y, yaw: mapEngine.yaw3d, pitch: mapEngine.pitch3d };
    canvas.classList.add("dragging");
  };
  canvas.onmousemove = e => {
    const rect = canvas.getBoundingClientRect();
    const px = e.clientX - rect.left, py = e.clientY - rect.top;
    const tf = mapEngine.getTransform(canvas, S.data.motion);
    const [wx, wy] = tf.unproject(px, py);
    S.cursorWorld = { x: wx, y: wy };
    const readout = byId("cursor-readout");
    if (readout) {
      const chk = mapEngine.validatePoint({ x: wx, y: wy, z: mapEngine.selectedZ ?? 2.055 });
      readout.textContent = `世界坐标 X:${wx.toFixed(2)} Y:${wy.toFixed(2)} · ${chk.label}`;
    }

    if (S.rectStart) {
      moved = true;
      const a = S.rectStart;
      const pts = [{ x: a.x, y: a.y }, { x: wx, y: a.y }, { x: wx, y: wy }, { x: a.x, y: wy }];
      S.exploreZone = { type: "rect", points: pts, ...validateExploreZone({ points: pts }) };
      const st = byId("ez-status");
      if (st) { st.textContent = S.exploreZone.reason; st.className = `callout ${S.exploreZone.valid ? "" : "danger"}`; }
      return;
    }
    if (S.dragWpIndex >= 0) {
      moved = true;
      const wp = S.waypoints[S.dragWpIndex];
      wp.x = Number(wx.toFixed(2));
      wp.y = Number(wy.toFixed(2));
      S.plan = null;
      S.failedWaypointIndex = null;
      renderWaypointRows();
      return;
    }
    if (S.panStart) {
      const dx = px - S.panStart.px, dy = py - S.panStart.py;
      if (Math.hypot(dx, dy) > 3) moved = true;
      if (mapEngine.view === "2D") {
        mapEngine.center = { x: S.panStart.cx - dx / mapEngine.scale, y: S.panStart.cy + dy / mapEngine.scale };
      } else {
        mapEngine.yaw3d = S.panStart.yaw + dx * 0.008;
        mapEngine.pitch3d = Math.max(0.18, Math.min(1.4, S.panStart.pitch + dy * 0.006));
      }
    }
  };
  const endDrag = () => {
    S.dragWpIndex = -1;
    S.panStart = null;
    if (S.rectStart) {
      S.rectStart = null;
      S.exploreDrawTool = null;
      render();
    }
    canvas.classList.remove("dragging");
  };
  canvas.onmouseup = endDrag;
  canvas.onmouseleave = endDrag;
  canvas.onclick = e => {
    if (moved || mapEngine.view !== "2D") return;
    const rect = canvas.getBoundingClientRect();
    const tf = mapEngine.getTransform(canvas, S.data.motion);
    const [wx, wy] = tf.unproject(e.clientX - rect.left, e.clientY - rect.top);
    if (S.page === "plan") {
      addWaypoint(wx, wy, mapEngine.selectedZ ?? S.data.motion?.world_pose?.z ?? 2.055);
    } else if (S.page === "explore" && S.exploreDrawTool === "poly") {
      const pts = [...(S.exploreZone.points || []), { x: Number(wx.toFixed(2)), y: Number(wy.toFixed(2)) }];
      S.exploreZone = { type: "poly", points: pts, ...validateExploreZone({ points: pts }) };
      const st = byId("ez-status");
      if (st) { st.textContent = S.exploreZone.reason; st.className = `callout ${S.exploreZone.valid ? "" : "danger"}`; }
    }
  };
}

function addWaypoint(x, y, z) {
  if (S.waypoints.length >= 12) {
    errorCenter.toast("航点已达上限", "warn", "单次规划最多支持 12 个航点");
    return;
  }
  S.waypoints.push({ x: Number(x.toFixed(2)), y: Number(y.toFixed(2)), z: Number(z.toFixed(2)), yaw: 0 });
  S.plan = null;
  S.failedWaypointIndex = null;
  renderWaypointRows();
}

function renderWaypointRows() {
  const box = byId("wp-rows");
  if (!box) return;
  if (!S.waypoints.length) {
    box.innerHTML = `<div class="empty-state" style="padding:12px 0;">暂未添加航点，请在左侧地图绿色可通行区点击选点。</div>`;
    return;
  }
  box.innerHTML = S.waypoints.map((wp, i) => {
    const chk = mapEngine.validatePoint(wp);
    const bad = S.failedWaypointIndex === i + 1 || !chk.ok;
    return `
      <div class="wp-grid-row ${bad ? "invalid" : ""}">
        <span class="wp-tag ${bad ? "bad" : ""}">WP${i + 1}</span>
        <input type="number" step="0.1" value="${wp.x}" data-wp="${i}" data-axis="x">
        <input type="number" step="0.1" value="${wp.y}" data-wp="${i}" data-axis="y">
        <input type="number" step="0.1" value="${wp.z}" data-wp="${i}" data-axis="z">
        <input type="number" step="0.1" value="${wp.yaw}" data-wp="${i}" data-axis="yaw">
        <div class="wp-ops">
          <button class="wp-mini-btn" data-wp-up="${i}" ${i === 0 ? "disabled" : ""} title="上移">↑</button>
          <button class="wp-mini-btn" data-wp-del="${i}" title="删除">×</button>
        </div>
        <div class="wp-hint ${chk.ok ? "ok" : "bad"}">${chk.ok ? "✓" : "⚠"} ${escapeHtml(chk.label)}</div>
      </div>`;
  }).join("");
  box.querySelectorAll("input[data-wp]").forEach(inp => {
    inp.onchange = () => {
      const i = Number(inp.dataset.wp);
      S.waypoints[i][inp.dataset.axis] = Number(inp.value);
      S.plan = null;
      S.failedWaypointIndex = null;
      renderWaypointRows();
    };
  });
  box.querySelectorAll("[data-wp-up]").forEach(btn => {
    btn.onclick = () => {
      const i = Number(btn.dataset.wpUp);
      if (i > 0) [S.waypoints[i - 1], S.waypoints[i]] = [S.waypoints[i], S.waypoints[i - 1]];
      S.plan = null; renderWaypointRows();
    };
  });
  box.querySelectorAll("[data-wp-del]").forEach(btn => {
    btn.onclick = () => {
      S.waypoints.splice(Number(btn.dataset.wpDel), 1);
      S.plan = null; S.failedWaypointIndex = null; renderWaypointRows();
    };
  });
}

function renderMapHeightSelector() {
  const sel = byId("map-z-select");
  if (!sel || !mapEngine.layersData?.layers?.length) return;
  const activeZ = mapEngine.activeLayer()?.z_world;
  sel.innerHTML = mapEngine.layersData.layers
    .map(l => `<option value="${l.z_world}" ${Math.abs(l.z_world - activeZ) < 0.02 ? "selected" : ""}>${l.z_world.toFixed(2)} m</option>`)
    .join("");
}

async function runPlan(payload) {
  S.failedWaypointIndex = null;
  S.plan = null;
  S.lastActionRetry = () => runPlan(payload);
  await submitPost("/api/plan/path", payload, "路径规划", res => {
    const fb = byId("plan-feedback");
    if (res.feasible) {
      S.plan = res;
      if (fb) fb.innerHTML = `<div class="callout ok"><strong>规划成功</strong> · ${res.waypoints.length} 个采样点 · 长度 ${fmt(res.length_m)} m · 最小净空 ${fmt(res.min_clearance_m)} m</div>`;
      errorCenter.toast("路径规划成功", "ok", "可点击“确认执行”下发航线");
    } else {
      S.failedWaypointIndex = res.failed_waypoint || null;
      const errMsg = res.message || res.error || "no layered route";
      errorCenter.report(errMsg, { context: res.failed_waypoint ? `航点 WP${res.failed_waypoint} 规划` : "路径规划" });
      if (fb) fb.innerHTML = `<div class="callout danger"><strong>规划失败</strong>${res.failed_waypoint ? `（WP${res.failed_waypoint}）` : ""} · 请根据弹窗提示调整航点至绿色区域后重试。</div>`;
      renderWaypointRows();
    }
  }, { suppressErrorModal: true });
}

async function requestRuntimeAction(action, profile = null, mode = null) {
  const labels = { START: "启动仿真", STOP: "停止仿真", SWITCH: "切换场景", RESTART: "重启仿真" };
  if (action !== "START") {
    const consequences = action === "STOP"
      ? ["终止当前 Gazebo 与 ROS 2 仿真会话", "清除当前实时点云与未执行预览航线", "保留所有已归档巡检记录、图像与报告"]
      : action === "RESTART"
      ? ["安全停止并重新启动当前场景", "清除实时轨迹与预览航线", "历史巡检档案不受影响"]
      : [`关闭当前场景并切换至「${S.scenes.find(s => s.id === profile)?.label_zh || profile}」`, "重新加载对应地图与节点，约需 20–45 秒", "切换期间历史巡检档案仍可正常访问"];
    if (S.runtime?.has_active_task) consequences.unshift("当前有活动巡检任务，操作将中断任务");
    if (S.runtime?.has_active_recording) consequences.unshift("当前正在录像，操作将停止录像");
    const ok = await errorCenter.confirm({
      title: `确认${labels[action]}？`,
      body: `执行「${labels[action]}」后后台将按阶段反馈真实进度，期间请勿关闭终端。`,
      consequences,
      confirmLabel: labels[action],
      danger: action === "STOP",
    });
    if (!ok) return;
  }
  const payload = { action, request_id: crypto.randomUUID() };
  if (action === "START" || action === "SWITCH") {
    payload.profile = profile || S.runtime?.active_profile || "zone_c_inspection";
    payload.mode = mode || S.runtime?.active_mode || "KINEMATIC";
  }
  S.lastActionRetry = () => requestRuntimeAction(action, profile, mode);
  submitPost("/api/runtime/control", payload, labels[action], () => {
    errorCenter.toast(`已接受${labels[action]}`, "info", "正在实时同步阶段进度…");
    refreshRuntime();
  });
}

async function submitPost(url, data, context = "", onResult = null, { suppressErrorModal = false } = {}) {
  if (S.busy) return;
  S.busy = true;
  updateLiveUI();
  try {
    const resp = await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(data),
      signal: AbortSignal.timeout(30000),
    });
    const res = await resp.json().catch(() => ({}));
    if (!resp.ok) {
      if (!suppressErrorModal) errorCenter.report(res.error || res.message || `HTTP ${resp.status}`, { context });
      onResult?.(res, resp.status);
    } else {
      onResult?.(res, resp.status);
    }
  } catch (err) {
    errorCenter.report(err?.message || "NetworkError", { context });
  } finally {
    S.busy = false;
    updateLiveUI();
  }
}

async function loadArchive() {
  try {
    const r = await fetch("/api/archive/missions", { signal: AbortSignal.timeout(2500) });
    if (r.ok) {
      S.missions = (await r.json()).missions || [];
      if (S.page === "archive") render();
    }
  } catch (err) {
    errorCenter.report(err?.message || "archive_unavailable", { context: "加载巡检档案" });
  }
}

async function loadMissionDetail(id) {
  S.selectedMissionId = id;
  try {
    const r = await fetch(`/api/archive/mission/${encodeURIComponent(id)}`, { signal: AbortSignal.timeout(3000) });
    if (r.ok) {
      S.selectedMission = await r.json();
      render();
    }
  } catch (err) {
    errorCenter.report(err?.message || "archive_unavailable", { context: "加载任务详情" });
  }
}

function updateLiveUI() {
  const rt = S.runtime;
  const rtState = !S.online ? "OFFLINE" : (rt?.runtime_state || "IDLE");
  const meta = RUNTIME_META[rtState] || RUNTIME_META.IDLE;
  const pill = byId("rt-pill");
  if (pill) { pill.className = `pill ${meta.tone}`; pill.innerHTML = `<span class="dot"></span>${meta.label}`; }
  if (byId("rt-scene")) byId("rt-scene").textContent = S.online ? (S.scenes.find(s=>s.id===rt?.active_profile)?.label_zh || rt?.active_profile || "未启动") : "N/A";
  if (byId("rt-mode")) byId("rt-mode").textContent = ({OBSERVE_ONLY:"只读观察", KINEMATIC:"运动学仿真", SITL_CONTROL:"PX4 SITL"})[S.online ? rt?.active_mode : null] || "N/A";
  const runtimeButton = byId("hdr-runtime-action");
  if (runtimeButton) {
    const canStart = ["IDLE", "ERROR"].includes(rtState);
    runtimeButton.disabled = !S.online || (!canStart && rtState !== "READY");
    runtimeButton.className = `btn btn-sm ${canStart ? "btn-primary" : rtState === "READY" ? "btn-danger" : ""}`;
    runtimeButton.textContent = canStart ? "启动仿真" : rtState === "READY" ? "停止仿真" : meta.label;
  }

  // 顶部生命周期进度横幅
  const banner = byId("rt-banner");
  if (banner) {
    const trans = ["STARTING", "SWITCHING", "STOPPING"].includes(rtState);
    const isErr = rtState === "ERROR";
    banner.hidden = !trans && !isErr;
    banner.className = `rt-banner ${isErr ? "error" : ""}`;
    if (trans) {
      const waitTxt = (rt?.waiting_for || []).length ? ` · 等待: ${rt.waiting_for.slice(0, 3).join("、")}${rt.waiting_for.length > 3 ? "…" : ""}` : "";
      const elapsedTxt = rt?.elapsed_s != null ? ` (${rt.elapsed_s}s)` : "";
      banner.innerHTML = `
        <div class="rt-banner-text">
          <span class="pill ${meta.tone}">${meta.label}</span>
          <strong>${escapeHtml(rt?.step_label_zh || rt?.step || "处理中")}</strong>
          <span class="muted">${escapeHtml(rt?.step_detail || "")}${escapeHtml(waitTxt)}${elapsedTxt}</span>
        </div>
        <div class="rt-progress-wrap"><div class="rt-progress-fill" style="width:${rt?.progress ?? 0}%"></div></div>
        <span class="mono" style="width:38px;text-align:right;">${rt?.progress ?? 0}%</span>`;
    } else if (isErr) {
      banner.innerHTML = `<div class="rt-banner-text"><span class="pill danger">异常</span><span>${escapeHtml(rt?.error || "运行状态异常，请前往系统管理排查")}</span></div><button class="btn btn-sm" id="banner-sys">系统管理</button>`;
      byId("banner-sys")?.addEventListener("click", () => switchPage("system"));
    }
  }

  // 飞行遥测
  const m = S.online ? S.data.motion : null;
  if (byId("m-x")) {
    byId("m-x").textContent = fmt(m?.world_pose?.x);
    byId("m-y").textContent = fmt(m?.world_pose?.y);
    byId("m-z").textContent = fmt(m?.world_pose?.z);
    const spd = m?.horizontal_speed ?? NaN;
    byId("m-spd").textContent = fmt(spd);
    byId('drone-mode').textContent = '运动模式: ' + (m?.backend_mode || 'N/A');
    for (const key of ['roll','pitch','yaw']) byId('m-'+key).textContent = fmt(m?.attitude?.[key] == null ? NaN : m.attitude[key]*180/Math.PI,1);
    byId('m-vz').textContent = fmt(m?.velocity?.z);
    byId('m-velocity').textContent = m?.velocity ? ['x','y','z'].map(k=>fmt(m.velocity[k])).join(' / ') : 'N/A';
    byId('m-run-time').textContent = fmt(S.online && m && S.data.gateway?.started_at ? Date.now()/1000-S.data.gateway.started_at : null,0);
    const imu = S.online ? S.data.imu?.angular_velocity : null;
    byId('m-rates').textContent = imu ? ['x','y','z'].map(k=>fmt(imu[k],2)).join(' / ') : 'N/A';
    byId('m-age').textContent = fmt(S.online && S.data.sources?.motion?.age_s != null ? S.data.sources.motion.age_s*1000 : NaN,0);
    byId('m-power').textContent = m?.backend_mode==='SITL_CONTROL' ? 'N/A / '+(m.armed?'ARMED':'DISARMED') : 'N/A';
    byId('m-hz').textContent = fmt(S.online && S.data.sources?.motion?.online ? S.data.sources.motion.receive_hz : null,1);
    byId('m-loc').textContent = S.online && S.data.sources?.odom?.online ? '在线' : 'N/A';
    drawHorizon(byId('attitude-horizon'),m?.attitude);
    byId("m-map").textContent = (mapEngine.layersData?.map_version || S.data.map_slice?.map_version || "").slice(0, 8) || "—";
    byId("m-wp").textContent = m ? `${m.active_waypoint_index}/${m.total_waypoints || 0}` : "—";
    const mp = byId("motion-state-pill");
    if (mp) {
      mp.textContent = m?.motion_state || "离线";
      mp.className = `pill ${m?.health_ok ? "ok" : "muted"}`;
    }
    if (byId("drone-yaw")) {
      const q = m?.orientation;
      const yawDeg = q ? (Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * 180 / Math.PI) : NaN;
      byId("drone-yaw").textContent = `航向: ${Number.isFinite(yawDeg) ? yawDeg.toFixed(1) + "°" : "—"}`;
    }
    if (byId("drone-goal-status")) byId("drone-goal-status").textContent = `状态: ${m?.goal_status || "—"}`;
    const guide = byId("motion-guide");
    if (guide) {
      if (m?.motion_state === "PAUSED") {
        guide.textContent = "航线已暂停：点击底部「恢复」可继续原航线，或点击「取消航线」退出。";
      } else if (m?.motion_state === "EXECUTING_PATH") {
        guide.textContent = "正在执行航线：点「暂停」可稍后恢复；点「悬停」将直接中断航线并原地待命。";
      } else {
        guide.textContent = "当前处于悬停就绪（READY_HOVER）：可前往「任务规划」选点飞行或「自动巡检」启动任务（无垂直起降台时起飞/降落锁定）。";
      }
    }
  }

  // 按钮状态门控
  const ready = S.online && rtState === "READY" && S.data.gateway?.mode === "KINEMATIC" && m?.health_ok && !S.busy;
  app.querySelectorAll("[data-cmd]").forEach(btn => {
    const cmd = btn.dataset.cmd;
    const allowed = {
      TAKEOFF: ["LANDED"], LAND: ["READY_HOVER"], PAUSE: ["EXECUTING_PATH"], RESUME: ["PAUSED"], CANCEL_PATH: ["EXECUTING_PATH", "PAUSED"],
    }[cmd];
    btn.disabled = !ready || Boolean(allowed && !allowed.includes(m?.motion_state)) || (["TAKEOFF", "LAND"].includes(cmd) && !S.data.gateway?.vertical_pad);
  });
  if (byId("btn-plan")) byId("btn-plan").disabled = !ready || m?.motion_state !== "READY_HOVER" || !S.waypoints.length;
  if (byId("btn-return")) byId("btn-return").disabled = !ready || m?.motion_state !== "READY_HOVER" || !S.data.gateway?.return_home_available;
  if (byId("btn-exec")) byId("btn-exec").disabled = !ready || !S.plan;
  if (byId("record-start")) byId("record-start").disabled = !ready || S.recording;
  if (byId("record-stop")) byId("record-stop").disabled = !ready || !S.recording;
  if (byId("btn-explore-start")) byId("btn-explore-start").disabled = !ready || !EXPLORE_PROFILES.has(S.runtime?.active_profile);
  if (byId("btn-explore-cancel")) byId("btn-explore-cancel").disabled = !ready || !EXPLORE_PROFILES.has(S.runtime?.active_profile);
  // 实时刷新自主探索进度与结果（避免仅在切换标签页时渲染一次）
  if (byId("explore-cov-val")) {
    const exp = S.data.exploration || {};
    const hoObj = S.data.map_handover || {};
    const ho = hoObj.state || "未开始";
    const hoLabelMap = {
      WAITING_FOR_EXPLORATION: "等待探索结束",
      PROBING: "正在探测安全交接点",
      RELEASING: "正在释放控制权",
      WAITING_FOR_HOVER: "等待悬停交接",
      CAPTURING: "正在保存地图快照",
      READY: "交接成功 · 可规划",
      FAILED: "交接失败",
    };
    byId("explore-cov-val").textContent = exp.coverage?.coverage_ratio != null ? `${(exp.coverage.coverage_ratio * 100).toFixed(1)}%` : "—";
    if (byId("explore-area-val")) {
      byId("explore-area-val").textContent = (exp.coverage?.covered_area_m2 != null && exp.coverage?.total_box_area_m2 != null)
        ? `${exp.coverage.covered_area_m2.toFixed(1)} / ${exp.coverage.total_box_area_m2.toFixed(0)} m²` : "—";
    }
    if (byId("explore-dist-val")) {
      byId("explore-dist-val").textContent = exp.coverage?.path_length_m != null ? `${exp.coverage.path_length_m.toFixed(1)} m` : "—";
    }
    if (byId("explore-ho-val")) {
      byId("explore-ho-val").textContent = hoLabelMap[ho] || ho;
    }
    const callout = byId("explore-result-callout");
    if (callout) {
      const termReason = exp.termination_reason || "";
      const termMap = {
        COVERAGE_TARGET_REACHED: ["ok", "探索已完成（达到覆盖率目标）"],
        NO_FRONTIER_IDLE: ["ok", "探索已完成（无剩余前沿）"],
        PLANNING_STALL: ["warn", "探索已停止（规划停滞/原地循环）"],
        MAX_DURATION_REACHED: ["warn", "探索已停止（达到最大时长）"],
        CANCELLED_BY_GCS: ["warn", "探索已手动取消"],
        SAFETY_VIOLATION: ["danger", "探索已中止（安全隔离异常）"],
      };
      const [tone, title] = exp.terminated
        ? (termMap[termReason] || ["warn", `探索已结束（${termReason || "未知原因"}）`])
        : exp.triggered ? ["", "自主探索运行中…"] : ["", "尚未启动自主探索"];
      callout.className = `callout ${tone}`;
      callout.innerHTML = `<strong>${escapeHtml(title)}</strong>${exp.termination_detail ? `<br><span class="muted">${escapeHtml(exp.termination_detail)}</span>` : ""}`;
    }
  }
  if (byId("ms-start")) {
    const canStart = S.targets.length
      ? S.selectedTargets.size > 0
      : (S.data.map_handover?.state === "READY" && S.waypoints.length > 0);
    byId("ms-start").disabled = !ready || !canStart;
  }
}

function drawHorizon(canvas, attitude) {
  const ctx=canvas.getContext('2d'), w=canvas.width, h=canvas.height;
  ctx.clearRect(0,0,w,h);ctx.fillStyle='#101923';ctx.fillRect(0,0,w,h);
  if(!attitude || !Number.isFinite(attitude.roll) || !Number.isFinite(attitude.pitch)) {ctx.fillStyle='#a5b5c3';ctx.fillText('N/A',w/2-10,h/2);return;}
  ctx.save();ctx.translate(w/2,h/2);ctx.rotate(-attitude.roll);ctx.translate(0,attitude.pitch*75);
  ctx.fillStyle='#385c79';ctx.fillRect(-w,-h*3,w*2,h*3);ctx.fillStyle='#795f46';ctx.fillRect(-w,0,w*2,h*3);
  ctx.strokeStyle='#e6edf5';ctx.beginPath();ctx.moveTo(-w,0);ctx.lineTo(w,0);ctx.stroke();ctx.restore();
  ctx.strokeStyle='#e59a28';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(w/2-24,h/2);ctx.lineTo(w/2-7,h/2);ctx.moveTo(w/2+7,h/2);ctx.lineTo(w/2+24,h/2);ctx.stroke();
}

// 动画帧渲染地图与 3D 无人机小窗
function animLoop() {
  const mapCanvas = byId("tactical-map");
  if (mapCanvas) mapEngine.draw(mapCanvas, { ...S, exploreBounds: S.page === "explore" ? getExploreBounds() : null });
  const dp = byId("drone-preview");
  if (dp) {
    const ctx = dp.getContext("2d");
    ctx.clearRect(0, 0, dp.width, dp.height);
    const m = S.online ? S.data.motion : null;
    const q = m?.orientation;
    const yaw = q ? Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) : 0;
    if (q) drawIrisModel(ctx, dp.width / 2, dp.height / 2 + 4, 82, yaw, m.attitude?.pitch || 0, m.attitude?.roll || 0, mapEngine.irisMesh, 0, 0.58);
  }
  requestAnimationFrame(animLoop);
}
requestAnimationFrame(animLoop);

// 相机轮询（同步绘制侧栏小窗与主视图分屏/画中画相机）
async function cameraTick() {
  const canvas = byId("rgb-frame");
  const stageCanvas = byId("rgb-frame-stage");
  const pill = byId("cam-status-pill");
  if ((canvas || stageCanvas) && S.online && S.data.camera?.available) {
    try {
      const r = await fetch("/api/camera/frame", { signal: AbortSignal.timeout(1500) });
      if (!r.ok) throw Error("frame unavailable");
      const w = +r.headers.get("X-Image-width"), h = +r.headers.get("X-Image-height"), step = +r.headers.get("X-Image-step");
      const bgr = r.headers.get("X-Image-encoding") === "bgr8";
      const pixels = new Uint8Array(await r.arrayBuffer());
      const rgba = new Uint8ClampedArray(w * h * 4);
      for (let row = 0; row < h; row++) {
        for (let col = 0; col < w; col++) {
          const src = row * step + col * 3, dst = (row * w + col) * 4;
          rgba[dst] = pixels[src + (bgr ? 2 : 0)]; rgba[dst + 1] = pixels[src + 1]; rgba[dst + 2] = pixels[src + (bgr ? 0 : 2)]; rgba[dst + 3] = 255;
        }
      }
      const img = new ImageData(rgba, w, h);
      if (canvas) {
        if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
        canvas.getContext("2d").putImageData(img, 0, 0);
        canvas.hidden = false;
        if (byId("camera-empty")) byId("camera-empty").hidden = true;
        if (byId("cam-res")) { byId("cam-res").hidden = false; byId("cam-res").textContent = `${w}×${h}`; }
      }
      if (stageCanvas) {
        if (stageCanvas.width !== w || stageCanvas.height !== h) { stageCanvas.width = w; stageCanvas.height = h; }
        stageCanvas.getContext("2d").putImageData(img, 0, 0);
        stageCanvas.hidden = false;
        if (byId("camera-empty-stage")) byId("camera-empty-stage").hidden = true;
        if (byId("cam-res-stage")) { byId("cam-res-stage").hidden = false; byId("cam-res-stage").textContent = `${w}×${h}`; }
      }
      if (pill) { pill.className = "pill ok"; pill.textContent = "在线"; }
    } catch {
      if (canvas) canvas.hidden = true;
      if (byId("camera-empty")) byId("camera-empty").hidden = false;
      if (stageCanvas) stageCanvas.hidden = true;
      if (byId("camera-empty-stage")) byId("camera-empty-stage").hidden = false;
      if (pill) { pill.className = "pill muted"; pill.textContent = "离线"; }
    }
  } else if (pill) {
    pill.className = "pill muted"; pill.textContent = "离线";
  }
  setTimeout(cameraTick, 250);
}
cameraTick();

async function refreshRuntime() {
  try {
    const r = await fetch("/api/runtime/status", { signal: AbortSignal.timeout(1500) });
    if (r.ok) applyRuntime(await r.json());
  } catch { /* ignore */ }
}

function applyRuntime(rt) {
  if (!rt) return;
  const prevState = S.prevRuntimeState;
  const prevSession = S.runtimeSessionId;
  const prevProfile = S.prevProfile;
  S.runtime = rt;
  const profileChanged = prevProfile != null && rt.active_profile != null && rt.active_profile !== prevProfile;
  if ((prevSession !== null && rt.session_id !== prevSession) || profileChanged) {
    S.plan = null; S.activeRoute = null; S.failedWaypointIndex = null;
    S.waypoints = [];
    S.recording = false; S.targets = []; S.selectedTargets.clear();
    mapEngine.clearMap(); S.lastLayersVersion = null;
    S.needAutoFocus = true;
    if (S.page === "plan" || S.page === "inspect") render();
  }
  S.runtimeSessionId = rt.session_id ?? null;
  if (rt.active_profile != null) S.prevProfile = rt.active_profile;
  if (prevState && prevState !== "ERROR" && rt.runtime_state === "ERROR" && rt.error) {
    errorCenter.report(rt.error, { context: "运行生命周期" });
  }
  if (prevState === "ERROR" && rt.runtime_state === "READY") {
    errorCenter.clearKey("start_timeout");
    errorCenter.toast("系统已恢复就绪", "ok", rt.active_profile || "");
  }
  if (prevState !== rt.runtime_state && S.page === "system") render();
  S.prevRuntimeState = rt.runtime_state;
  updateLiveUI();
}

function filteredDiagnosticEvents() {
  return S.diagnosticEvents.filter(e => JSON.stringify(e).toLowerCase().includes(S.diagnosticSearch.toLowerCase()));
}
function renderDiagnosticEvents() {
  const root = byId("diag-events"); if (!root) return;
  root.replaceChildren();
  for (const e of filteredDiagnosticEvents()) {
    const row = document.createElement("div"); row.className="callout";
    row.textContent = [e.event_utc,e.payload?.level||"UNKNOWN",e.payload?.module||"archive",e.event_type,e.payload?.run_id,e.mission_id,e.payload?.error_code,e.payload?.detail||e.payload?.reason].filter(Boolean).join(" · ");
    root.append(row);
  }
  if (!root.childNodes.length) root.textContent="暂无匹配事件";
}
async function healthTick() {
  try {
    const r = await fetch("/api/health", { signal: AbortSignal.timeout(1500) });
    S.health = await r.json();
    if (S.page === "system") {
      try {
        const response = await fetch("/api/diagnostics/events", {signal:AbortSignal.timeout(1500)});
        if (response.ok) S.diagnosticEvents = (await response.json()).events.map(e=>({...e,payload:JSON.parse(e.payload_json)}));
      } catch { /* Retain historical evidence. */ }
      if (document.activeElement?.id !== "diag-search") render(); else renderDiagnosticEvents();
    }
  } catch {
    S.health = { ok: false, reasons: ["gateway:offline"] };
  }
  setTimeout(healthTick, 2000);
}

const stream = new EventSource("/events");
let streamTimer = null;
function markOffline() {
  clearTimeout(streamTimer);
  if (S.prevOnline === true) errorCenter.report("gateway:offline", { context: "SSE 实时连接", modal: true });
  S.online = false;
  S.prevOnline = false;
  updateLiveUI();
}
stream.onmessage = ev => {
  clearTimeout(streamTimer);
  streamTimer = setTimeout(markOffline, 3500);
  const data = JSON.parse(ev.data).data;
  if (S.prevOnline === false) {
    errorCenter.clearKey("gateway_offline");
    errorCenter.toast("地面站连接已恢复", "ok");
  }
  const reconnect = !S.online;
  S.online = true;
  S.prevOnline = true;
  if (data.runtime) applyRuntime(data.runtime);
  if (JSON.stringify(data.mission_targets) !== JSON.stringify(S.targets)) {
    S.targets = data.mission_targets || [];
    if (S.page === "inspect") render();
  }
  if (S.activeRoute && data.motion && data.motion.active_path_revision > S.activeRoute.revision) S.activeRoute = null;
  S.data = data;
  if (S.needAutoFocus && data.motion?.world_pose) {
    mapEngine.focusDrone(data.motion);
    S.needAutoFocus = false;
  }
  if (data.map_layers_meta?.map_version && data.map_layers_meta.map_version !== S.lastLayersVersion) {
    fetchMapLayers();
  }
  if (reconnect && S.page !== "flight-log") render();
  updateLiveUI();
};
stream.onerror = markOffline;

render();
fetchScenes();
refreshRuntime();
healthTick();
fetchMapLayers(true);

// 统一中文错误翻译与弹窗去重管理器

const ERROR_RULES = [
  {
    match: /endpoint outside safe volume.*goal:in_unknown/i,
    code: "goal_in_unknown",
    title: "目标航点位于未知区域",
    summary: "所选目标点落在地图未探索或未确认空闲的区域，导航系统为保障飞行安全已拒绝规划。",
    impact: "本次路径预览未生成，无人机不会起飞或移动。",
    advice: "请切换至“绿色”已知可通行区域重新选点，或调整切片高度层核对目标高度。",
    actions: ["highlight_wp"],
  },
  {
    match: /endpoint outside safe volume.*goal:in_occupied/i,
    code: "goal_in_occupied",
    title: "目标航点位于障碍物内",
    summary: "所选目标点落在墙体、管道或设备占据栅格内。",
    impact: "本次路径规划已取消，原有效路径已自动失效。",
    advice: "请将红色高亮航点拖动至绿色安全区域内，远离墙体及设备。",
    actions: ["highlight_wp"],
  },
  {
    match: /endpoint outside safe volume.*goal:insufficient_clearance/i,
    code: "goal_insufficient_clearance",
    title: "目标航点安全净空不足",
    summary: "目标点虽然不在障碍物内部，但距离墙体或障碍物小于机身安全半径（约 0.45 m）。",
    impact: "为防止擦碰，本次路径规划已被安全门禁拦截。",
    advice: "请将对应航点向走廊中央绿色区域移动至少 0.5 米。",
    actions: ["highlight_wp"],
  },
  {
    match: /endpoint outside safe volume.*goal:out_of_bounds/i,
    code: "goal_out_of_bounds",
    title: "目标航点超出地图有效范围",
    summary: "所选坐标位于当前已加载三维地图的包围盒之外。",
    impact: "本次路径规划已拒绝。",
    advice: "请参照地图虚线边界框，在地图有效范围内重新选点。",
    actions: ["fit_map", "highlight_wp"],
  },
  {
    match: /endpoint outside safe volume.*altitude_out_of_range/i,
    code: "altitude_out_of_range",
    title: "航点高度超出安全切片范围",
    summary: "当前航点 Z 高度超出了已认证三维导航地图的有效高度范围（1.06 m – 2.31 m）。",
    impact: "本次路径规划已拒绝。",
    advice: "请将航点高度调整至 1.06 m – 2.31 m 之间（建议与当前切片高度一致）。",
    actions: ["highlight_wp"],
  },
  {
    match: /endpoint outside safe volume.*start:/i,
    code: "start_outside_safe",
    title: "无人机当前位置不在安全规划空间内",
    summary: "起点（当前无人机位置）净空不足、位于未知区域或高度超出切片范围。",
    impact: "暂时无法从当前位置规划航线。",
    advice: "请核对当前地图是否与场景匹配，或等待定位收敛后重试。",
    actions: ["open_system"],
  },
  {
    match: /endpoint outside safe volume/i,
    code: "endpoint_outside_safe_volume",
    title: "航点位于安全区域之外",
    summary: "起点或目标点未满足安全体素净空校验（可能位于未知区、障碍物内或地图边界外）。",
    impact: "本次路径规划已被安全门禁拦截。",
    advice: "请在地图上开启“安全区域”图层，将航点调整至绿色可通行区域后再预览。",
    actions: ["highlight_wp"],
  },
  {
    match: /no layered route|swept sphere intersects blocked volume/i,
    code: "no_route",
    title: "未找到安全可达路径",
    summary: "当前地图中起点与目标点之间没有满足机身净空要求的连通通道。",
    impact: "路径规划失败，确认执行已禁用。",
    advice: "请检查通道是否被障碍物封堵，或尝试添加中间过渡航点、调整飞行高度。",
    actions: ["highlight_wp"],
  },
  {
    match: /cannot hover from TAKEOFF/i,
    code: "cannot_hover_from_takeoff",
    title: "无人机正在起飞爬升中",
    summary: "起飞过程中无需手动点击「悬停」，到达目标高度后会自动进入悬停就绪（READY_HOVER）。",
    impact: "本次悬停指令未生效，起飞过程继续。",
    advice: "请等待数秒，待状态栏变为「悬停就绪（READY_HOVER）」后再执行后续操作。",
    actions: [],
  },
  {
    match: /Mode A graph, publisher, or exploration state not ready \(motion_state=/i,
    code: "mode_a_need_hover",
    title: "请先起飞并进入悬停状态",
    summary: "自主探索需要无人机先起飞并稳定悬停（READY_HOVER）后才能启动。",
    impact: "本次探索请求未被接受。",
    advice: "请先点击「起飞」，等待状态变为「悬停就绪（READY_HOVER）」后再点击「启动自主探索」。",
    actions: [],
  },
  {
    match: /Mode A graph, publisher, or exploration state not ready/i,
    code: "mode_a_not_ready",
    title: "当前场景无法启动自主探索",
    summary: "Mode A / FUEL 自主探索栈当前未就绪（例如当前处于非探索场景，或本轮探索已完成并退出探索节点）。",
    impact: "本次探索请求未被接受。",
    advice: "如在 C 区工业巡检场景，请切换至支持探索的场景；如已在探索场景且已完成上一轮探索，请重启当前场景后再启动探索。",
    actions: [],
  },
  {
    match: /motion must be in READY_HOVER/i,
    code: "not_ready_hover",
    title: "当前运动状态不允许规划",
    summary: "无人机仅在“悬停就绪（READY_HOVER）”状态下接受新的路径规划请求。",
    impact: "本次操作已被拦截。",
    advice: "请先等待当前航线结束或点击“悬停”后再重新规划。",
    actions: [],
  },
  {
    match: /planner_unavailable_or_timed_out/i,
    code: "planner_timeout",
    title: "路径规划服务不可用或超时",
    summary: "后台 ROS 2 路径规划节点未响应或在 8 秒内未返回结果。",
    impact: "本次路径预览失败。",
    advice: "请前往“系统管理”检查规划服务健康状态，必要时重启当前场景。",
    actions: ["open_system", "retry"],
  },
  {
    match: /timed out waiting for simulation\/services/i,
    code: "start_timeout",
    title: "仿真启动超时",
    summary: "在规定等待时间内，部分传感器数据源或 ROS 2 服务仍未就绪。",
    impact: "当前场景未能进入就绪状态。",
    advice: "请在“系统管理”查看超时阶段与缺失项，清理后重试启动。",
    actions: ["open_system", "retry"],
  },
  {
    match: /preflight_failed|port is occupied/i,
    code: "preflight_failed",
    title: "启动预检未通过",
    summary: "依赖目录、磁盘空间或端口检查未通过。",
    impact: "仿真环境未启动。",
    advice: "请根据技术详情释放冲突端口或检查环境变量后重试。",
    actions: ["open_system"],
  },
  {
    match: /cannot (stop|switch|restart) while .*in progress/i,
    code: "busy_active_work",
    title: "当前有活动任务或录像正在进行",
    summary: "系统保护机制已阻止中断正在执行的巡检任务或录像。",
    impact: "当前场景继续保持运行。",
    advice: "请先停止录像或取消任务，或确认中断后再执行该操作。",
    actions: [],
  },
  {
    match: /runtime operation already in progress|runtime is busy/i,
    code: "runtime_busy",
    title: "系统正在执行运行状态切换",
    summary: "上一条启动、停止、切换或重启指令仍在处理中，已自动忽略重复请求。",
    impact: "不会创建重复进程。",
    advice: "请等待顶部进度条完成后再操作。",
    actions: [],
  },
  {
    match: /simulation bridge unavailable|simulation bridge is not running/i,
    code: "bridge_offline",
    title: "仿真桥接未连接",
    summary: "常驻地面站正在运行，但当前没有已就绪的 Gazebo/ROS 2 仿真会话。",
    impact: "实时控制、规划与相机暂不可用，历史巡检档案仍可正常浏览。",
    advice: "请点击右上角“启动仿真”或前往“系统管理”启动场景。",
    actions: ["open_system"],
  },
  {
    match: /control is disabled unless gateway mode is KINEMATIC|path execution is disabled/i,
    code: "observe_only_mode",
    title: "当前为只读观察模式",
    summary: "只读观察模式（OBSERVE_ONLY）禁止发送任何运动控制、航线执行或探索指令。",
    impact: "写操作已被服务端安全门禁拒绝。",
    advice: "如需进行仿真飞行控制，请在“系统管理”中将运行模式切换为“运动学仿真”。",
    actions: ["open_system"],
  },
  {
    match: /archive.*unavailable|media_not_found|recording.*failed|EROFS/i,
    code: "archive_or_media_failed",
    title: "媒体或巡检档案读写失败",
    summary: "图像保存、录像写入或 SQLite 巡检档案库访问失败。",
    impact: "相关媒体或报告可能未能落盘。",
    advice: "请检查磁盘空间与归档目录写入权限，并在“系统管理”查看存储模块状态。",
    actions: ["open_system"],
  },
  {
    match: /frame unavailable|camera.*unavailable|no camera frame/i,
    code: "camera_unavailable",
    title: "RGB 相机画面暂不可用",
    summary: "未收到有效的最新相机图像帧。",
    impact: "实时画面显示离线，拍照与录像暂不可用。",
    advice: "请等待 Gazebo 相机话题恢复，或检查“系统管理”中相机数据源状态。",
    actions: ["open_system"],
  },
  {
    match: /gateway:offline|Failed to fetch|NetworkError|AbortError|timed out/i,
    code: "gateway_offline",
    title: "地面站连接中断",
    summary: "浏览器无法连接到本地 Gateway 服务（127.0.0.1）。",
    impact: "实时数据流已暂停，操作按钮暂不可用。",
    advice: "请确认容器内已执行 ./start.sh，服务恢复后页面会自动重连。",
    actions: [],
  },
  {
    match: /unknown or repeated target ID|mission.*not ready|mission_trigger/i,
    code: "mission_error",
    title: "巡检任务指令被拒绝",
    summary: "目标设备无效或巡检任务服务当前不可用。",
    impact: "任务未能按预期启动或变更。",
    advice: "请至少选择一个有效巡检设备，并确认系统健康状态为就绪。",
    actions: ["open_system"],
  },
  {
    match: /waypoints must contain/i,
    code: "waypoint_count_invalid",
    title: "航点数量不符合要求",
    summary: "单次路径预览需要包含 1 至 12 个有效航点。",
    impact: "本次路径规划未执行。",
    advice: "请添加或删减航点至 1–12 个后重新点击“规划预览”。",
    actions: [],
  },
];

export function translateError(rawMessage, context = "") {
  const raw = String(rawMessage || "未知错误").trim();
  const matched = ERROR_RULES.find(rule => rule.match.test(raw));
  if (matched) {
    return {
      code: matched.code,
      title: matched.title,
      summary: matched.summary,
      impact: matched.impact,
      advice: matched.advice,
      actions: matched.actions || [],
      raw,
      context,
      time: new Date().toLocaleTimeString("zh-CN", { hour12: false }),
    };
  }
  return {
    code: "generic_error",
    title: context ? `${context}失败` : "操作未能完成",
    summary: raw,
    impact: "本次操作未生效，系统已保持原有安全状态。",
    advice: "请检查当前场景与系统健康状态；如问题持续，可展开下方技术详情排查。",
    actions: ["open_system"],
    raw,
    context,
    time: new Date().toLocaleTimeString("zh-CN", { hour12: false }),
  };
}

export class ErrorCenter {
  constructor(modalRoot, toastRoot, onAction) {
    this.modalRoot = modalRoot;
    this.toastRoot = toastRoot;
    this.onAction = onAction;
    this.activeModalKey = null;
    this.seenAt = new Map();
    this.history = [];
    this.dedupeMs = 12000;
  }

  report(rawMessage, { context = "", modal = true, force = false, extra = null } = {}) {
    const info = translateError(rawMessage, context);
    if (extra) Object.assign(info, extra);
    const dedupeKey = `${info.code}:${info.context}`;
    const now = Date.now();
    this.history.unshift(info);
    if (this.history.length > 50) this.history.length = 50;

    if (!force && this.seenAt.has(dedupeKey) && now - this.seenAt.get(dedupeKey) < this.dedupeMs) {
      return info;
    }
    this.seenAt.set(dedupeKey, now);

    if (modal) {
      this.showModal(info, dedupeKey);
    } else {
      this.toast(info.title, "error", info.summary);
    }
    return info;
  }

  clearKey(codePrefix) {
    for (const key of [...this.seenAt.keys()]) {
      if (key.startsWith(codePrefix)) this.seenAt.delete(key);
    }
  }

  toast(title, tone = "info", detail = "") {
    if (!this.toastRoot) return;
    const el = document.createElement("div");
    el.className = `toast toast-${tone}`;
    const heading = document.createElement("strong");
    heading.textContent = title;
    el.appendChild(heading);
    if (detail) {
      const p = document.createElement("span");
      p.textContent = detail;
      el.appendChild(p);
    }
    this.toastRoot.appendChild(el);
    setTimeout(() => el.classList.add("toast-show"), 10);
    setTimeout(() => {
      el.classList.remove("toast-show");
      setTimeout(() => el.remove(), 220);
    }, 3600);
  }

  showModal(info, dedupeKey = null) {
    if (!this.modalRoot) return;
    this.activeModalKey = dedupeKey;
    const actionButtons = (info.actions || []).map(act => {
      const labels = {
        highlight_wp: "定位问题航点",
        fit_map: "缩放至地图范围",
        open_system: "前往系统管理",
        switch_zone_a: "切换至 A 区探索",
        retry: "重试",
      };
      return `<button class="btn btn-primary" data-err-action="${act}">${labels[act] || act}</button>`;
    }).join("");

    this.modalRoot.hidden = false;
    this.modalRoot.innerHTML = `
      <div class="modal-backdrop" data-err-close></div>
      <div class="modal-card modal-error" role="alertdialog" aria-modal="true" aria-labelledby="err-modal-title">
        <div class="modal-header">
          <div class="modal-title-row">
            <span class="modal-icon">!</span>
            <h3 id="err-modal-title">${escapeHtml(info.title)}</h3>
          </div>
          <button class="icon-btn" data-err-close aria-label="关闭">×</button>
        </div>
        <div class="modal-body">
          <p class="modal-summary">${escapeHtml(info.summary)}</p>
          <div class="modal-meta">
            <div><span class="meta-k">影响范围</span><span>${escapeHtml(info.impact)}</span></div>
            <div><span class="meta-k">建议操作</span><span>${escapeHtml(info.advice)}</span></div>
          </div>
          <details class="modal-tech">
            <summary>原始技术详情</summary>
            <pre>${escapeHtml(`[${info.code}] ${info.time}${info.context ? " · " + info.context : ""}\n${info.raw}`)}</pre>
          </details>
        </div>
        <div class="modal-footer">
          ${actionButtons}
          <button class="btn btn-ghost" data-err-close>我知道了</button>
        </div>
      </div>`;

    this.modalRoot.querySelectorAll("[data-err-close]").forEach(btn => {
      btn.onclick = () => this.closeModal();
    });
    this.modalRoot.querySelectorAll("[data-err-action]").forEach(btn => {
      btn.onclick = () => {
        const act = btn.dataset.errAction;
        this.closeModal();
        this.onAction?.(act, info);
      };
    });
  }

  confirm({ title, body, consequences = [], confirmLabel = "确认", danger = false }) {
    return new Promise(resolve => {
      if (!this.modalRoot) return resolve(false);
      this.modalRoot.hidden = false;
      const listHtml = consequences.length
        ? `<ul class="confirm-list">${consequences.map(c => `<li>${escapeHtml(c)}</li>`).join("")}</ul>`
        : "";
      this.modalRoot.innerHTML = `
        <div class="modal-backdrop" data-cf-cancel></div>
        <div class="modal-card" role="dialog" aria-modal="true">
          <div class="modal-header">
            <h3>${escapeHtml(title)}</h3>
            <button class="icon-btn" data-cf-cancel aria-label="关闭">×</button>
          </div>
          <div class="modal-body">
            <p class="modal-summary">${escapeHtml(body)}</p>
            ${listHtml}
          </div>
          <div class="modal-footer">
            <button class="btn btn-ghost" data-cf-cancel>取消</button>
            <button class="btn ${danger ? "btn-danger" : "btn-primary"}" data-cf-ok>${escapeHtml(confirmLabel)}</button>
          </div>
        </div>`;
      const finish = value => {
        this.closeModal();
        resolve(value);
      };
      this.modalRoot.querySelectorAll("[data-cf-cancel]").forEach(el => { el.onclick = () => finish(false); });
      this.modalRoot.querySelector("[data-cf-ok]").onclick = () => finish(true);
    });
  }

  closeModal() {
    if (!this.modalRoot) return;
    this.modalRoot.hidden = true;
    this.modalRoot.innerHTML = "";
    this.activeModalKey = null;
  }
}

export function escapeHtml(str) {
  return String(str ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}

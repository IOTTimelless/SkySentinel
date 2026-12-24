import { escapeHtml } from "./errors.js";

let logs = [];
let selectedPath = null;

async function loadLogs() {
  const response = await fetch("/api/px4-logs", { cache: "no-store" });
  if (!response.ok) throw new Error(`PX4 log request failed (${response.status})`);
  const body = await response.json();
  logs = body.logs || [];
}

function fieldGroups(fields) {
  const groups = new Map();
  for (const field of fields || []) {
    const topic = field.split(".", 1)[0];
    if (!groups.has(topic)) groups.set(topic, []);
    groups.get(topic).push(field);
  }
  return [...groups.entries()].map(([topic, items]) => `
    <details open><summary>${escapeHtml(topic)}</summary>
      ${items.slice(0, 120).map(field => `<label class="px4-field"><input type="checkbox" disabled> ${escapeHtml(field)}</label>`).join("")}
    </details>
  `).join("");
}

function selectedLog() {
  return logs.find(item => (item.relative_path || item.filename) === selectedPath) || logs[0] || null;
}

export function renderPx4Analysis() {
  const active = selectedLog();
  const rows = logs.map(item => {
    const key = item.relative_path || item.filename;
    const activeClass = key === (active?.relative_path || active?.filename) ? "active" : "";
    return `<button class="px4-log-row ${activeClass}" data-px4-log="${escapeHtml(key)}"><strong>${escapeHtml(item.filename)}</strong><span>${escapeHtml(item.status)} · ${item.duration_s == null ? "N/A" : `${Number(item.duration_s).toFixed(1)} s`}</span></button>`;
  }).join("");
  const fields = active ? fieldGroups(active.fields) : "<div class=\"empty\">选择一个已完成日志</div>";
  return `<main class="px4-analysis"><aside class="px4-log-list panel"><div class="panel-head"><h2>PX4 原生日志</h2><button id="px4-refresh" class="btn btn-sm">刷新</button></div><div class="panel-body">${rows || "<div class=\"empty\">未发现 PX4 Logger 生成的 .ulg 文件</div>"}</div></aside><section class="px4-analysis-main"><div class="panel px4-overview"><div class="panel-head"><h2>${escapeHtml(active?.filename || "等待原生 ULog")}</h2><span class="pill ${active?.status === "COMPLETE" ? "ok" : "warn"}">${escapeHtml(active?.status || "N/A")}</span></div><div class="metrics-row"><span>来源 <b>${escapeHtml(active?.source || "N/A")}</b></span><span>时长 <b>${active?.duration_s == null ? "N/A" : `${Number(active.duration_s).toFixed(2)} s`}</b></span><span>大小 <b>${active ? `${(active.size_bytes / 1048576).toFixed(2)} MiB` : "N/A"}</b></span><span>字段 <b>${active?.fields?.length || 0}</b></span></div><div class="callout">只读取 PX4 Logger 原生 <code>.ulg</code>，不混入 ROS 遥测或 Ground Truth。</div></div><div class="panel"><div class="panel-head"><h2>数据通道</h2></div><div class="panel-body px4-fields">${fields}</div></div></section><aside class="px4-properties panel"><div class="panel-head"><h2>日志属性</h2></div><div class="panel-body"><dl>${["status", "source", "start_time_us", "end_time_us", "sha256", "error"].map(key => `<dt>${key}</dt><dd class="mono">${escapeHtml(active?.[key] == null ? "N/A" : String(active[key]))}</dd>`).join("")}</dl></div></aside></main>`;
}

export function bindPx4Analysis(root, rerender) {
  root.querySelector("#px4-refresh")?.addEventListener("click", async () => { await loadLogs().catch(() => { logs = []; }); rerender(); });
  root.querySelectorAll("[data-px4-log]").forEach(button => button.addEventListener("click", () => { selectedPath = button.dataset.px4Log; rerender(); }));
}

export async function initPx4Analysis() { await loadLogs().catch(() => { logs = []; }); }

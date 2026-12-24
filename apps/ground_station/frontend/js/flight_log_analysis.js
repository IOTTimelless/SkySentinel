import { escapeHtml } from "./errors.js";

let records = [];
let selected = null;
let selectedField = "";
let query = "";
let status = "ALL";
const fmtBytes = value => Number.isFinite(Number(value)) ? (Number(value) / 1048576).toFixed(2) + " MiB" : "N/A";
const active = () => records.find(item => item.relative_path === selected) || records[0] || null;
const filtered = () => records.filter(item => (status === "ALL" || item.status === status) && (!query || item.filename.toLowerCase().includes(query.toLowerCase())));
async function load() {
  const response = await fetch("/api/flight-logs", { cache: "no-store" });
  if (!response.ok) throw new Error("flight-log service unavailable (" + response.status + ")");
  records = (await response.json()).logs || [];
  if (!selected || !records.some(item => item.relative_path === selected)) selected = records[0]?.relative_path || null;
}
function chartSvg(series) {
  const points = (series.samples || []).filter(item => typeof item.value === "number" && Number.isFinite(item.value));
  if (!points.length) return "<div class=\"empty\">该字段没有可绘制的真实数值样本</div>";
  const width = 760, height = 230, pad = 38;
  const values = points.map(item => Number(item.value));
  const min = Math.min(...values), max = Math.max(...values), span = max - min || 1;
  const t0 = points[0].t_us, t1 = points[points.length - 1].t_us || t0 + 1;
  const polyline = points.map(item => (pad + ((item.t_us - t0) / Math.max(1, t1 - t0)) * (width - pad * 2)) + "," + (height - pad - ((Number(item.value) - min) / span) * (height - pad * 2))).join(" ");
  return "<svg class=\"flight-log-chart\" viewBox=\"0 0 " + width + " " + height + "\"><line x1=\"" + pad + "\" y1=\"" + pad + "\" x2=\"" + pad + "\" y2=\"" + (height - pad) + "\"/><line x1=\"" + pad + "\" y1=\"" + (height - pad) + "\" x2=\"" + (width - pad) + "\" y2=\"" + (height - pad) + "\"/><polyline points=\"" + polyline + "\"/><text x=\"" + pad + "\" y=\"16\">max " + max.toFixed(3) + "</text><text x=\"" + pad + "\" y=\"" + (height - 8) + "\">min " + min.toFixed(3) + "</text></svg>";
}
function render(root) {
  const log = active();
  const fields = log?.metadata?.fields || log?.fields || [];
  if (!selectedField && fields.length) selectedField = fields.find(item => item.includes("vehicle_local_position")) || fields[0];
  const rows = filtered().map(item => "<button class=\"flight-log-row " + (item.relative_path === log?.relative_path ? "active" : "") + "\" data-flight-log=\"" + escapeHtml(item.relative_path) + "\"><strong>" + escapeHtml(item.filename) + "</strong><span>" + escapeHtml(item.status) + " · " + fmtBytes(item.size_bytes) + " · " + (item.duration_s == null ? "N/A" : Number(item.duration_s).toFixed(2) + " s") + "</span></button>").join("");
  const fieldRows = fields.slice(0, 300).map(field => "<label class=\"flight-log-field\"><input type=\"radio\" name=\"flight-field\" value=\"" + escapeHtml(field) + "\" " + (field === selectedField ? "checked" : "") + "> <span>" + escapeHtml(field) + "</span></label>").join("");
  root.innerHTML = "<main class=\"flight-log-page\"><aside class=\"flight-log-library panel\"><div class=\"panel-head\"><h2>PX4 原生 ULog</h2><button id=\"flight-log-refresh\" class=\"btn btn-sm\">刷新</button></div><div class=\"flight-log-tools\"><input id=\"flight-log-search\" class=\"input\" placeholder=\"搜索日志\" value=\"" + escapeHtml(query) + "\"><select id=\"flight-log-status\" class=\"input\"><option value=\"ALL\">全部状态</option><option value=\"COMPLETE\">COMPLETE</option><option value=\"INCOMPLETE\">INCOMPLETE</option><option value=\"INVALID\">INVALID</option></select></div><div class=\"panel-body\">" + (rows || "<div class=\"empty\">未发现 PX4 Logger 原生日志</div>") + "</div></aside><section class=\"flight-log-center\"><div class=\"panel flight-log-overview\"><div class=\"panel-head\"><div><div class=\"eyebrow\">NATIVE PX4 FLIGHT ANALYSIS</div><h2>" + escapeHtml(log?.filename || "等待日志") + "</h2></div><span class=\"pill \" + (log?.status === "COMPLETE" ? "ok" : "warn") + "\">" + escapeHtml(log?.status || "N/A") + "</span></div><div class=\"flight-log-metrics\"><span>来源 <b>" + escapeHtml(log?.source || "N/A") + "</b></span><span>时长 <b>" + (log?.duration_s == null ? "N/A" : Number(log.duration_s).toFixed(3) + " s") + "</b></span><span>大小 <b>" + fmtBytes(log?.size_bytes) + "</b></span><span>SHA-256 <b class=\"mono\">" + escapeHtml(log?.sha256 || "N/A") + "</b></span></div><div class=\"callout\">数据来自 PX4 Logger 原始 <code>.ulg</code>，ROS 任务档案通过任务 ID 和时间轴关联。</div></div><section class=\"panel flight-log-chart-panel\"><div class=\"panel-head\"><h3>真实字段曲线</h3><button id=\"flight-log-download\" class=\"btn btn-sm\">下载 .ulg</button></div><div id=\"flight-log-chart-host\" class=\"flight-log-chart-host\"><div class=\"empty\">选择 COMPLETE 日志和字段</div></div></section></section><aside class=\"flight-log-fields panel\"><div class=\"panel-head\"><h2>数据通道</h2></div><div class=\"panel-body\"><p class=\"muted\">必须选择 PX4 实际记录字段</p>" + fieldRows + "</div></aside></main>";
  root.querySelector("#flight-log-status").value = status;
}
async function draw(root) {
  const log = active(), host = root.querySelector("#flight-log-chart-host");
  if (!host || !log || log.status !== "COMPLETE" || !selectedField) return;
  try {
    const url = "/api/flight-logs/" + log.relative_path.split("/").map(encodeURIComponent).join("/") + "/series?field=" + encodeURIComponent(selectedField) + "&limit=5000";
    const response = await fetch(url, { cache: "no-store" });
    if (!response.ok) throw new Error("字段读取失败 (" + response.status + ")");
    const series = await response.json();
    host.innerHTML = chartSvg(series) + "<div class=\"flight-log-stats\">samples " + series.sample_count + " · rate " + (series.sample_rate_hz == null ? "N/A" : Number(series.sample_rate_hz).toFixed(2) + " Hz") + " · min " + (series.stats.min ?? "N/A") + " · max " + (series.stats.max ?? "N/A") + "</div>";
  } catch (error) { host.innerHTML = "<div class=\"empty\">" + escapeHtml(error.message) + "</div>"; }
}
function bind(root) {
  root.querySelector("#flight-log-refresh")?.addEventListener("click", async () => { await load().catch(() => { records = []; }); render(root); bind(root); draw(root); });
  root.querySelector("#flight-log-search")?.addEventListener("input", event => { query = event.target.value; render(root); bind(root); });
  root.querySelector("#flight-log-status")?.addEventListener("change", event => { status = event.target.value; render(root); bind(root); });
  root.querySelectorAll("[data-flight-log]").forEach(button => button.addEventListener("click", () => { selected = button.dataset.flightLog; selectedField = ""; render(root); bind(root); draw(root); }));
  root.querySelectorAll("input[name=flight-field]").forEach(input => input.addEventListener("change", event => { selectedField = event.target.value; draw(root); }));
  root.querySelector("#flight-log-download")?.addEventListener("click", () => { if (active()) window.open("/api/flight-logs/" + active().relative_path.split("/").map(encodeURIComponent).join("/") + "/download", "_blank", "noopener"); });
}
export async function initFlightLogPage() { try { await load(); } catch (_error) { records = []; } }
export function renderFlightLogPage(root) { render(root); bind(root); draw(root); }

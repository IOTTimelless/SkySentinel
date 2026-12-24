import { escapeHtml } from './errors.js';

let records = [];
let selected = null;
let selectedField = '';
let query = '';
let status = 'ALL';

const active = () => records.find(item => item.relative_path === selected) || records[0] || null;
const filtered = () => records.filter(item => (status === 'ALL' || item.status === status) && (!query || String(item.filename || '').toLowerCase().includes(query.toLowerCase())));

async function load() {
  const response = await fetch('/api/flight-logs', { cache: 'no-store' });
  if (!response.ok) throw new Error('flight-log service unavailable (' + response.status + ')');
  records = (await response.json()).logs || [];
  if (!selected || !records.some(item => item.relative_path === selected)) selected = records.find(item => item.status === 'COMPLETE')?.relative_path || records[0]?.relative_path || null;
}

async function draw(root) {
  const log = active();
  const host = root.querySelector('#flight-log-chart-host');
  if (!host || !log || log.status !== 'COMPLETE' || !selectedField) return;
  try {
    const path = log.relative_path.split('/').map(encodeURIComponent).join('/');
    const response = await fetch('/api/flight-logs/' + path + '/series?field=' + encodeURIComponent(selectedField) + '&limit=5000', { cache: 'no-store' });
    if (!response.ok) throw new Error('字段读取失败 (' + response.status + ')');
    const series = await response.json();
    const samples = (series.samples || []).filter(item => Number.isFinite(Number(item.value)));
    host.textContent = samples.length ? '字段 ' + selectedField + ' · samples ' + samples.length + ' · rate ' + (series.sample_rate_hz ?? 'N/A') + ' Hz' : '该字段没有可绘制的真实数值样本';
  } catch (error) {
    host.textContent = error.message;
  }
}

function render(root) {
  const log = active();
  const fields = log?.metadata?.fields || log?.fields || [];
  if (!selectedField && fields.length) selectedField = fields.find(item => item.includes('vehicle_local_position')) || fields[0];
  const rows = filtered().map(item => '<button class=\'flight-log-row' + (item.relative_path === log?.relative_path ? ' active' : '') + '\' data-flight-log=\'' + escapeHtml(item.relative_path) + '\'><strong>' + escapeHtml(item.filename) + '</strong><span>' + escapeHtml(item.status) + ' · ' + escapeHtml(item.duration_s == null ? 'N/A' : Number(item.duration_s).toFixed(2) + ' s') + '</span></button>').join('');
  const fieldRows = fields.slice(0, 300).map(field => '<label class=\'flight-log-field\'><input type=\'radio\' name=\'flight-field\' value=\'' + escapeHtml(field) + '\' ' + (field === selectedField ? 'checked' : '') + '> <span>' + escapeHtml(field) + '</span></label>').join('');
  root.innerHTML = '<main class=\'flight-log-page\'><aside class=\'flight-log-library panel\'><div class=\'panel-head\'><h2>PX4 原生 ULog</h2><button id=\'flight-log-refresh\' class=\'btn btn-sm\'>刷新</button></div><div class=\'flight-log-tools\'><input id=\'flight-log-search\' class=\'input\' placeholder=\'搜索日志\' value=\'' + escapeHtml(query) + '\'><select id=\'flight-log-status\' class=\'input\'><option value=\'ALL\'>全部状态</option><option value=\'COMPLETE\'>COMPLETE</option><option value=\'INCOMPLETE\'>INCOMPLETE</option><option value=\'INVALID\'>INVALID</option></select></div><div class=\'panel-body\'>' + (rows || '<div class=\'empty\'>未发现 PX4 Logger 原生日志</div>') + '</div></aside><section class=\'flight-log-center\'><div class=\'panel flight-log-overview\'><div class=\'panel-head\'><div><div class=\'eyebrow\'>NATIVE PX4 FLIGHT ANALYSIS</div><h2>' + escapeHtml(log?.filename || '等待日志') + '</h2></div><span class=\'pill\'>' + escapeHtml(log?.status || 'N/A') + '</span></div><div class=\'flight-log-metrics\'><span>来源 <b>' + escapeHtml(log?.source || 'N/A') + '</b></span><span>时长 <b>' + (log?.duration_s == null ? 'N/A' : Number(log.duration_s).toFixed(3) + ' s') + '</b></span><span>大小 <b>' + (log?.size_bytes == null ? 'N/A' : (Number(log.size_bytes) / 1048576).toFixed(2) + ' MiB') + '</b></span><span>SHA-256 <b class=\'mono\'>' + escapeHtml(log?.sha256 || 'N/A') + '</b></span></div><div class=\'callout\'>数据来自 PX4 Logger 原始 <code>.ulg</code>。</div></div><section class=\'panel flight-log-chart-panel\'><div class=\'panel-head\'><h3>真实字段曲线</h3><button id=\'flight-log-download\' class=\'btn btn-sm\'>下载 .ulg</button></div><div id=\'flight-log-chart-host\' class=\'flight-log-chart-host\'><div class=\'empty\'>选择 COMPLETE 日志和字段</div></div></section></section><aside class=\'flight-log-fields panel\'><div class=\'panel-head\'><h2>数据通道</h2></div><div class=\'panel-body\'><p class=\'muted\'>必须选择 PX4 实际记录字段</p>' + fieldRows + '</div></aside></main>';
  root.querySelector('#flight-log-status').value = status;
}

function bind(root) {
  root.querySelector('#flight-log-refresh')?.addEventListener('click', async () => { await load().catch(() => { records = []; }); render(root); bind(root); draw(root); });
  root.querySelector('#flight-log-search')?.addEventListener('input', event => { query = event.target.value; render(root); bind(root); });
  root.querySelector('#flight-log-status')?.addEventListener('change', event => { status = event.target.value; render(root); bind(root); });
  root.querySelectorAll('[data-flight-log]').forEach(button => button.addEventListener('click', () => { selected = button.dataset.flightLog; selectedField = ''; render(root); bind(root); draw(root); }));
  root.querySelectorAll('input[name=flight-field]').forEach(input => input.addEventListener('change', event => { selectedField = event.target.value; draw(root); }));
  root.querySelector('#flight-log-download')?.addEventListener('click', () => { if (active()) window.open('/api/flight-logs/' + active().relative_path.split('/').map(encodeURIComponent).join('/') + '/download', '_blank', 'noopener'); });
}

export async function initFlightLogPage() {
  try { await load(); } catch (_error) { records = []; }
}

export function renderFlightLogPage(root) {
  render(root);
  bind(root);
  draw(root);
}

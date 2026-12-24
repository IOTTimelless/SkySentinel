import { escapeHtml } from './errors.js';
import { TacticalMap, loadIrisMesh } from './map_renderer.js';

const api = '/api/flight-logs';
const el = id => document.getElementById(id);
const PALETTE = ['#45c7da', '#e6b65e', '#65d68c', '#f07178', '#b794f4', '#ff9f43', '#7fdbca', '#c792ea'];

let logs = [], selected, result, time = 0, timer, version = 0, rangeTimer;
const map = new TacticalMap();
map.view = '3D';
loadIrisMesh().then(mesh => map.setIrisMesh(mesh));

const fmt = (v, digits = 3) => Number.isFinite(v) ? v.toFixed(digits) : 'N/A';

async function request(url, options) {
  const response = await fetch(url, options);
  const data = await response.json();
  if (!response.ok) throw Error(data.error || response.statusText);
  return data;
}

function message(s) {
  if (el('fl-message')) el('fl-message').textContent = s;
}

export function flightLogPage() {
  return (
    '<section class="flight-log-workspace">' +
    '<aside class="panel fl-library"><div class="panel-head"><h2>飞行日志 (.ulg)</h2>' +
    '<button id="fl-refresh" class="btn btn-sm">刷新</button></div>' +
    '<div class="panel-body">' +
    '<label class="btn">导入 PX4 / SkySentinel ULog<input id="fl-file" type="file" accept=".ulg" hidden></label>' +
    '<div id="fl-list"></div></div></aside>' +
    '<section class="panel fl-analysis"><div class="panel-head"><h2>飞行分析 · ULog 标准格式 · 历史回放</h2>' +
    '<span class="pill muted">只读 · .ulg</span></div><div class="panel-body">' +
    '<p id="fl-message" role="status">请选择已归档 ULog 日志</p>' +
    '<div id="fl-meta" class="muted"></div>' +
    '<div class="fl-toolbar">' +
    '<label>字段搜索<input id="fl-field-search" type="search" placeholder="如 ss_motion / roll / gyro"></label>' +
    '<label>通道（最多 16 个）<select id="fl-fields" multiple size="6"></select></label>' +
    '<label>起点 (s)<input id="fl-start" type="number" value="0" min="0" step="0.1"></label>' +
    '<label>终点 (s)<input id="fl-end" type="number" min="0" step="0.1"></label>' +
    '<button class="btn" id="fl-load">分析</button>' +
    '<button class="btn btn-sm" id="fl-reset-range">完整时间范围</button>' +
    '<label>多变量叠加<input id="fl-overlay" type="checkbox"></label>' +
    '<label>两通道 RMSE（同坐标系/单位）<input id="fl-compare" type="checkbox"></label>' +
    '<label>配对容差 (s)<input id="fl-tolerance" type="number" value="0.05" min="0.001" max="0.5" step="0.01"></label>' +
    '</div>' +
    '<div class="btn-row">' +
    '<a id="fl-raw" class="btn btn-sm" hidden>导出原始 ULog (.ulg)</a>' +
    '<button class="btn btn-sm" id="fl-verify">校验 SHA-256</button>' +
    '<a class="btn btn-sm" id="fl-csv" hidden>导出完整精度 CSV</a>' +
    '<a class="btn btn-sm" id="fl-json" hidden>导出完整精度 JSON</a>' +
    '</div>' +
    '<div id="fl-overlay-wrap" hidden><div class="fl-channel"><strong>多变量归一化对比（各通道独立缩放到 [0,1] 区间）</strong><canvas id="fl-overlay-chart" width="800" height="190"></canvas><small id="fl-overlay-legend"></small></div></div>' +
    '<div id="fl-charts"></div>' +
    '<div class="fl-replay"><div class="muted" id="fl-frame">历史轨迹</div>' +
    '<canvas id="fl-map" width="700" height="290"></canvas>' +
    '<div class="btn-row"><button id="fl-play" class="btn">播放 / 暂停</button>' +
    '<select id="fl-rate"><option value="1">1×</option><option value="2">2×</option><option value="4">4×</option></select>' +
    '<span id="fl-time" class="mono">0 s</span></div>' +
    '<input id="fl-timeline" type="range" min="0" max="0" step="0.01" value="0">' +
    '<div id="fl-events"></div></div></div></section></section>'
  );
}

function renderFieldOptions(filterText = '') {
  const select = el('fl-fields');
  if (!select || !selected) return;
  const keep = new Set([...select.selectedOptions].map(o => o.value));
  const query = filterText.trim().toLowerCase();
  const fields = (selected.fields || []).filter(f => {
    if (!query) return true;
    return (
      (f.name || '').toLowerCase().includes(query) ||
      (f.frame_id || '').toLowerCase().includes(query) ||
      (f.unit || '').toLowerCase().includes(query)
    );
  });
  const defaultRegex = /ss_motion\[0\]\.(x|y|z|roll|pitch|yaw)$|vehicle_local_position\[0\]\.[xyz]$|vehicle_attitude\[0\]\.derived_(roll|pitch|yaw)$/;
  select.innerHTML = fields.map(f => {
    const rate = Number.isFinite(f.sample_rate_hz) ? `${f.sample_rate_hz} Hz` : '—';
    const meta = [f.unit || '—', f.frame_id || '—', rate, `${f.samples} pts`].join(' · ');
    return `<option value="${escapeHtml(f.name)}">${escapeHtml(f.name)} (${escapeHtml(meta)})</option>`;
  }).join('');
  for (const o of select.options) {
    o.selected = keep.size ? keep.has(o.value) : defaultRegex.test(o.value);
  }
}

async function refresh() {
  try {
    logs = (await request(api)).logs;
    if (!el('fl-list')) return;
    el('fl-list').innerHTML = logs.map(r => {
      const tag = r.source === 'PX4_ULOG' ? 'PX4 ULog' : (r.source === 'SKYSENTINEL_ULOG' ? 'SkySentinel ULog' : r.source);
      const flags = [];
      if (r.truncated) flags.push('尾部截断已恢复');
      if (r.dropout_count) flags.push(`丢包×${r.dropout_count}`);
      if (r.migrated_from_jsonl) flags.push('已迁移');
      const sub = [tag, r.status, r.profile || '未关联场景', `${((r.size_bytes || 0) / 1024).toFixed(1)} KiB`, ...flags].join(' · ');
      return `<button class="fl-log-row btn" data-log="${escapeHtml(r.id)}"><strong>${escapeHtml(r.name)}</strong><small>${escapeHtml(sub)}</small></button>`;
    }).join('') || '<p class="muted">暂无日志</p>';
    el('fl-list').querySelectorAll('[data-log]').forEach(b => { b.onclick = () => choose(b.dataset.log); });
    if (selected) choose(selected.id);
  } catch (e) {
    message(e.message);
  }
}

function choose(id) {
  selected = logs.find(r => r.id === id);
  result = null;
  clearInterval(timer);
  timer = null;
  version++;
  if (!selected || !el('fl-meta')) return;
  const r = selected;
  const parts = [
    `格式: ${r.format || 'ULOG'}`,
    `来源: ${r.source}`,
    `状态: ${r.status}`,
    r.frame_convention ? `坐标系: ${r.frame_convention}` : null,
    r.time_domain ? `时间域: ${r.time_domain}` : null,
    r.motion_backend ? `后端: ${r.motion_backend}` : null,
    r.duration_s != null ? `时长: ${fmt(r.duration_s, 2)} s` : null,
    r.size_bytes != null ? `${(r.size_bytes / 1024).toFixed(1)} KiB` : null,
    `完整性: ${r.sha256 ? r.sha256.slice(0, 12) + '…' : 'N/A'}`,
    r.truncated ? '恢复状态: 尾部截断已安全截断' : null,
    r.dropout_count ? `Dropout: ${r.dropout_count}` : null,
    r.mission_ids?.length ? `任务: ${r.mission_ids.join(', ')}` : null,
    r.error || null,
  ].filter(Boolean);
  el('fl-meta').textContent = parts.join(' · ');
  if (el('fl-field-search')) el('fl-field-search').value = '';
  renderFieldOptions('');
  el('fl-start').value = 0;
  el('fl-end').value = r.duration_s || 0;
  el('fl-raw').href = `${api}/${id}/raw`;
  el('fl-raw').download = (r.name || r.filename || id).endsWith('.ulg') ? (r.name || r.filename || `${id}.ulg`) : `${id}.ulg`;
  el('fl-raw').hidden = false;
  el('fl-charts').replaceChildren();
  el('fl-events').replaceChildren();
  el('fl-overlay-wrap').hidden = true;
  el('fl-csv').hidden = el('fl-json').hidden = true;
  map.center = null;
  message(r.error || '选择通道与时间范围后点击“分析”，或直接导出原始 .ulg 文件');
}

function buildUrl(fields, limit = 2000) {
  const q = new URLSearchParams();
  fields.forEach(f => q.append('field', f));
  q.set('start', el('fl-start').value || '0');
  q.set('end', el('fl-end').value);
  q.set('limit', limit);
  if (el('fl-compare').checked) q.set('compare_tolerance', el('fl-tolerance').value);
  return `${api}/${selected.id}/series?${q}`;
}

async function load() {
  const fields = [...el('fl-fields').selectedOptions].map(o => o.value);
  if (!selected || !fields.length || fields.length > 16) return message('请选择 1 至 16 个通道');
  const token = ++version;
  clearInterval(timer);
  timer = null;
  try {
    message('正在解析 ULog…');
    const data = await request(buildUrl(fields, 2000));
    if (token !== version || !el('fl-charts')) return;
    result = data;
    time = Number(el('fl-start').value);
    el('fl-timeline').min = time;
    el('fl-timeline').max = el('fl-end').value;
    el('fl-timeline').value = time;
    const stem = (selected.name || selected.id).replace(/\.[^.]+$/, '').replace(/[^a-zA-Z0-9._-]+/g, '_') || selected.id;
    // limit=0 exports full precision with zero downsampling.
    el('fl-csv').href = buildUrl(fields, 0) + '&format=csv';
    el('fl-json').href = buildUrl(fields, 0) + '&format=json';
    el('fl-csv').download = `${stem}.csv`;
    el('fl-json').download = `${stem}.json`;
    el('fl-csv').hidden = el('fl-json').hidden = false;
    el('fl-charts').innerHTML = data.channels.map((c, i) => {
      const rate = Number.isFinite(c.sample_rate_hz) ? `${c.sample_rate_hz} Hz` : '—';
      const meta = [c.unit || '单位未定义', c.frame_id || '坐标系未定义', rate, `${c.samples} samples`, c.downsampled ? '显示已降采样' : '完整点集'].join(' · ');
      return `<div class="fl-channel"><strong>${escapeHtml(c.name)}</strong> <small>${escapeHtml(meta)}</small><canvas data-chart="${i}" width="800" height="140"></canvas><small id="fl-stat-${i}"></small></div>`;
    }).join('');
    el('fl-events').innerHTML = data.events.map(e =>
      `<button class="btn btn-sm" data-time="${e.time_s}">${fmt(e.time_s)}s ${escapeHtml(e.source)}</button>`
    ).join('');
    el('fl-events').querySelectorAll('[data-time]').forEach(b => { b.onclick = () => seek(Number(b.dataset.time)); });
    el('fl-charts').querySelectorAll('canvas').forEach(bindChart);
    const overlayCanvas = el('fl-overlay-chart');
    if (overlayCanvas) bindChart(overlayCanvas);
    message(
      `已加载 ULog · ${data.time_domain} · CSV/JSON 导出为完整精度（无降采样）` +
      (data.comparison ? ` · RMSE ${fmt(data.comparison.rmse, 5)} ${data.comparison.unit} · ${data.comparison.matched_samples} 对 · 最大时间差 ${fmt(data.comparison.max_time_offset_s)} s` : '')
    );
    draw();
  } catch (e) {
    if (token === version) message(e.message);
  }
}

function setRange(start, end) {
  const duration = selected?.duration_s || 0;
  const span = Math.min(duration, Math.max(0.1, end - start));
  start = Math.max(0, Math.min(start, duration - span));
  el('fl-start').value = start.toFixed(3);
  el('fl-end').value = (start + span).toFixed(3);
  clearTimeout(rangeTimer);
  rangeTimer = setTimeout(load, 250);
}

function bindChart(canvas) {
  let drag = null;
  const bounds = () => [Number(el('fl-start').value), Number(el('fl-end').value)];
  canvas.onwheel = e => {
    e.preventDefault();
    const [a, b] = bounds();
    const f = e.offsetX / canvas.clientWidth;
    const span = (b - a) * Math.exp(Math.max(-1, Math.min(1, e.deltaY / 400)));
    const anchor = a + (b - a) * f;
    setRange(anchor - span * f, anchor + span * (1 - f));
  };
  canvas.onpointerdown = e => {
    drag = { x: e.clientX, range: bounds() };
    canvas.setPointerCapture(e.pointerId);
  };
  canvas.onpointerup = e => {
    if (!drag) return;
    const [a, b] = drag.range;
    const delta = (drag.x - e.clientX) / canvas.clientWidth * (b - a);
    if (Math.abs(e.clientX - drag.x) > 3) setRange(a + delta, b + delta);
    drag = null;
  };
  canvas.onpointercancel = () => { drag = null; };
  canvas.onpointermove = e => {
    if (!drag) {
      const [a, b] = bounds();
      seek(a + e.offsetX / canvas.clientWidth * (b - a));
    }
  };
}

function seek(t) {
  time = t;
  if (el('fl-timeline')) el('fl-timeline').value = t;
  draw();
}

function drawOverlay(min, max, span) {
  const wrap = el('fl-overlay-wrap');
  const canvas = el('fl-overlay-chart');
  if (!wrap || !canvas || !result) return;
  const show = Boolean(el('fl-overlay')?.checked && result.channels.length >= 2);
  wrap.hidden = !show;
  if (!show) return;
  const ctx = canvas.getContext('2d');
  const w = canvas.width, h = canvas.height;
  ctx.fillStyle = '#101923';
  ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = '#324354';
  for (let y = 20; y < h; y += 30) {
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
  }
  ctx.font = '11px monospace';
  ctx.fillStyle = '#a5b5c3';
  for (let i = 0; i <= 4; i++) {
    const tx = i * w / 4;
    ctx.beginPath(); ctx.moveTo(tx, 0); ctx.lineTo(tx, h - 15); ctx.stroke();
    ctx.fillText((min + i * span / 4).toFixed(1) + 's', Math.min(w - 44, tx + 3), h - 2);
  }
  const legend = [];
  result.channels.forEach((c, idx) => {
    const s = c.statistics;
    if (!s) return;
    const color = PALETTE[idx % PALETTE.length];
    const range = Math.max(1e-9, s.max - s.min);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    c.points.forEach(([t, v], j) => {
      const x = (t - min) / span * w;
      const y = h - 18 - (v - s.min) / range * (h - 28);
      if (j) ctx.lineTo(x, y); else ctx.moveTo(x, y);
    });
    ctx.stroke();
    legend.push(`<span style="color:${color}">■ ${escapeHtml(c.name)}</span>`);
  });
  ctx.lineWidth = 1;
  const cx = (time - min) / span * w;
  ctx.strokeStyle = '#e6b65e';
  ctx.beginPath(); ctx.moveTo(cx, 0); ctx.lineTo(cx, h); ctx.stroke();
  if (el('fl-overlay-legend')) el('fl-overlay-legend').innerHTML = legend.join(' &nbsp; ');
}

function draw() {
  if (!result || !el('fl-time')) return;
  const min = Number(el('fl-start').value);
  const max = Number(el('fl-end').value);
  const span = Math.max(0.001, max - min);
  el('fl-time').textContent = fmt(time) + ' s';
  drawOverlay(min, max, span);

  result.channels.forEach((c, i) => {
    const canvas = el('fl-charts').querySelector(`[data-chart="${i}"]`);
    if (!canvas) return;
    const ctx = canvas.getContext('2d'), w = canvas.width, h = canvas.height, s = c.statistics;
    ctx.fillStyle = '#101923';
    ctx.fillRect(0, 0, w, h);
    if (!s) return;
    ctx.strokeStyle = '#324354';
    for (let y = 20; y < h; y += 30) {
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
    }
    ctx.font = '11px monospace';
    ctx.fillStyle = '#a5b5c3';
    for (let k = 0; k <= 4; k++) {
      const tx = k * w / 4;
      ctx.beginPath(); ctx.moveTo(tx, 0); ctx.lineTo(tx, h - 15); ctx.stroke();
      ctx.fillText((min + k * span / 4).toFixed(1) + 's', Math.min(w - 44, tx + 3), h - 2);
    }
    ctx.strokeStyle = '#e29b58';
    for (const e of result.events) {
      const ex = (e.time_s - min) / span * w;
      if (ex >= 0 && ex <= w) {
        ctx.beginPath(); ctx.moveTo(ex, 0); ctx.lineTo(ex, h - 15); ctx.stroke();
      }
    }
    const range = Math.max(1e-9, s.max - s.min);
    ctx.strokeStyle = PALETTE[i % PALETTE.length];
    ctx.beginPath();
    c.points.forEach(([t, v], j) => {
      const x = (t - min) / span * w;
      const y = h - 10 - (v - s.min) / range * (h - 20);
      if (j) ctx.lineTo(x, y); else ctx.moveTo(x, y);
    });
    ctx.stroke();
    const x = (time - min) / span * w;
    ctx.strokeStyle = '#e6b65e';
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
    const near = c.points.reduce((b, p) => !b || Math.abs(p[0] - time) < Math.abs(b[0] - time) ? p : b, null);
    el(`fl-stat-${i}`).textContent =
      `Min ${fmt(s.min, 4)} · Max ${fmt(s.max, 4)} · Mean ${fmt(s.mean, 4)} · RMS ${fmt(s.rms, 4)} · 游标 ${fmt(near?.[1], 4)}`;
  });

  const find = k => result.channels.find(c => c.name === k)?.points;
  const hasSsMotion = Boolean(find('ss_motion[0].x') && find('ss_motion[0].y') && find('ss_motion[0].z'));
  const isPx4 = !hasSsMotion;
  el('fl-frame').textContent = isPx4
    ? '历史轨迹 · PX4 local NED → ENU (局部原点)'
    : '历史轨迹 · SkySentinel ULog · world (ENU)';
  const prefix = isPx4 ? 'vehicle_local_position[0].' : 'ss_motion[0].';
  const x = find(prefix + 'x'), y = find(prefix + 'y'), z = find(prefix + 'z');
  if (x && y && z && x.length && x.length === y.length && x.length === z.length &&
      x.every((p, i) => p[0] === y[i][0] && p[0] === z[i][0])) {
    const trajectory = x.map((p, i) => ({
      x: isPx4 ? y[i][1] : p[1],
      y: isPx4 ? p[1] : y[i][1],
      z: isPx4 ? -z[i][1] : z[i][1],
      t: p[0],
    }));
    const pose = trajectory.reduce((b, p) => Math.abs(p.t - time) < Math.abs(b.t - time) ? p : b, trajectory[0]);
    const nearest = points => points?.reduce((b, p) => !b || Math.abs(p[0] - time) < Math.abs(b[0] - time) ? p : b, null)?.[1];
    const anglePrefix = isPx4 ? 'vehicle_attitude[0].derived_' : 'ss_motion[0].';
    const roll = nearest(find(anglePrefix + 'roll'));
    const pitch = nearest(find(anglePrefix + 'pitch'));
    const yaw = nearest(find(anglePrefix + 'yaw'));
    let motion = { world_pose: pose };
    if ([roll, pitch, yaw].every(Number.isFinite)) {
      const enuYaw = isPx4 ? Math.PI / 2 - yaw : yaw;
      const enuPitch = isPx4 ? -pitch : pitch;
      motion = {
        ...motion,
        orientation: { x: 0, y: 0, z: Math.sin(enuYaw / 2), w: Math.cos(enuYaw / 2) },
        attitude: { roll, pitch: enuPitch, yaw: enuYaw },
      };
    }
    if (!map.center) {
      map.center = { x: pose.x, y: pose.y };
      const extent = Math.max(1, ...trajectory.map(p => Math.hypot(p.x - pose.x, p.y - pose.y, p.z - pose.z)));
      map.scale = Math.min(100, Math.max(5, 120 / extent));
    }
    const planned = !isPx4
      ? result.events.filter(e => e.source === 'plan' && e.time_s <= time && e.payload?.feasible && e.payload.start).at(-1)?.payload
      : null;
    map.draw(el('fl-map'), {
      data: { motion, world_trajectory: trajectory.filter(p => p.t <= time) },
      plan: planned,
      historical: true,
      page: 'flight',
      waypoints: [],
      targets: [],
    });
  } else {
    const ctx = el('fl-map').getContext('2d');
    ctx.clearRect(0, 0, 700, 290);
    ctx.fillStyle = '#a5b5c3';
    ctx.fillText('请选择同一位置源的 X / Y / Z 通道进行回放（如 ss_motion[0].x/y/z）', 20, 40);
  }
}

export function bindFlightLog() {
  clearInterval(timer);
  clearTimeout(rangeTimer);
  timer = null;
  if (!el('fl-list')) { version++; return; }
  el('fl-refresh').onclick = refresh;
  el('fl-field-search').oninput = e => renderFieldOptions(e.target.value);
  el('fl-overlay').onchange = () => {
    if (result) {
      const min = Number(el('fl-start').value);
      const max = Number(el('fl-end').value);
      drawOverlay(min, max, Math.max(0.001, max - min));
    }
  };
  el('fl-file').onchange = async e => {
    const f = e.target.files[0];
    if (!f) return;
    if (!f.name.toLowerCase().endsWith('.ulg')) {
      return message('仅支持导入 PX4 / SkySentinel 标准 .ulg 文件');
    }
    try {
      message('正在导入 ' + f.name);
      const r = await request(`${api}/import`, {
        method: 'POST',
        headers: { 'X-Log-Name': encodeURIComponent(f.name), 'Content-Type': 'application/octet-stream' },
        body: f,
      });
      await refresh();
      choose(r.id);
    } catch (err) {
      message(err.message);
    }
  };
  el('fl-load').onclick = load;
  el('fl-reset-range').onclick = () => { if (selected) setRange(0, selected.duration_s); };
  el('fl-verify').onclick = async () => {
    if (!selected) return;
    try {
      message((await request(`${api}/${selected.id}/verify`)).valid ? 'SHA-256 校验通过' : '完整性校验失败');
    } catch (err) {
      message(err.message);
    }
  };
  el('fl-timeline').oninput = e => seek(Number(e.target.value));
  el('fl-play').onclick = () => {
    if (timer) { clearInterval(timer); timer = null; return; }
    if (!result) return;
    timer = setInterval(() => {
      const end = Number(el('fl-end').value);
      if (time >= end) { clearInterval(timer); timer = null; return; }
      seek(Math.min(end, time + 0.1 * Number(el('fl-rate').value)));
    }, 100);
  };
  refresh();
}

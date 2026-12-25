// 高性能 2D/3D 地图渲染器 + 三态安全图层 + 探索区域交互 + 真实 Iris 3D 无人机网格

function decodeInt8Base64(b64) {
  const bin = atob(b64);
  const out = new Int8Array(bin.length);
  for (let i = 0; i < bin.length; i++) {
    const v = bin.charCodeAt(i);
    out[i] = v > 127 ? v - 256 : v;
  }
  return out;
}

export function pointInPolygon(pt, poly) {
  if (!poly || poly.length < 3) return false;
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i].x, yi = poly[i].y;
    const xj = poly[j].x, yj = poly[j].y;
    const intersect = ((yi > pt.y) !== (yj > pt.y))
      && (pt.x < (xj - xi) * (pt.y - yi) / ((yj - yi) || 1e-9) + xi);
    if (intersect) inside = !inside;
  }
  return inside;
}

export function loadIrisMesh() {
  return fetch("/assets/iris_mesh.json")
    .then(r => (r.ok ? r.json() : null))
    .catch(() => null);
}

// 渲染真实 PX4 Iris 3D 网格（含 4 旋翼、Mid-360 雷达与前向相机）
export function drawIrisModel(ctx, cx, cy, sizePx, yawRad, pitchRad = 0, rollRad = 0, mesh = null, spinPhase = 0, viewPitch = 0.62) {
  ctx.save();
  if (!mesh || !mesh.vertices || !mesh.faces) {
    // 兜底简洁四旋翼图标
    ctx.translate(cx, cy);
    ctx.rotate(-yawRad);
    ctx.strokeStyle = "#22b8cf";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-sizePx * 0.4, -sizePx * 0.4);
    ctx.lineTo(sizePx * 0.4, sizePx * 0.4);
    ctx.moveTo(sizePx * 0.4, -sizePx * 0.4);
    ctx.lineTo(-sizePx * 0.4, sizePx * 0.4);
    ctx.stroke();
    ctx.fillStyle = "#e6edf3";
    ctx.beginPath();
    ctx.moveTo(sizePx * 0.55, 0);
    ctx.lineTo(-sizePx * 0.3, -sizePx * 0.2);
    ctx.lineTo(-sizePx * 0.3, sizePx * 0.2);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
    return;
  }

  const cyaw = Math.cos(yawRad), syaw = Math.sin(yawRad);
  const cp = Math.cos(pitchRad), sp = Math.sin(pitchRad);
  const cr = Math.cos(rollRad), sr = Math.sin(rollRad);
  const cv = Math.cos(viewPitch), sv = Math.sin(viewPitch);
  const scale = sizePx / 0.56;

  const project3 = (vx, vy, vz) => {
    // Body Roll -> Pitch -> Yaw
    const y1 = vy * cr - vz * sr;
    const z1 = vy * sr + vz * cr;
    const x2 = vx * cp + z1 * sp;
    const z2 = -vx * sp + z1 * cp;
    const wx = x2 * cyaw - y1 * syaw;
    const wy = x2 * syaw + y1 * cyaw;
    const wz = z2;
    // Camera pitch projection
    const sy = wy * cv + wz * sv;
    const sz = -wy * sv + wz * cv;
    return [cx + wx * scale, cy - sy * scale, sz];
  };

  // 使用采样面加速（每隔 3 面画 1 面，保持机身轮廓与细节且保持 60fps）
  const step = mesh.faces.length > 2600 ? 3 : 1;
  const projected = new Array(mesh.vertices.length);
  for (let i = 0; i < mesh.vertices.length; i++) {
    const v = mesh.vertices[i];
    projected[i] = project3(v[0], v[1], v[2]);
  }

  const drawList = [];
  for (let i = 0; i < mesh.faces.length; i += step) {
    const f = mesh.faces[i];
    const a = projected[f[0]], b = projected[f[1]], c = projected[f[2]];
    const zAvg = (a[2] + b[2] + c[2]) / 3;
    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    const nlen = Math.hypot(nx, ny, nz) || 1;
    const light = Math.max(0.25, Math.min(1.0, (nx * 0.35 + ny * -0.45 + nz * 0.82) / nlen * 0.65 + 0.45));
    drawList.push([zAvg, a, b, c, light]);
  }
  drawList.sort((p, q) => p[0] - q[0]);

  for (let i = 0; i < drawList.length; i++) {
    const [, a, b, c, l] = drawList[i];
    const r = Math.round(38 + l * 92);
    const g = Math.round(49 + l * 106);
    const bl = Math.round(64 + l * 116);
    ctx.fillStyle = `rgb(${r},${g},${bl})`;
    ctx.beginPath();
    ctx.moveTo(a[0], a[1]);
    ctx.lineTo(b[0], b[1]);
    ctx.lineTo(c[0], c[1]);
    ctx.closePath();
    ctx.fill();
  }

  // 绘制 4 个旋翼圆盘与桨叶
  (mesh.rotors || []).forEach((rotor, idx) => {
    const [rx, ry] = project3(rotor.pos[0], rotor.pos[1], rotor.pos[2]);
    const pr = rotor.r * scale;
    const isFront = rotor.pos[0] > 0;
    ctx.save();
    ctx.translate(rx, ry);
    ctx.fillStyle = isFront ? "rgba(34, 184, 207, 0.16)" : "rgba(148, 163, 184, 0.14)";
    ctx.strokeStyle = isFront ? "rgba(34, 184, 207, 0.72)" : "rgba(148, 163, 184, 0.50)";
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.ellipse(0, 0, pr, pr * Math.max(0.32, Math.abs(cv)), 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    // 旋转桨叶
    const dir = rotor.dir === "cw" ? 1 : -1;
    const ang = spinPhase * dir + idx * 0.9;
    ctx.strokeStyle = isFront ? "#5eead4" : "#cbd5e1";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(Math.cos(ang) * -pr * 0.9, Math.sin(ang) * -pr * 0.9 * Math.max(0.32, Math.abs(cv)));
    ctx.lineTo(Math.cos(ang) * pr * 0.9, Math.sin(ang) * pr * 0.9 * Math.max(0.32, Math.abs(cv)));
    ctx.stroke();
    ctx.restore();
  });

  // 绘制 Mid-360 激光雷达顶部传感器
  if (mesh.lidar) {
    const [lx, ly] = project3(mesh.lidar.pos[0], mesh.lidar.pos[1], mesh.lidar.pos[2]);
    ctx.fillStyle = "#e59a28";
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(lx, ly, Math.max(3, mesh.lidar.r * scale * 0.9), 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }

  // 前向 RGB 相机与视向箭头
  if (mesh.camera) {
    const [camX, camY] = project3(mesh.camera.pos[0], mesh.camera.pos[1], mesh.camera.pos[2]);
    const [tipX, tipY] = project3(mesh.camera.pos[0] + 0.16, 0, 0);
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(camX, camY);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();
    ctx.fillStyle = "#38bdf8";
    ctx.beginPath();
    ctx.arc(camX, camY, Math.max(2.5, scale * 0.028), 0, Math.PI * 2);
    ctx.fill();
  }
  ctx.restore();
}

export class TacticalMap {
  constructor() {
    this.view = "2D"; // "2D" | "3D"
    this.center = null;
    this.scale = 42; // pixels per meter
    this.yaw3d = 0.72;
    this.pitch3d = 0.62;
    this.layersData = null; // decoded {map_version, width, height, resolution, origin_world, bounds_world, layers: [{z_world, data}]}
    this.selectedZ = null;
    this.showSafe = true;
    this.showUnknown = true;
    this.showCloud = true;
    this.showTrajectory = true;
    this.showExploreZone = true;
    this.layerCanvasCache = new Map();
    this.irisMesh = null;
    this.dragging = null;
  }

  setIrisMesh(mesh) {
    this.irisMesh = mesh;
  }

  setLayersPayload(payload) {
    if (!payload || !payload.available || !Array.isArray(payload.layers) || !payload.layers.length) return;
    const hasDecodedData = Boolean(this.layersData?.layers?.some(l => l.data));
    if (this.layersData?.map_version === payload.map_version && hasDecodedData) return;
    const layers = payload.layers.map(item => ({
      z_cam: item.z_cam,
      z_world: Number(item.z_world),
      free_cells: item.free_cells,
      occupied_cells: item.occupied_cells,
      unknown_cells: item.unknown_cells,
      data: item.raw_b64 ? decodeInt8Base64(item.raw_b64) : null,
    }));
    this.layersData = {
      map_version: payload.map_version,
      resolution: Number(payload.resolution),
      width: Number(payload.width),
      height: Number(payload.height),
      origin_world: payload.origin_world,
      bounds_world: payload.bounds_world,
      robot_radius_m: Number(payload.robot_radius_m || 0.454),
      default_z_world: Number(payload.default_z_world || layers[layers.length - 1].z_world),
      layers,
    };
    this.layerCanvasCache.clear();
    if (this.selectedZ === null || !layers.some(l => Math.abs(l.z_world - this.selectedZ) < 0.05)) {
      this.selectedZ = this.layersData.default_z_world;
    }
  }

  clearMap() {
    this.layersData = null;
    this.selectedZ = null;
    this.layerCanvasCache.clear();
  }

  activeLayer() {
    if (!this.layersData?.layers?.length) return null;
    const target = this.selectedZ ?? this.layersData.default_z_world;
    return this.layersData.layers.reduce((best, cur) =>
      Math.abs(cur.z_world - target) < Math.abs(best.z_world - target) ? cur : best,
    );
  }

  validatePoint(pt) {
    if (!pt || !["x", "y", "z"].every(k => Number.isFinite(Number(pt[k])))) {
      return { ok: false, code: "invalid", label: "坐标无效" };
    }
    if (!this.layersData) {
      return { ok: true, code: "no_map", label: "待地图加载" };
    }
    const { bounds_world: b, origin_world: o, resolution: res, width: w, height: h, layers } = this.layersData;
    const x = Number(pt.x), y = Number(pt.y), z = Number(pt.z);
    if (z < b.z_min_slice - 0.001 || z > b.z_max_slice + 0.001) {
      return { ok: false, code: "altitude_out_of_range", label: `高度超限 (${b.z_min_slice.toFixed(2)}–${b.z_max_slice.toFixed(2)} m)` };
    }
    const layer = layers.reduce((best, cur) =>
      Math.abs(cur.z_world - z) < Math.abs(best.z_world - z) ? cur : best,
    );
    const ix = Math.floor((x - o[0]) / res);
    const iy = Math.floor((y - o[1]) / res);
    if (ix < 0 || ix >= w || iy < 0 || iy >= h) {
      return { ok: false, code: "out_of_bounds", label: "超出地图范围" };
    }
    if (!layer.data) return { ok: false, code: "no_layer_data", label: "栅格未就绪" };
    const val = layer.data[iy * w + ix];
    if (val === 0) return { ok: true, code: "ok", label: "安全可通行" };
    if (val === 100) return { ok: false, code: "in_occupied", label: "障碍物内部" };
    return { ok: false, code: "in_unknown", label: "未知或净空不足" };
  }

  fitToMapOrPose(canvas, motion) {
    const w = canvas?.clientWidth || 800;
    const h = canvas?.clientHeight || 520;
    if (this.layersData?.bounds_world) {
      const b = this.layersData.bounds_world;
      const mw = Math.max(2, b.x_max - b.x_min);
      const mh = Math.max(2, b.y_max - b.y_min);
      this.center = { x: (b.x_min + b.x_max) / 2, y: (b.y_min + b.y_max) / 2 };
      this.scale = Math.max(12, Math.min((w * 0.84) / mw, (h * 0.82) / mh));
    } else if (motion?.world_pose) {
      this.center = { x: motion.world_pose.x, y: motion.world_pose.y };
      this.scale = Math.max(28, Math.min(w, h) / 10);
    } else {
      this.center = { x: 14, y: 18 };
      this.scale = 36;
    }
  }

  focusDrone(motion) {
    if (motion?.world_pose) {
      this.center = { x: motion.world_pose.x, y: motion.world_pose.y };
    }
  }

  ensureLayerCanvas(layer) {
    const key = `${this.layersData.map_version}:${layer.z_world}:${this.showSafe}:${this.showUnknown}`;
    if (this.layerCanvasCache.has(key)) return this.layerCanvasCache.get(key);
    const { width: w, height: h } = this.layersData;
    const off = document.createElement("canvas");
    off.width = w;
    off.height = h;
    const octx = off.getContext("2d");
    const img = octx.createImageData(w, h);
    const d = img.data;
    const cells = layer.data;
    if (cells) {
      for (let iy = 0; iy < h; iy++) {
        // Flip Y so row 0 (min Y) is drawn at bottom of offscreen canvas
        const dstRow = h - 1 - iy;
        for (let ix = 0; ix < w; ix++) {
          const val = cells[iy * w + ix];
          const p = (dstRow * w + ix) * 4;
          if (val === 0 && this.showSafe) {
            // FREE: 高可读柔和翡翠绿
            d[p] = 28; d[p + 1] = 115; d[p + 2] = 86; d[p + 3] = 165;
          } else if (val === 100) {
            // OCCUPIED: 珊瑚红墙体/障碍物
            d[p] = 214; d[p + 1] = 74; d[p + 2] = 82; d[p + 3] = 225;
          } else if (val === -1 && this.showUnknown) {
            // UNKNOWN / 净空不足: 深石板灰（明显区别于安全绿和底色）
            const checker = ((ix + iy) & 1) ? 44 : 36;
            d[p] = checker; d[p + 1] = checker + 8; d[p + 2] = checker + 20; d[p + 3] = 155;
          }
        }
      }
    }
    octx.putImageData(img, 0, 0);
    this.layerCanvasCache.set(key, off);
    return off;
  }

  getTransform(canvas, motion) {
    const w = canvas.clientWidth || 800;
    const h = canvas.clientHeight || 500;
    if (!this.center) this.fitToMapOrPose(canvas, motion);
    const c = this.center;
    const s = this.scale;
    const cy = Math.cos(this.yaw3d), sy = Math.sin(this.yaw3d);
    const cp = Math.cos(this.pitch3d), sp = Math.sin(this.pitch3d);
    return {
      w, h,
      project: (x, y, z = 0) => {
        if (this.view === "2D") {
          return [w / 2 + (x - c.x) * s, h / 2 - (y - c.y) * s];
        }
        const dx = x - c.x, dy = y - c.y;
        const rx = dx * cy - dy * sy;
        const ry = dx * sy + dy * cy;
        return [w / 2 + rx * s, h * 0.62 - (ry * sp + (z - 1.2) * cp) * s];
      },
      unproject: (px, py) => [c.x + (px - w / 2) / s, c.y - (py - h / 2) / s],
    };
  }

  draw(canvas, state) {
    if (!canvas) return;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    // 实体深石墨底色与米制参考网格
    ctx.fillStyle = "#0b111a";
    ctx.fillRect(0, 0, w, h);

    const motion = state.data?.motion;
    const tf = this.getTransform(canvas, motion);

    // 米制背景网格
    if (this.view === "2D") {
      const step = this.scale < 16 ? 5 : this.scale < 36 ? 2 : 1;
      const [xMin, yMax] = tf.unproject(0, 0);
      const [xMax, yMin] = tf.unproject(w, h);
      ctx.strokeStyle = "rgba(148, 163, 184, 0.08)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let gx = Math.floor(xMin / step) * step; gx <= xMax; gx += step) {
        const [sx] = tf.project(gx, 0);
        ctx.moveTo(sx, 0); ctx.lineTo(sx, h);
      }
      for (let gy = Math.floor(yMin / step) * step; gy <= yMax; gy += step) {
        const [, sy] = tf.project(0, gy);
        ctx.moveTo(0, sy); ctx.lineTo(w, sy);
      }
      ctx.stroke();
    }

    // 1. 三态多层导航地图（与后台 Volume 100% 同源）
    const layer = this.activeLayer();
    if (this.layersData && layer && this.view === "2D") {
      const off = this.ensureLayerCanvas(layer);
      const o = this.layersData.origin_world;
      const b = this.layersData.bounds_world;
      const [sx0, sy0] = tf.project(o[0], o[1] + this.layersData.height * this.layersData.resolution);
      const [sx1, sy1] = tf.project(o[0] + this.layersData.width * this.layersData.resolution, o[1]);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(off, sx0, sy0, sx1 - sx0, sy1 - sy0);

      // 有效地图边界虚线框
      ctx.save();
      ctx.strokeStyle = "rgba(34, 184, 207, 0.65)";
      ctx.setLineDash([6, 4]);
      ctx.lineWidth = 1.5;
      ctx.strokeRect(sx0, sy0, sx1 - sx0, sy1 - sy0);
      ctx.setLineDash([]);
      ctx.fillStyle = "rgba(34, 184, 207, 0.85)";
      ctx.font = "11px monospace";
      const labelX = Math.max(10, sx0 + 6);
      const labelY = Math.max(54, sy0 < 66 ? Math.min(sy1 - 8, sy0 + 16) : sy0 - 6);
      ctx.fillText(`地图有效范围 X[${b.x_min.toFixed(1)}, ${b.x_max.toFixed(1)}] Y[${b.y_min.toFixed(1)}, ${b.y_max.toFixed(1)}]`, labelX, labelY);
      ctx.restore();
    } else if (this.layersData && layer && this.view === "3D") {
      // 3D 模式下绘制地图边界底框 + 占据体素
      const b = this.layersData.bounds_world;
      const z = layer.z_world;
      const corners = [
        tf.project(b.x_min, b.y_min, z), tf.project(b.x_max, b.y_min, z),
        tf.project(b.x_max, b.y_max, z), tf.project(b.x_min, b.y_max, z),
      ];
      ctx.strokeStyle = "rgba(34, 184, 207, 0.5)";
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      corners.forEach((c, i) => ctx[i ? "lineTo" : "moveTo"](c[0], c[1]));
      ctx.closePath();
      ctx.stroke();

      if (layer.data) {
        const { width: mw, height: mh, resolution: res, origin_world: o } = this.layersData;
        ctx.fillStyle = "rgba(214, 74, 82, 0.45)";
        for (let iy = 0; iy < mh; iy++) {
          for (let ix = 0; ix < mw; ix++) {
            if (layer.data[iy * mw + ix] !== 100) continue;
            const [px, py] = tf.project(o[0] + (ix + 0.5) * res, o[1] + (iy + 0.5) * res, z);
            ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
          }
        }
      }
    } else if (state.data?.map_slice) {
      // 兜底：若尚无多层切片，显示单层占据体素
      const map = state.data.map_slice;
      const [ox, oy, mz] = map.origin;
      const cell = map.resolution;
      ctx.fillStyle = "rgba(214, 74, 82, 0.72)";
      for (const idx of map.occupied || []) {
        const x = ox + (idx % map.width) * cell;
        const y = oy + Math.floor(idx / map.width) * cell;
        const [px, py] = tf.project(x, y, mz);
        const [px2, py2] = tf.project(x + cell, y + cell, mz);
        ctx.fillRect(px, py2, Math.max(1.5, px2 - px), Math.max(1.5, py - py2));
      }
    }

    // 2. 探索区域：先绘制允许绘制的物理边界参考框，再绘制用户选定区域
    if (state.page === "explore" && state.exploreBounds && this.view === "2D") {
      const eb = state.exploreBounds;
      const [ex0, ey0] = tf.project(eb.x_min, eb.y_max, 1.5);
      const [ex1, ey1] = tf.project(eb.x_max, eb.y_min, 1.5);
      const w = ex1 - ex0, h = ey1 - ey0;
      const maxArea = ((eb.x_max - eb.x_min) * (eb.y_max - eb.y_min)).toFixed(0);
      ctx.save();
      ctx.fillStyle = "rgba(229, 154, 40, 0.05)";
      ctx.fillRect(ex0, ey0, w, h);
      ctx.strokeStyle = "rgba(229, 154, 40, 0.85)";
      ctx.setLineDash([6, 4]);
      ctx.lineWidth = 1.5;
      ctx.strokeRect(ex0, ey0, w, h);
      ctx.setLineDash([]);
      ctx.fillStyle = "rgba(245, 194, 107, 0.95)";
      ctx.font = "11px monospace";
      const labelY = ey0 < 66 ? Math.min(ey1 - 8, ey0 + 16) : ey0 - 6;
      ctx.fillText(`可绘制探索范围 X[${eb.x_min.toFixed(1)}, ${eb.x_max.toFixed(1)}] Y[${eb.y_min.toFixed(1)}, ${eb.y_max.toFixed(1)}] (最大 ${maxArea} m²)`, ex0 + 6, labelY);
      ctx.restore();
    }

    // 2b. 用户绘制的探索区域多边形/矩形覆盖层
    if (this.showExploreZone && state.exploreZone && state.exploreZone.points?.length >= 2) {
      const pts = state.exploreZone.points;
      ctx.save();
      ctx.beginPath();
      pts.forEach((p, i) => {
        const [px, py] = tf.project(p.x, p.y, p.z ?? 1.5);
        ctx[i ? "lineTo" : "moveTo"](px, py);
      });
      if (pts.length >= 3) {
        ctx.closePath();
        ctx.fillStyle = state.exploreZone.valid !== false
          ? "rgba(45, 212, 191, 0.14)"
          : "rgba(224, 82, 82, 0.16)";
        ctx.fill();
      }
      ctx.strokeStyle = state.exploreZone.valid !== false ? "#2dd4bf" : "#e05252";
      ctx.setLineDash([8, 4]);
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.setLineDash([]);
      if (this.view === "2D") {
        pts.forEach((p, i) => {
          const [px, py] = tf.project(p.x, p.y, 1.5);
          ctx.fillStyle = "#0b111a";
          ctx.strokeStyle = "#2dd4bf";
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.arc(px, py, 5, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
          ctx.fillStyle = "#99f6e4";
          ctx.font = "10px monospace";
          ctx.fillText(`E${i + 1}`, px + 7, py - 5);
        });
      }
      ctx.restore();
    }

    // 3. 实时点云
    if (this.showCloud && state.data?.pointcloud?.points?.length) {
      ctx.fillStyle = "rgba(229, 154, 40, 0.78)";
      for (const p of state.data.pointcloud.points) {
        const [px, py] = tf.project(p[0], p[1], p[2]);
        ctx.fillRect(px, py, 2, 2);
      }
    }

    // 4. 巡检设备目标点
    (state.targets || []).forEach(target => {
      const pos = target.world_position || target.observation_pose;
      if (!pos || pos.length < 2) return;
      const [tx, ty] = tf.project(pos[0], pos[1], pos[2] ?? 1.5);
      const selected = state.selected?.has(target.device_id);
      ctx.save();
      ctx.fillStyle = selected ? "#22b8cf" : "#e59a28";
      ctx.strokeStyle = "#0b111a";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(tx, ty, 6, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#f1f5f9";
      ctx.font = "bold 11px sans-serif";
      ctx.fillText(target.device_id, tx + 9, ty + 4);
      ctx.restore();
    });

    // 5. 实际飞行轨迹
    const drawPath = (pts, color, width = 2.2, dashed = false) => {
      const valid = (pts || []).filter((p) =>
        p && Number.isFinite(p.x) && Number.isFinite(p.y) &&
        !(Math.abs(p.x) < 1e-4 && Math.abs(p.y) < 1e-4)
      );
      if (valid.length < 2) return;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      if (dashed) ctx.setLineDash([7, 5]);
      ctx.beginPath();
      let prev = null;
      valid.forEach((p) => {
        const [px, py] = tf.project(p.x, p.y, p.z ?? 1.5);
        const jump = prev && Math.hypot(p.x - prev.x, p.y - prev.y) > 5.0;
        ctx[!prev || jump ? "moveTo" : "lineTo"](px, py);
        prev = p;
      });
      ctx.stroke();
      ctx.restore();
    };
    if (this.showTrajectory) {
      drawPath(state.data?.world_trajectory || [], "#2fbf71", 2.2);
    }

    // 6. 规划预览路径 / 已激活航线
    const route = state.plan || state.activeRoute;
    if (route && motion) {
      const isActive = Boolean(state.activeRoute && route === state.activeRoute);
      drawPath([route.start || motion.world_pose, ...(route.waypoints || [])], isActive ? "#22b8cf" : "#38bdf8", 2.8, !isActive);
    }

    // 7. 航点与实时安全校验状态
    const pulse = (Math.sin(performance.now() / 220) + 1) * 0.5;
    (state.waypoints || []).forEach((wp, idx) => {
      if (!Number.isFinite(wp.x) || !Number.isFinite(wp.y) || !Number.isFinite(wp.z)) return;
      const check = this.validatePoint(wp);
      const isFailed = state.failedWaypointIndex === idx + 1;
      const [wx, wy] = tf.project(wp.x, wp.y, wp.z);
      ctx.save();
      if (isFailed || !check.ok) {
        ctx.strokeStyle = `rgba(224, 82, 82, ${0.45 + 0.45 * pulse})`;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(wx, wy, 10 + pulse * 5, 0, Math.PI * 2);
        ctx.stroke();
      }
      ctx.fillStyle = isFailed || !check.ok ? "#e05252" : "#22b8cf";
      ctx.strokeStyle = "#0b111a";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(wx, wy, 7, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#0b111a";
      ctx.font = "bold 9px sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(String(idx + 1), wx, wy);
      ctx.textAlign = "left";
      ctx.textBaseline = "alphabetic";
      ctx.fillStyle = isFailed || !check.ok ? "#fca5a5" : "#e2e8f0";
      ctx.font = "11px monospace";
      ctx.fillText(`WP${idx + 1} (${wp.z.toFixed(2)}m)`, wx + 10, wy - 6);
      ctx.restore();
    });

    // 8. 无人机真实 Iris 3D 模型
    if (motion?.world_pose) {
      const p = motion.world_pose;
      const q = motion.orientation;
      const yaw = q ? Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) : 0;
      const [dx, dy] = tf.project(p.x, p.y, p.z);
      const size = Math.max(26, Math.min(54, this.scale * 0.95));
      drawIrisModel(
        ctx, dx, dy, size, yaw, 0, 0, this.irisMesh,
        performance.now() / 85,
        this.view === "2D" ? 0 : this.pitch3d,
      );
    }

    // 9. 比例尺
    if (this.view === "2D") {
      const meters = this.scale < 18 ? 5 : this.scale < 40 ? 2 : 1;
      const px = meters * this.scale;
      ctx.save();
      ctx.strokeStyle = "rgba(226, 232, 240, 0.7)";
      ctx.lineWidth = 2;
      const bx = 18, by = h - 18;
      ctx.beginPath();
      ctx.moveTo(bx, by - 4); ctx.lineTo(bx, by);
      ctx.lineTo(bx + px, by); ctx.lineTo(bx + px, by - 4);
      ctx.stroke();
      ctx.fillStyle = "rgba(226, 232, 240, 0.85)";
      ctx.font = "11px monospace";
      ctx.fillText(`${meters} m`, bx + px / 2 - 10, by - 6);
      ctx.restore();
    }
  }
}

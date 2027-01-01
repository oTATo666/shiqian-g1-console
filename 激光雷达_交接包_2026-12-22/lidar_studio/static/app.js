/* ============================================================
   LiDAR Studio — 前端
   三视图共用一条 polling 主循环：
     /api/cloud.bin    二进制点云（Float32 x,y,z,refl）-> 3D
     /api/map.bin      灰度栅格（int8）              -> 2D 地图
     /api/v1/obstacles 扇区 JSON                     -> 避障环
   点云用二进制而不是 JSON，30k 点省掉约 3 MB/帧的解析开销。
   ============================================================ */

const $ = (id) => document.getElementById(id);
const API = "";

const state = {
  view: "map",
  points: 0, total: 0, frame: 0,
  accumMode: false,
  colorByHeight: true,
  rangeLimit: 20,
  gridRes: 5,
  showFree: true,
  bwMode: true,
  showBoxes: true,
  sectors: 12,
  obstRange: 6,
  lastObstacle: null,
  lastDetections: null,
  mapMeta: null,
  deviceOnline: false,
  booted: false,
};

/* ------------------------------------------------------- 工具 --- */
function toast(msg, kind = "") {
  const el = document.createElement("div");
  el.className = "toast " + kind;
  el.textContent = msg;
  $("toasts").appendChild(el);
  setTimeout(() => {
    el.style.transition = "opacity .28s, transform .28s";
    el.style.opacity = "0";
    el.style.transform = "translateX(14px)";
    setTimeout(() => el.remove(), 300);
  }, 2600);
}

function fmt(n) {
  if (n == null || isNaN(n)) return "–";
  if (n >= 1e6) return (n / 1e6).toFixed(2) + "M";
  if (n >= 1e4) return (n / 1e3).toFixed(1) + "k";
  return String(Math.round(n));
}

async function getJSON(url) {
  const r = await fetch(API + url, { cache: "no-store" });
  if (!r.ok) throw new Error(`${url} -> ${r.status}`);
  return r.json();
}

async function postJSON(url, body) {
  const r = await fetch(API + url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body || {}),
  });
  return r.json();
}

/* ================================================================
   Three.js 3D 视图
   ================================================================ */
const V3 = {
  ready: false, renderer: null, scene: null, camera: null,
  points: null, geom: null, mat: null, grid: null, axes: null,
  camDist: 14, camTheta: 0.72, camPhi: 1.05, target: null,
  drag: null, maxBuf: 400000,
};

function init3D() {
  const cv = $("view3d");
  if (!window.THREE) {
    toast("three.js 未加载，3D 视图不可用", "err");
    return;
  }
  const renderer = new THREE.WebGLRenderer({
    canvas: cv, antialias: true, alpha: false, powerPreference: "high-performance",
  });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setClearColor(0x0b1116, 1);

  const scene = new THREE.Scene();
  scene.fog = new THREE.FogExp2(0x0b1116, 0.021);

  const camera = new THREE.PerspectiveCamera(52, 1, 0.05, 500);

  // 地面参考网格
  const grid = new THREE.GridHelper(40, 40, 0x1d3a3f, 0x122227);
  grid.material.transparent = true;
  grid.material.opacity = 0.55;
  grid.position.y = 0;
  scene.add(grid);

  // 雷达本体标记（原点）
  const axes = new THREE.Group();
  const ringGeo = new THREE.RingGeometry(0.16, 0.21, 40);
  const ringMat = new THREE.MeshBasicMaterial({
    color: 0x2ee6c5, side: THREE.DoubleSide, transparent: true, opacity: 0.85,
  });
  const ring = new THREE.Mesh(ringGeo, ringMat);
  ring.rotation.x = -Math.PI / 2;
  axes.add(ring);

  // 正前方箭头
  const coneGeo = new THREE.ConeGeometry(0.075, 0.26, 12);
  const coneMat = new THREE.MeshBasicMaterial({ color: 0x2ee6c5 });
  const cone = new THREE.Mesh(coneGeo, coneMat);
  cone.rotation.z = -Math.PI / 2;
  cone.position.set(0.42, 0, 0);
  axes.add(cone);
  scene.add(axes);

  // 点云容器：预分配缓冲，避免每帧重建 geometry
  const geom = new THREE.BufferGeometry();
  const pos = new Float32Array(V3.maxBuf * 3);
  const col = new Float32Array(V3.maxBuf * 3);
  geom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
  geom.setAttribute("color", new THREE.BufferAttribute(col, 3));
  geom.setDrawRange(0, 0);

  const mat = new THREE.PointsMaterial({
    size: 0.055, vertexColors: true, sizeAttenuation: true,
    transparent: true, opacity: 0.92, depthWrite: true,
    blending: THREE.NormalBlending,
  });
  const points = new THREE.Points(geom, mat);
  points.frustumCulled = false;
  scene.add(points);

  Object.assign(V3, {
    ready: true, renderer, scene, camera, points, geom, mat,
    grid, axes, target: new THREE.Vector3(0, 0.4, 0),
  });

  bindCamera(cv);
  resize3D();
  window.addEventListener("resize", resize3D);
  animate3D();
}

function resize3D() {
  if (!V3.ready) return;
  const cv = $("view3d");
  const w = cv.clientWidth || 1, h = cv.clientHeight || 1;
  V3.renderer.setSize(w, h, false);
  V3.camera.aspect = w / h;
  V3.camera.updateProjectionMatrix();
}

function bindCamera(cv) {
  let last = null;

  cv.addEventListener("contextmenu", (e) => e.preventDefault());

  cv.addEventListener("pointerdown", (e) => {
    cv.setPointerCapture(e.pointerId);
    last = { x: e.clientX, y: e.clientY, btn: e.button };
    V3.drag = e.button;
  });

  cv.addEventListener("pointermove", (e) => {
    if (last == null) return;
    const dx = e.clientX - last.x, dy = e.clientY - last.y;
    last = { x: e.clientX, y: e.clientY, btn: last.btn };

    if (V3.drag === 0) {                       // 左键：旋转
      V3.camTheta -= dx * 0.006;
      V3.camPhi = Math.max(0.12, Math.min(Math.PI - 0.12, V3.camPhi - dy * 0.006));
    } else if (V3.drag === 2) {                // 右键：平移（相机平面内）
      const s = V3.camDist * 0.0011;
      const right = new THREE.Vector3().setFromMatrixColumn(V3.camera.matrix, 0);
      const up = new THREE.Vector3().setFromMatrixColumn(V3.camera.matrix, 1);
      V3.target.addScaledVector(right, -dx * s);
      V3.target.addScaledVector(up, dy * s);
    }
  });

  const end = () => { last = null; V3.drag = null; };
  cv.addEventListener("pointerup", end);
  cv.addEventListener("pointercancel", end);
  cv.addEventListener("pointerleave", end);

  cv.addEventListener("wheel", (e) => {
    e.preventDefault();
    V3.camDist = Math.max(1.2, Math.min(120, V3.camDist * (1 + Math.sign(e.deltaY) * 0.1)));
  }, { passive: false });

  cv.addEventListener("dblclick", () => {
    V3.camTheta = 0.72; V3.camPhi = 1.05; V3.camDist = 14;
    V3.target.set(0, 0.4, 0);
  });
}

function animate3D() {
  const loop = () => {
    requestAnimationFrame(loop);
    if (!V3.ready || state.view !== "cloud") return;
    const r = V3.camDist;
    const sp = Math.sin(V3.camPhi), cp = Math.cos(V3.camPhi);
    V3.camera.position.set(
      V3.target.x + r * sp * Math.cos(V3.camTheta),
      V3.target.y + r * cp,
      V3.target.z + r * sp * Math.sin(V3.camTheta)
    );
    V3.camera.lookAt(V3.target);
    V3.renderer.render(V3.scene, V3.camera);
  };
  loop();
}

// 高度 -> 颜色：深蓝(地面) → 蓝青 → 主青绿 → 亮青 → 淡紫(高处)
// 用多段停靠点而不是两段插值，低处才有足够色差，不然地面和墙面糊成一片
const HEIGHT_STOPS = [
  [0.00, 0.10, 0.26, 0.46],
  [0.28, 0.11, 0.60, 0.80],
  [0.52, 0.18, 0.90, 0.77],
  [0.76, 0.58, 1.00, 0.88],
  [1.00, 0.74, 0.68, 1.00],
];

function colorFor(z, refl, out, o) {
  // z 跑到 -1.2 .. 1.8 之外的重叠到端点；sqrt 让地面附近色域更宽
  let t = (z + 1.2) / 3.0;
  t = t < 0 ? 0 : t > 1 ? 1 : Math.sqrt(t);

  let i = 0;
  while (i < HEIGHT_STOPS.length - 2 && t > HEIGHT_STOPS[i + 1][0]) i++;
  const a = HEIGHT_STOPS[i], b = HEIGHT_STOPS[i + 1];
  const span = b[0] - a[0] || 1;
  const k = Math.min(1, Math.max(0, (t - a[0]) / span));

  const r = a[1] + (b[1] - a[1]) * k;
  const g = a[2] + (b[2] - a[2]) * k;
  const bl = a[3] + (b[3] - a[3]) * k;

  // 反射率只做轻微明暗调制（±12%），压太狠会丢掉几何感
  const boost = 0.88 + Math.min(refl, 200) / 200 * 0.24;
  out[o] = r * boost;
  out[o + 1] = g * boost;
  out[o + 2] = bl * boost;
}

function colorForReflOnly(refl, out, o) {
  // 单色青绿，用反射率调亮度
  const k = 0.35 + Math.min(refl, 220) / 220 * 0.65;
  out[o] = 0.16 * k;
  out[o + 1] = 0.90 * k;
  out[o + 2] = 0.82 * k;
}

function uploadCloud(buf, n) {
  if (!V3.ready) return;
  const pos = V3.geom.attributes.position.array;
  const col = V3.geom.attributes.color.array;
  const lim = Math.min(n, V3.maxBuf);

  // buf 是 Float32 x,y,z,refl 交错
  for (let i = 0; i < lim; i++) {
    const s = i * 4, d = i * 3;
    pos[d] = buf[s];
    pos[d + 1] = buf[s + 2];      // three: y = up = lidar z
    pos[d + 2] = -buf[s + 1];     // three: z = -lidar y  (右手系转换)
    if (state.colorByHeight) colorFor(buf[s + 2], buf[s + 3], col, d);
    else colorForReflOnly(buf[s + 3], col, d);
  }

  V3.geom.attributes.position.needsUpdate = true;
  V3.geom.attributes.color.needsUpdate = true;
  V3.geom.setDrawRange(0, lim);
  V3.geom.computeBoundingSphere();
}

/* ================================================================
   2D Canvas 视图（测绘地图 + 避障环共用一块 canvas，按 view 切换绘制）
   ================================================================ */
const C2 = { canvas: null, ctx: null, mapImg: null, mapW: 0, mapH: 0, dpr: 1 };

function init2D() {
  C2.canvas = $("view2d");
  C2.ctx = C2.canvas.getContext("2d");
  C2.dpr = Math.min(devicePixelRatio, 2);
  window.addEventListener("resize", () => {
    if (state.view !== "cloud") draw2D();
  });
  C2.canvas.addEventListener("contextmenu", (e) => e.preventDefault());
}

function fitCanvas2D() {
  const cv = C2.canvas;
  const w = cv.clientWidth || 1, h = cv.clientHeight || 1;
  const pw = Math.round(w * C2.dpr), ph = Math.round(h * C2.dpr);
  if (cv.width !== pw || cv.height !== ph) {
    cv.width = pw; cv.height = ph;
  }
  // 用 CSS 像素坐标系绘制
  C2.ctx.setTransform(C2.dpr, 0, 0, C2.dpr, 0, 0);
  return { w, h };
}

/* ---------------- 测绘图（黑白机器视角占据栅格 + 实时目标框） ---------------- */
function drawMapView() {
  const ctx = C2.ctx;
  const { w, h } = fitCanvas2D();
  const bw = state.bwMode;

  // 黑白机器视角用浅灰底（未知区），高对比度白=可通行、黑=障碍物
  ctx.fillStyle = bw ? "#c8ccd2" : "#080d11";
  ctx.fillRect(0, 0, w, h);

  const meta = state.mapMeta;
  if (!meta) {
    drawCenterNote(ctx, w, h, "等待实时黑白栅格数据…");
    return;
  }

  const { res, origin, n, img } = meta;
  // 聚焦机器人周围 12m×12m（比 24m 全图清晰 2 倍，障碍物细节一眼看清）
  const sizeM = n * res;
  const viewM = Math.min(sizeM, 12.0);
  const scale = Math.min(w, h) * 0.92 / viewM;
  const cx = w / 2, cy = h / 2;
  const toPx = (mx, my) => [cx + (mx) * scale, cy - (my) * scale];

  if (img) {
    const tmp = document.createElement("canvas");
    tmp.width = n; tmp.height = n;
    const tctx = tmp.getContext("2d");
    const idata = tctx.createImageData(n, n);
    const d = idata.data;
    const freeAlpha = state.showFree ? (bw ? 255 : 62) : 0;
    for (let y = 0; y < n; y++) {
      const srcRow = n - 1 - y;
      for (let x = 0; x < n; x++) {
        const v = img[srcRow * n + x];
        const o = (y * n + x) * 4;
        if (v < 96) {                       // 占据（黑）
          if (bw) { d[o] = 12; d[o + 1] = 14; d[o + 2] = 18; d[o + 3] = 255; }
          else { d[o] = 74; d[o + 1] = 248; d[o + 2] = 212; d[o + 3] = 190; }
        } else if (v > 225) {               // 空闲（白）
          if (bw) { d[o] = 255; d[o + 1] = 255; d[o + 2] = 255; d[o + 3] = freeAlpha; }
          else { d[o] = 30; d[o + 1] = 120; d[o + 2] = 124; d[o + 3] = freeAlpha; }
        } else {                            // 未知（灰）
          if (bw) { d[o] = 200; d[o + 1] = 204; d[o + 2] = 210; d[o + 3] = 255; }
          else { d[o + 3] = 0; }
        }
      }
    }
    tctx.putImageData(idata, 0, 0);

    ctx.imageSmoothingEnabled = false;
    const [x0, y0] = toPx(origin, origin + sizeM);
    ctx.drawImage(tmp, x0, y0, sizeM * scale, sizeM * scale);
  }

  // 安全圈（0.55m 红虚线停障圈 + 1.20m 橙虚线警戒圈）
  ctx.save();
  ctx.setLineDash([5, 4]);
  ctx.strokeStyle = "rgba(220,38,38,0.85)";
  ctx.lineWidth = 1.6;
  ctx.beginPath(); ctx.arc(cx, cy, 0.55 * scale, 0, Math.PI * 2); ctx.stroke();
  ctx.strokeStyle = "rgba(217,119,6,0.65)";
  ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.arc(cx, cy, 1.20 * scale, 0, Math.PI * 2); ctx.stroke();
  ctx.restore();

  // 叠加机器人实时精准小点标注（不画大框遮挡白色可通行通道）
  const det = state.lastDetections;
  if (state.showBoxes && det && det.objects) {
    ctx.save();
    for (const obj of det.objects) {
      const nxy = Array.isArray(obj.near_xy) ? obj.near_xy : [obj.cx || 0, obj.cy || 0];
      const [nx, ny] = toPx(nxy[0], nxy[1]);
      const col = obj.threat === "STOP" ? "#dc2626" :
                  obj.threat === "CAUTION" ? "#ea580c" : "#2563eb";
      const isWall = !!obj.is_wall || obj.category === "wall_or_large";
      if (!isWall && Array.isArray(obj.bbox)) {
        const [bx0, by0, bx1, by1] = obj.bbox;
        const [px0, py0] = toPx(bx0, by1);
        const [px1, py1] = toPx(bx1, by0);
        const rw = Math.max(6, px1 - px0), rh = Math.max(6, py1 - py0);
        if (rw <= 52 && rh <= 52) {
          ctx.strokeStyle = col;
          ctx.lineWidth = obj.threat === "STOP" ? 1.8 : 1.2;
          ctx.strokeRect(px0, py0, rw, rh);
        }
      }
      const dotR = obj.threat === "STOP" ? 4.5 : (obj.threat === "CAUTION" ? 3.8 : 3.0);
      ctx.beginPath(); ctx.arc(nx, ny, dotR + 1.4, 0, Math.PI * 2);
      ctx.fillStyle = "#ffffff"; ctx.fill();
      ctx.beginPath(); ctx.arc(nx, ny, dotR, 0, Math.PI * 2);
      ctx.fillStyle = col; ctx.fill();
      if (obj.threat === "STOP" || obj.threat === "CAUTION" || obj.id <= 6) {
        const tag = `#${obj.id} ${obj.dist_m.toFixed(2)}m`;
        ctx.font = "bold 10.5px -apple-system, 'Microsoft YaHei', sans-serif";
        const tw = ctx.measureText(tag).width + 6;
        ctx.fillStyle = bw ? "rgba(255,255,255,0.92)" : "rgba(15,23,42,0.88)";
        ctx.fillRect(nx + 6, ny - 13, tw, 14);
        ctx.strokeStyle = col; ctx.lineWidth = 0.8;
        ctx.strokeRect(nx + 6, ny - 13, tw, 14);
        ctx.fillStyle = col;
        ctx.fillText(tag, nx + 9, ny - 2);
      }
    }
    ctx.restore();
  }

  drawGrid(ctx, w, h, scale, cx, cy, viewM);
  drawRobotMarker(ctx, cx, cy, scale);
  drawScaleBar(ctx, w, h, scale);
  drawLegend(ctx, w, h);
}

function drawGrid(ctx, w, h, scale, cx, cy, sizeM) {
  ctx.save();
  ctx.strokeStyle = "rgba(120,200,200,0.075)";
  ctx.lineWidth = 1;
  // 每 1 m 一条，太密时每 5 m
  let step = 1;
  if (scale * step < 18) step = 5;
  const half = sizeM / 2;
  ctx.beginPath();
  for (let m = -Math.floor(half); m <= half; m += step) {
    const x = cx + m * scale;
    if (x >= 0 && x <= w) { ctx.moveTo(x, 0); ctx.lineTo(x, h); }
    const y = cy - m * scale;
    if (y >= 0 && y <= h) { ctx.moveTo(0, y); ctx.lineTo(w, y); }
  }
  ctx.stroke();

  // 坐标轴加亮
  ctx.strokeStyle = "rgba(46,230,197,0.22)";
  ctx.beginPath();
  ctx.moveTo(0, cy); ctx.lineTo(w, cy);
  ctx.moveTo(cx, 0); ctx.lineTo(cx, h);
  ctx.stroke();

  // 刻度文字
  ctx.fillStyle = "rgba(99,128,138,0.85)";
  ctx.font = "9px ui-monospace, monospace";
  ctx.textAlign = "center";
  for (let m = -Math.floor(half); m <= half; m += step * 2) {
    if (m === 0) continue;
    const x = cx + m * scale;
    if (x > 14 && x < w - 14) ctx.fillText(m + "", x, cy + 12);
  }
  ctx.textAlign = "right";
  for (let m = -Math.floor(half); m <= half; m += step * 2) {
    if (m === 0) continue;
    const y = cy - m * scale;
    if (y > 12 && y < h - 6) ctx.fillText(m + "", cx - 5, y + 3);
  }
  ctx.restore();
}

function drawRobotMarker(ctx, cx, cy, scale) {
  const p = state.pose || { x: 0, y: 0, yaw: 0 };
  const px = cx + p.x * scale;
  const py = cy - p.y * scale;

  ctx.save();
  ctx.translate(px, py);
  ctx.rotate(-p.yaw);

  // 视野楔形
  const rr = 3.2 * scale;
  const grad = ctx.createRadialGradient(0, 0, 2, 0, 0, rr);
  grad.addColorStop(0, "rgba(46,230,197,0.22)");
  grad.addColorStop(1, "rgba(46,230,197,0)");
  ctx.fillStyle = grad;
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.arc(0, 0, rr, -Math.PI * 0.38, Math.PI * 0.38);
  ctx.closePath();
  ctx.fill();

  // 三角形朝向
  ctx.fillStyle = "#2ee6c5";
  ctx.beginPath();
  ctx.moveTo(7, 0);
  ctx.lineTo(-4.5, -4.5);
  ctx.lineTo(-4.5, 4.5);
  ctx.closePath();
  ctx.fill();

  ctx.strokeStyle = "rgba(46,230,197,0.5)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(0, 0, 9, 0, Math.PI * 2);
  ctx.stroke();
  ctx.restore();
}

function drawScaleBar(ctx, w, h, scale) {
  // 找一个"整"长度：1/2/5/10 米中渲染宽度最接近 90px 的
  const cands = [0.5, 1, 2, 5, 10, 20];
  let best = 1, bd = 1e9;
  for (const c of cands) {
    const d = Math.abs(c * scale - 90);
    if (d < bd) { bd = d; best = c; }
  }
  const px = best * scale;
  const x0 = 16, y0 = h - 20;

  ctx.save();
  ctx.strokeStyle = "rgba(157,180,187,0.65)";
  ctx.fillStyle = "rgba(157,180,187,0.9)";
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  ctx.moveTo(x0, y0 - 4); ctx.lineTo(x0, y0); ctx.lineTo(x0 + px, y0);
  ctx.lineTo(x0 + px, y0 - 4);
  ctx.stroke();
  ctx.font = "9.5px ui-monospace, monospace";
  ctx.textAlign = "left";
  ctx.fillText(best + " m", x0, y0 - 7);
  ctx.restore();
}

function drawLegend(ctx, w, h) {
  const items = state.bwMode
    ? [["#0c0e12", "黑=障碍"], ["#ffffff", "白=可通行"], ["#c8ccd2", "灰=未知"], ["#dc2626", "红=停障"]]
    : [["#4af8d4", "障碍"], ["rgba(46,230,197,0.28)", "空闲"], ["#3c4a52", "未知"]];
  ctx.save();
  ctx.fillStyle = state.bwMode ? "rgba(255,255,255,0.88)" : "rgba(8,13,17,0.75)";
  ctx.fillRect(w - 102, 6, 94, items.length * 16 + 8);
  ctx.font = "10.5px -apple-system, 'Microsoft YaHei', sans-serif";
  ctx.textAlign = "left";
  let y = 20;
  for (const [c, t] of items) {
    ctx.fillStyle = c;
    ctx.fillRect(w - 94, y - 8, 9, 9);
    ctx.strokeStyle = "#475569";
    ctx.strokeRect(w - 94, y - 8, 9, 9);
    ctx.fillStyle = state.bwMode ? "#0f172a" : "rgba(157,180,187,0.9)";
    ctx.fillText(t, w - 80, y);
    y += 16;
  }
  ctx.restore();
}

function drawCenterNote(ctx, w, h, txt) {
  ctx.fillStyle = "rgba(99,128,138,0.9)";
  ctx.font = "11px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.fillText(txt, w / 2, h / 2);
}

/* ---------------- 避障环 ---------------- */
function drawRadarView() {
  const ctx = C2.ctx;
  const { w, h } = fitCanvas2D();

  ctx.fillStyle = "#080d11";
  ctx.fillRect(0, 0, w, h);

  const obs = state.lastObstacle;
  const n = state.sectors;
  const baseR = state.obstRange;
  // 自适应量程：固定 6 m 时障碍都挤在圆心一小坨看不清，
  // 所以按实际数据缩到"能看清"的半径，但不超过用户选的量程。
  let maxR = baseR;
  if (obs && obs.sectors) {
    const vals = obs.sectors.filter((v) => v != null);
    if (vals.length) {
      const mx = Math.max(...vals);
      if (mx < baseR * 0.45) {
        // 取不小于最大实测的整档
        const steps = [0.5, 1, 1.5, 2, 3, 4, 6, 8, 10];
        maxR = steps.find((s) => s >= mx * 1.35) || baseR;
        maxR = Math.min(maxR, baseR);
      }
    }
  }
  const cx = w / 2, cy = h / 2;
  const R = Math.min(w, h) * 0.42;
  const secAng = (Math.PI * 2) / n;

  // --- 极坐标底环 ---
  ctx.save();
  ctx.strokeStyle = "rgba(120,200,200,0.10)";
  ctx.lineWidth = 1;
  for (let k = 1; k <= 4; k++) {
    ctx.beginPath();
    ctx.arc(cx, cy, R * k / 4, 0, Math.PI * 2);
    ctx.stroke();
  }
  // 距离刻度
  ctx.fillStyle = "rgba(99,128,138,0.75)";
  ctx.font = "9px ui-monospace, monospace";
  ctx.textAlign = "left";
  for (let k = 1; k <= 4; k++) {
    ctx.fillText((maxR * k / 4).toFixed(maxR <= 3 ? 2 : 1) + "m", cx + 4, cy - R * k / 4 + 10);
  }
  // 辐条
  ctx.beginPath();
  for (let i = 0; i < n; i++) {
    const a = -secAng / 2 - i * secAng;   // 扇区 i 中心角
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(a) * R, cy + Math.sin(a) * R);
  }
  ctx.stroke();
  ctx.strokeStyle = "rgba(120,200,200,0.18)";
  ctx.beginPath();
  ctx.arc(cx, cy, R, 0, Math.PI * 2);
  ctx.stroke();
  ctx.restore();

  if (!obs || !obs.sectors) {
    drawCenterNote(ctx, w, h, "等待避障数据…");
    drawRobotMarkerRadar(ctx, cx, cy, R);
    return;
  }

  const th = (obs.params && obs.params.thresholds) || { near: .6, mid: 1.2, far: 2.5 };
  const blindList = obs.blind_sectors || [];

  // --- 盲区先铺底：整扇暗红斜纹，一眼看出"这里没数据" ---
  for (let i = 0; i < n; i++) {
    const d = obs.sectors ? obs.sectors[i] : null;
    const isBlind = blindList.includes(i) || d == null;
    if (!isBlind) continue;
    const b0 = -secAng / 2 - i * secAng - secAng / 2;
    const b1 = b0 + secAng;
    ctx.save();
    ctx.fillStyle = "rgba(255,93,108,0.09)";
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.arc(cx, cy, R, -b1, -b0);
    ctx.closePath();
    ctx.fill();
    ctx.clip();
    ctx.strokeStyle = "rgba(255,93,108,0.18)";
    ctx.lineWidth = 1;
    for (let k = -R; k < R * 2; k += 7) {
      ctx.beginPath();
      ctx.moveTo(cx - R + k, cy - R);
      ctx.lineTo(cx - R + k + R * 2, cy + R);
      ctx.stroke();
    }
    ctx.restore();
  }

  // --- 扇区扇形 ---
  for (let i = 0; i < n; i++) {
    const d = obs.sectors[i];
    const a0 = -secAng / 2 - i * secAng - secAng / 2;
    const a1 = a0 + secAng;
    // 注意：画布 y 向下，用 -sin 保持逆时针语义
    const rIn = 0;

    ctx.save();
    if (d == null) {
      // 无回波：极淡的灰
      ctx.fillStyle = "rgba(255,255,255,0.018)";
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, R, -a1, -a0);
      ctx.closePath();
      ctx.fill();
    } else {
      const rr = Math.min(d / maxR, 1) * R;
      let col, glow;
      if (d <= th.near) { col = "rgba(255,93,108,"; glow = "rgba(255,93,108,0.55)"; }
      else if (d <= th.mid) { col = "rgba(255,194,71,"; glow = "rgba(255,194,71,0.42)"; }
      else if (d <= th.far) { col = "rgba(90,180,255,"; glow = "rgba(90,180,255,0.3)"; }
      else { col = "rgba(46,230,197,"; glow = "rgba(46,230,197,0.3)"; }

      // 扇区实体（从圆心到命中距离，半透明绿底表示可通行）
      ctx.fillStyle = "rgba(46,230,197,0.05)";
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, R, -a1, -a0);
      ctx.closePath();
      ctx.fill();

      // 命中面
      ctx.fillStyle = col + "0.20)";
      ctx.beginPath();
      ctx.arc(cx, cy, rr, -a1, -a0);
      ctx.arc(cx, cy, rIn, -a0, -a1, true);
      ctx.closePath();
      ctx.fill();

      // 命中弧线（亮）
      ctx.strokeStyle = col + "0.95)";
      ctx.lineWidth = 2.4;
      ctx.shadowColor = glow;
      ctx.shadowBlur = 10;
      ctx.beginPath();
      ctx.arc(cx, cy, rr, -a1, -a0);
      ctx.stroke();
      ctx.shadowBlur = 0;
    }
    ctx.restore();
  }

  // --- 距离数字：统一放外圈固定半径，避免近距离时挤在圆心重叠 ---
  ctx.save();
  ctx.font = "600 9.5px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  for (let i = 0; i < n; i++) {
    const d = obs.sectors[i];
    const midA = -(i * secAng);            // 扇区 i 中心角
    const lr = R * 0.855;
    const tx = cx + Math.cos(midA) * lr;
    const ty = cy + Math.sin(midA) * lr;
    if (d == null) {
      ctx.fillStyle = "rgba(99,128,138,0.55)";
      ctx.fillText("—", tx, ty);
    } else {
      let cc;
      if (d <= th.near) cc = "#ff5d6c";
      else if (d <= th.mid) cc = "#ffc247";
      else if (d <= th.far) cc = "#5ab4ff";
      else cc = "#2ee6c5";
      ctx.fillStyle = cc;
      ctx.fillText(d.toFixed(d < 10 ? 2 : 1), tx, ty);
    }
  }
  ctx.restore();

  // --- 最近障碍高亮 ---
  if (obs.nearest != null && obs.nearest_angle_deg != null) {
    const a = -obs.nearest_angle_deg * Math.PI / 180;
    const rr = Math.min(obs.nearest / maxR, 1) * R;
    const px = cx + Math.cos(a) * rr;
    const py = cy + Math.sin(a) * rr;
    ctx.save();
    ctx.strokeStyle = "rgba(255,255,255,0.85)";
    ctx.lineWidth = 1.5;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(px, py);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#fff";
    ctx.beginPath();
    ctx.arc(px, py, 3.4, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }

  drawRobotMarkerRadar(ctx, cx, cy, R);

  // 方向标
  ctx.save();
  ctx.fillStyle = "rgba(99,128,138,0.9)";
  ctx.font = "9.5px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.fillText("前", cx, cy - R - 9);
  ctx.fillText("后", cx, cy + R + 16);
  ctx.fillText("左", cx - R - 12, cy + 3);
  ctx.fillText("右", cx + R + 12, cy + 3);
  ctx.restore();
}

function drawRobotMarkerRadar(ctx, cx, cy, R) {
  ctx.save();
  ctx.fillStyle = "#2ee6c5";
  ctx.beginPath();
  ctx.moveTo(cx + 11, cy);
  ctx.lineTo(cx - 6, cy - 6);
  ctx.lineTo(cx - 6, cy + 6);
  ctx.closePath();
  ctx.fill();
  ctx.strokeStyle = "rgba(46,230,197,0.45)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(cx, cy, 13, 0, Math.PI * 2);
  ctx.stroke();
  ctx.restore();
}

function draw2D() {
  if (state.view === "map") drawMapView();
  else if (state.view === "radar") drawRadarView();
}

/* ================================================================
   数据拉取
   ================================================================ */
async function pollCloud() {
  if (state.view !== "cloud" || !state.deviceOnline) return;
  try {
    const mode = state.accumMode ? "accum" : "live";
    const rng = state.rangeLimit ? `&range=${state.rangeLimit}` : "";
    const voxel = state.accumMode ? 0.05 : 0.02;
    const r = await fetch(
      `${API}/api/cloud.bin?mode=${mode}&max=35000&voxel=${voxel}${rng}`,
      { cache: "no-store" }
    );
    if (!r.ok) return;
    const buf = new Float32Array(await r.arrayBuffer());
    const n = parseInt(r.headers.get("X-Points") || "0", 10);
    const total = parseInt(r.headers.get("X-Total") || "0", 10);
    uploadCloud(buf, n);
    state.points = n;
    state.total = total;
    hideVeil();
  } catch (e) { /* 静默，下一轮再试 */ }
}

let veilGone = false;
function hideVeil() {
  if (veilGone) return;
  veilGone = true;
  const v = $("veil");
  v.classList.add("fade");
  setTimeout(() => v.classList.add("hidden"), 380);
}

async function pollMap() {
  if (state.view !== "map") return;
  try {
    const r = await fetch(`${API}/api/map.bin`, { cache: "no-store" });
    if (!r.ok) return;
    const img = new Uint8Array(await r.arrayBuffer());
    const n = parseInt(r.headers.get("X-N") || "0", 10);
    const res = parseFloat(r.headers.get("X-Res") || "0.05");
    const origin = parseFloat(r.headers.get("X-Origin") || "-12");

    state.mapMeta = { res, origin, n, img };
    draw2D();
  } catch (e) { /* ignore */ }
}

async function pollStatus() {
  try {
    const st = await getJSON("/api/v1/status");
    state.deviceOnline = !!st.running;
    state.pose = st.pose;

    // 顶栏
    const chip = $("chip-dev");
    chip.classList.toggle("on", !!st.online);
    chip.classList.toggle("err", !st.online && st.frames > 0);
    $("dev-state").textContent = st.online ? "在线" : (st.running ? "等待数据" : "未连接");

    $("stat-ptr").textContent = fmt(st.pt_rate);
    $("stat-fps").textContent = st.frame_sec ? (1 / st.frame_sec).toFixed(0) : "–";
    $("stat-lat").textContent = st.frame_age_ms == null ? "–" : st.frame_age_ms;
    $("stat-temp").textContent = st.core_temp_c == null ? "–" : st.core_temp_c.toFixed(0);

    // 设备表
    $("k-model").textContent = st.model || "MID-360";
    $("k-sn").textContent = st.sn || "–";
    $("k-fw").textContent = st.firmware || "–";
    $("k-mac").textContent = st.mac || "–";
    $("k-ip").textContent = st.ip || "–";
    $("k-ws").textContent = st.work_state_name || "–";
    $("k-temp").textContent = st.core_temp_c == null ? "–" : st.core_temp_c.toFixed(2) + " ℃";
    $("k-ptr").textContent = fmt(st.pt_rate) + " /s";
    $("k-fp").textContent = fmt(st.frame_points);
    $("k-up").textContent = (st.uptime_s || 0).toFixed(0) + " s";
    $("badge-mode").textContent = st.work_state_name || "–";
    $("badge-mode").className = "badge " + (st.work_state === 1 ? "ok" : "warn");

    // 测绘指标
    // 注意：acc.points 是内存里当前保留的点数，超过上限做体素降采样会周期性回落，
    // 所以"累积点"显示单调递增的 integrated（喂进来过多少点），
    // 鼠标悬停再看内存实际保留数，避免用户误以为丢数据。
    const acc = st.accum || {}, gr = st.grid || {};
    const integrated = acc.integrated != null ? acc.integrated : (acc.points || 0);
    $("m-accum").textContent = fmt(integrated);
    $("m-accum").title = `已融合 ${acc.frames || 0} 帧\n`
      + `当前内存保留 ${fmt(acc.points || 0)} 点\n`
      + `体素降采样 ${acc.downsamples || 0} 次`;
    $("m-frames").textContent = fmt(acc.frames || 0);
    $("m-occ").textContent = fmt(gr.occupied || 0);
    $("m-ext").textContent = acc.extent
      ? `${acc.extent[0].toFixed(1)}×${acc.extent[1].toFixed(1)}` : "–";
    $("badge-map").textContent = st.mapping ? "累积中" : "已暂停";
    $("badge-map").className = "badge " + (st.mapping ? "ok" : "");

    // 自动存档
    const asv = st.autosave || {};
    const autoChk = $("opt-autosave");
    if (autoChk && document.activeElement !== autoChk) autoChk.checked = !!asv.enabled;
    const asInfo = $("autosave-info");
    if (asInfo) {
      if (!asv.enabled) {
        asInfo.textContent = "自动存档 已关闭（停止/清空前仍会成对保存）";
      } else {
        const lf = (asv.last_files && asv.last_files.length)
          ? asv.last_files[0] : "尚未存档";
        const ts = asv.last_ts
          ? new Date(asv.last_ts * 1000).toTimeString().slice(0, 8) : "–";
        asInfo.textContent = `每 ${Math.round(asv.interval_s || 60)}s 自动存 · `
          + `保留 ${asv.keep || 20} 对 · 最近 ${lf} (${ts})`;
      }
    }

    // 位姿
    $("badge-pose").textContent = st.pose.source;
    $("badge-pose").className = "badge " + (st.pose.source === "external" ? "ok" : "");

    // 状态栏
    $("sb-frame").textContent = `帧 ${st.frame_seq || 0}`;
    $("sb-points").textContent = `点数 ${fmt(st.frame_points || 0)}`;
    $("sb-accum").textContent = `累积 ${fmt(integrated)}`;
    $("sb-grid").textContent = `栅格 ${fmt(gr.occupied || 0)}/${fmt(gr.free || 0)}`;
    $("sb-err").textContent = st.last_error || "";
    $("foot-schema").textContent = "schema " + (st.schema || 1);
    $("badge-danger").textContent = st.mapping ? "活动" : "暂停";

    // 按钮可用性
    $("btn-start").disabled = !!st.running;
    $("btn-stop").disabled = !st.running;
  } catch (e) { /* ignore */ }
}

async function pollObstacle() {
  try {
    const obs = await getJSON("/api/v1/obstacles");
    state.lastObstacle = obs;
    state.sectors = (obs.params && obs.params.sectors) || state.sectors;
    renderSectors(obs);
    if (state.view === "radar") draw2D();
  } catch (e) { /* ignore */ }
}

const DANGER_TXT = { clear: "通畅", far: "远处有物", mid: "注意", near: "危险", unknown: "无数据 / 盲区" };

function renderSectors(obs) {
  const box = $("sector-list");
  const n = (obs.params && obs.params.sectors) || 12;
  const th = (obs.params && obs.params.thresholds) || { near: .6, mid: 1.2, far: 2.5 };
  const maxR = (obs.params && obs.params.max_range) || 6;

  if (box.children.length !== n) {
    box.innerHTML = "";
    for (let i = 0; i < n; i++) {
      const row = document.createElement("div");
      row.className = "sector-row";
      row.innerHTML = `<span class="sidx">${i}</span>
        <span class="sbar"><i></i></span>
        <span class="sval">–</span>`;
      box.appendChild(row);
    }
  }

  for (let i = 0; i < n; i++) {
    const row = box.children[i];
    const d = obs.sectors ? obs.sectors[i] : null;
    const pts = (obs.sector_points && obs.sector_points[i]) || 0;
    const blind = (obs.blind_sectors || []).includes(i);
    const bar = row.querySelector("i");
    const val = row.querySelector(".sval");
    let cls = "sector-row";
    if (d == null || pts === 0) {
      bar.style.width = "0%";
      bar.style.background = "rgba(120,140,150,0.35)";
      val.textContent = "盲";
      cls += " blind";
      row.title = "该扇区无回波 —— 不能当作通畅";
    } else if (blind) {
      // 点数不足：距离数值不可信，标出来但降权显示
      bar.style.width = Math.min(100, (d / maxR) * 100) + "%";
      bar.style.background = "rgba(255,194,71,0.5)";
      val.textContent = d.toFixed(2) + "?";
      cls += " blind";
      row.title = `仅 ${pts} 个点，距离不可信`;
    } else {
      bar.style.width = Math.min(100, (d / maxR) * 100) + "%";
      val.textContent = d.toFixed(2);
      row.title = `${pts} 个点`;
      if (d <= th.near) { cls += " near"; bar.style.background = "#ff5d6c"; }
      else if (d <= th.mid) { cls += " mid"; bar.style.background = "#ffc247"; }
      else if (d <= th.far) { bar.style.background = "#5ab4ff"; }
      else { bar.style.background = "#2ee6c5"; }
    }
    row.className = cls;
  }

  // 大字
  const lv = obs.danger_level || "unknown";
  const big = document.querySelector(".danger-big");
  big.className = "danger-big " + (lv === "unknown" ? "" : lv);
  $("obs-nearest").textContent = obs.nearest == null ? "–" : obs.nearest.toFixed(2);
  $("obs-angle").textContent = obs.nearest_angle_deg == null
    ? "" : `${obs.nearest_angle_deg > 0 ? "左" : "右"} ${Math.abs(obs.nearest_angle_deg).toFixed(0)}°`;

  const bd = $("badge-danger");
  bd.textContent = DANGER_TXT[lv] || lv;
  bd.className = "badge " + (
    lv === "near" ? "dang" : lv === "mid" ? "warn" :
    lv === "clear" ? "ok" : ""
  );
}

/* ================================================================
   交互绑定
   ================================================================ */
function bindUI() {
  // 视图切换
  document.querySelectorAll(".tab").forEach((t) => {
    t.addEventListener("click", () => {
      const v = t.dataset.view;
      if (v === state.view) return;
      document.querySelectorAll(".tab").forEach((x) => x.classList.remove("active"));
      t.classList.add("active");
      state.view = v;

      $("view3d").classList.toggle("hidden", v !== "cloud");
      $("view2d").classList.toggle("hidden", v === "cloud");
      $("hint3d").style.display = v === "cloud" ? "" : "none";

      $("opts-cloud").classList.toggle("hidden", v !== "cloud");
      $("opts-map").classList.toggle("hidden", v !== "map");
      $("opts-radar").classList.toggle("hidden", v !== "radar");

      if (v === "cloud") { resize3D(); }
      else { draw2D(); }
    });
  });

  // 点云选项
  $("opt-accum").addEventListener("change", (e) => { state.accumMode = e.target.checked; });
  $("opt-color").addEventListener("change", (e) => { state.colorByHeight = e.target.checked; });
  $("opt-range").addEventListener("change", (e) => { state.rangeLimit = +e.target.value; });
  $("opt-free").addEventListener("change", (e) => { state.showFree = e.target.checked; draw2D(); });
  const bwEl = $("opt-bw");
  if (bwEl) bwEl.addEventListener("change", (e) => { state.bwMode = e.target.checked; draw2D(); });
  const boxEl = $("opt-boxes");
  if (boxEl) boxEl.addEventListener("change", (e) => { state.showBoxes = e.target.checked; draw2D(); });
  $("opt-sectors").addEventListener("change", async (e) => {
    await postJSON("/api/v1/config", { sectors: +e.target.value });
    state.sectors = +e.target.value;
    draw2D();
  });
  $("opt-obstrange").addEventListener("change", async (e) => {
    await postJSON("/api/v1/config", { obst_max_range: +e.target.value });
    state.obstRange = +e.target.value;
    draw2D();
  });
  $("opt-grid").addEventListener("change", async (e) => {
    const cm = +e.target.value;
    await postJSON("/api/v1/config", { grid_res: cm / 100 });
    toast(`栅格已改为 ${cm} cm，旧地图已清空`, "ok");
  });

  // 设备
  $("btn-start").addEventListener("click", async (e) => {
    e.target.disabled = true;
    toast("正在连接雷达…");
    const r = await postJSON("/api/device", { action: "start" });
    toast(r.message || (r.ok ? "已启动" : "启动失败"), r.ok ? "ok" : "err");
    e.target.disabled = false;
  });

  $("btn-stop").addEventListener("click", async (e) => {
    e.target.disabled = true;
    const r = await postJSON("/api/device", { action: "stop" });
    toast(r.message || "已停止", r.ok ? "ok" : "err");
    e.target.disabled = false;
  });

  // 位姿
  $("btn-pose").addEventListener("click", async () => {
    const r = await postJSON("/api/v1/pose", {
      x: parseFloat($("pose-x").value) || 0,
      y: parseFloat($("pose-y").value) || 0,
      yaw: (parseFloat($("pose-yaw").value) || 0) * Math.PI / 180,
    });
    toast(`位姿已注入 (${r.pose.x.toFixed(2)}, ${r.pose.y.toFixed(2)})`, "ok");
    if (state.view === "map") draw2D();
  });

  $("btn-pose-reset").addEventListener("click", async () => {
    await postJSON("/api/v1/pose/reset", {});
    $("pose-x").value = 0; $("pose-y").value = 0; $("pose-yaw").value = 0;
    toast("位姿已清零", "ok");
  });

  // 自动存档开关
  const autoEl = $("opt-autosave");
  if (autoEl) autoEl.addEventListener("change", async (e) => {
    await postJSON("/api/v1/config", { auto_save: e.target.checked });
    toast(e.target.checked ? "已开启自动存档" : "已关闭自动存档", "ok");
  });

  // 地图成对导出（PGM + YAML 同一时间戳）
  const btnMap = $("btn-export-map");
  if (btnMap) btnMap.addEventListener("click", async () => {
    btnMap.disabled = true;
    try {
      const r = await getJSON("/api/export.map");
      if (!r.ok) { toast(r.error || "导出失败", "err"); return; }
      for (const name of [r.pgm, r.yaml]) {
        const fr = await fetch(`${API}/api/file?name=${encodeURIComponent(name)}`);
        if (!fr.ok) continue;
        const blob = await fr.blob();
        const a = document.createElement("a");
        a.href = URL.createObjectURL(blob);
        a.download = name;
        a.click();
        setTimeout(() => URL.revokeObjectURL(a.href), 4000);
      }
      toast(`已导出 ${r.pgm} + ${r.yaml}`, "ok");
    } catch (err) {
      toast("导出异常: " + err.message, "err");
    } finally {
      btnMap.disabled = false;
    }
  });

  // 导出
  document.querySelectorAll("[data-dl]").forEach((b) => {
    b.addEventListener("click", async () => {
      const url = b.dataset.dl;
      b.disabled = true;
      try {
        const r = await fetch(API + url);
        if (!r.ok) {
          const j = await r.json().catch(() => ({}));
          toast(j.error || "导出失败", "err");
          return;
        }
        const blob = await r.blob();
        const cd = r.headers.get("Content-Disposition") || "";
        const name = url.split("/").pop().replace("export", "map");
        const a = document.createElement("a");
        a.href = URL.createObjectURL(blob);
        a.download = name;
        a.click();
        setTimeout(() => URL.revokeObjectURL(a.href), 4000);
        toast(`已导出 ${(blob.size / 1024).toFixed(0)} KB`, "ok");
      } catch (err) {
        toast("导出异常: " + err.message, "err");
      } finally {
        b.disabled = false;
      }
    });
  });

  // 清空
  $("btn-reset").addEventListener("click", async () => {
    const r = await postJSON("/api/reset", {});
    toast(r.message || "已清空", "ok");
    state.mapMeta = null;
    if (state.view === "map") draw2D();
  });

  // 时钟
  setInterval(() => {
    const d = new Date();
    $("foot-clock").textContent = d.toTimeString().slice(0, 8);
  }, 1000);
}

async function pollDetections() {
  try {
    const det = await getJSON("/api/v1/detections");
    state.lastDetections = det;
    const bd = $("badge-detect");
    const vd = $("detect-verdict");
    const dl = $("detect-list");
    if (bd) {
      bd.textContent = det.robot_can_see ? `可见 · ${det.detected_count}目标` : "不可见";
      bd.className = "badge " + (det.stop_count > 0 ? "dang" : (det.robot_can_see ? "ok" : "warn"));
    }
    if (vd) vd.textContent = det.verdict || "—";
    if (dl) {
      const objs = det.objects || [];
      if (!objs.length) {
        dl.innerHTML = '<div style="color:#8b9bb0">当前量程内未检测到障碍聚类</div>';
      } else {
        dl.innerHTML = objs.slice(0, 10).map((o) => {
          const col = o.threat === "STOP" ? "#ff5d6c" : (o.threat === "CAUTION" ? "#ffc247" : "#5ab4ff");
          return `<div style="display:flex;justify-content:space-between;border-bottom:1px solid #1d2935;padding:3px 0">
            <span style="color:${col};font-weight:600">#${o.id} ${o.category_cn} (${o.dir})</span>
            <span>${o.dist_m.toFixed(2)}m · 宽${o.width_m}m · ${Math.round(o.confidence * 100)}%</span>
          </div>`;
        }).join("");
      }
    }
    if (state.view === "map") draw2D();
  } catch (e) {}
}

/* ================================================================
   启动
   ================================================================ */
async function boot() {
  bindUI();
  init3D();
  init2D();

  // 拉一次导出目录
  try {
    const f = await getJSON("/api/files");
    $("out-dir").textContent = "导出目录 " + f.dir;
  } catch (e) {}

  // 主循环：状态 1 Hz，避障与目标识别 5 Hz，黑白地图 4 Hz（实时秒级响应！）
  pollStatus();
  setInterval(pollStatus, 1000);

  pollObstacle();
  setInterval(pollObstacle, 200);

  pollDetections();
  setInterval(pollDetections, 200);

  pollCloud();
  setInterval(pollCloud, 90);

  pollMap();
  setInterval(pollMap, 250);

  draw2D();
  setTimeout(resize3D, 60);
}

window.addEventListener("load", boot);
window.addEventListener("resize", () => {
  if (state.view !== "cloud") draw2D();
});
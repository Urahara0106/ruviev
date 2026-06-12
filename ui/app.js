/* RuView — WiFi DensePose visualization
 * Zero-dependency Canvas 3D: green CSI dot-field floor, glowing pose
 * skeletons (17 COCO keypoints), multistatic sensing domes, through-wall
 * target rendering. Simulated CSI by default; pass ?ws=ws://host:port to
 * feed real keypoints: {"persons":[{"id":1,"keypoints":[[x,y,z]*17]}]}.
 */
"use strict";

const canvas = document.getElementById("scene");
const ctx = canvas.getContext("2d");
let W = 0, H = 0, DPR = 1;

function resize() {
  DPR = Math.min(window.devicePixelRatio || 1, 2);
  W = canvas.width = Math.floor(innerWidth * DPR);
  H = canvas.height = Math.floor(innerHeight * DPR);
  canvas.style.width = innerWidth + "px";
  canvas.style.height = innerHeight + "px";
}
addEventListener("resize", resize);
resize();

/* ---------- camera ---------- */
const cam = { yaw: -0.55, pitch: 0.42, dist: 11.5, tx: 0, ty: 0.7, tz: 0 };

function project(px, py, pz) {
  let x = px - cam.tx, y = py - cam.ty, z = pz - cam.tz;
  const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
  const rx = cy * x - sy * z, rz1 = sy * x + cy * z;
  const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
  const ry = cp * y - sp * rz1, rz = sp * y + cp * rz1 + cam.dist;
  if (rz < 0.2) return null;
  const f = H * 1.05 / rz;
  return { x: W / 2 + rx * f, y: H / 2 - ry * f, s: f, z: rz };
}

let dragging = false, lx = 0, ly = 0;
canvas.addEventListener("pointerdown", e => { dragging = true; lx = e.clientX; ly = e.clientY; });
addEventListener("pointerup", () => dragging = false);
addEventListener("pointermove", e => {
  if (!dragging) return;
  cam.yaw += (e.clientX - lx) * 0.005;
  cam.pitch = Math.min(1.35, Math.max(0.08, cam.pitch + (e.clientY - ly) * 0.004));
  lx = e.clientX; ly = e.clientY;
});
canvas.addEventListener("wheel", e => {
  e.preventDefault();
  cam.dist = Math.min(26, Math.max(4.5, cam.dist * (1 + Math.sign(e.deltaY) * 0.08)));
}, { passive: false });

/* ---------- glow sprites ---------- */
function glowSprite(r, g, b) {
  const c = document.createElement("canvas");
  c.width = c.height = 64;
  const g2 = c.getContext("2d");
  const grad = g2.createRadialGradient(32, 32, 0, 32, 32, 32);
  grad.addColorStop(0, `rgba(255,255,255,1)`);
  grad.addColorStop(0.25, `rgba(${r},${g},${b},0.9)`);
  grad.addColorStop(1, `rgba(${r},${g},${b},0)`);
  g2.fillStyle = grad;
  g2.fillRect(0, 0, 64, 64);
  return c;
}
const SPR_GREEN = glowSprite(40, 224, 120);
const SPR_CYAN = glowSprite(80, 190, 255);
const SPR_WHITE = glowSprite(220, 235, 230);
const SPR_AMBER = glowSprite(255, 175, 60);
const SPR_RED = glowSprite(255, 75, 55);

function sprite(spr, p, size, alpha) {
  if (!p || alpha <= 0.01) return;
  const s = size * p.s;
  ctx.globalAlpha = Math.min(1, alpha);
  ctx.drawImage(spr, p.x - s / 2, p.y - s / 2, s, s);
}

function line3(a, b, color, width, alpha) {
  const pa = project(a[0], a[1], a[2]), pb = project(b[0], b[1], b[2]);
  if (!pa || !pb) return;
  const w = Math.max(0.6, width * (pa.s + pb.s) / 2);
  ctx.strokeStyle = color;
  ctx.lineCap = "round";
  ctx.globalAlpha = alpha * 0.28;            // halo pass
  ctx.lineWidth = w * 3.2;
  ctx.beginPath(); ctx.moveTo(pa.x, pa.y); ctx.lineTo(pb.x, pb.y); ctx.stroke();
  ctx.globalAlpha = alpha;                   // core pass
  ctx.lineWidth = w;
  ctx.beginPath(); ctx.moveTo(pa.x, pa.y); ctx.lineTo(pb.x, pb.y); ctx.stroke();
}

function poly3(pts, color, width, alpha, close) {
  ctx.strokeStyle = color;
  ctx.globalAlpha = alpha;
  ctx.lineWidth = width;
  ctx.beginPath();
  let started = false;
  for (const pt of pts) {
    const p = project(pt[0], pt[1], pt[2]);
    if (!p) { started = false; continue; }
    started ? ctx.lineTo(p.x, p.y) : (ctx.moveTo(p.x, p.y), started = true);
  }
  if (close) ctx.closePath();
  ctx.stroke();
}

/* ---------- scene config ---------- */
const NODES = [           // ESP32 sensing nodes on the floor
  { x: -5.5, z: -2.5 }, { x: -1.0, z: 3.2 }, { x: 4.8, z: -3.0 },
];
const WALL = { x: 2.6, z0: -5, z1: 5, h: 2.3 };   // through-wall demo plane
let wallOn = true, paused = false, simTime = 0;
let viewMode = "sense";   // "sense" | "breath" | "tomo"

/* floor dot grid */
const FLOOR = [];
for (let ix = -23; ix <= 23; ix++)
  for (let iz = -14; iz <= 14; iz++)
    FLOOR.push({ x: ix * 0.35, z: iz * 0.35 });

/* ---------- procedural skeletons (COCO-17) ---------- */
const BONES = [
  [0, 1], [0, 2], [1, 3], [2, 4],
  [5, 6], [5, 7], [7, 9], [6, 8], [8, 10],
  [5, 11], [6, 12], [11, 12],
  [11, 13], [13, 15], [12, 14], [14, 16],
];

function ik2(hipY, footFwd, footY, l1, l2) {
  // 2-bone IK in the sagittal plane: returns [kneeFwd, kneeY]
  const dy = footY - hipY, dz = footFwd;
  let d = Math.hypot(dy, dz);
  d = Math.min(d, l1 + l2 - 1e-3);
  const a = (l1 * l1 - l2 * l2 + d * d) / (2 * d);
  const h = Math.sqrt(Math.max(0, l1 * l1 - a * a));
  const ux = dz / d, uy = dy / d;          // hip→foot unit
  return [a * ux - h * uy, hipY + a * uy + h * ux];  // knee bends forward
}

function walkPose(t, mode) {
  // local frame: x lateral, z forward, y up — 17 keypoints
  const k = [];
  const w = mode === "walk" ? 6.2 : 0;
  const ph = t * w;
  const breathe = 0.012 * Math.sin(t * 2 * Math.PI * 0.23);
  const pelvisY = (mode === "walk" ? 0.93 + 0.025 * Math.sin(2 * ph) : 0.96) + breathe;
  const sway = mode === "walk" ? 0.03 * Math.sin(ph) : 0;
  const neckY = pelvisY + 0.52, headY = neckY + 0.18;

  k[0] = [sway, headY, 0.05];                       // nose
  k[1] = [sway - 0.035, headY + 0.03, 0.04];        // eyes
  k[2] = [sway + 0.035, headY + 0.03, 0.04];
  k[3] = [sway - 0.075, headY, -0.02];              // ears
  k[4] = [sway + 0.075, headY, -0.02];
  k[5] = [sway - 0.20, neckY, 0];                   // shoulders
  k[6] = [sway + 0.20, neckY, 0];
  k[11] = [sway - 0.11, pelvisY, 0];                // hips
  k[12] = [sway + 0.11, pelvisY, 0];

  for (const side of [0, 1]) {                      // arms (counter-swing)
    const s = side ? 1 : -1, p = ph + (side ? 0 : Math.PI);
    const swing = mode === "walk" ? 0.32 * Math.sin(p) : 0.02;
    k[7 + side] = [sway + s * 0.25, neckY - 0.28, swing * 0.55];
    k[9 + side] = [sway + s * 0.24, neckY - 0.52, swing];
  }
  for (const side of [0, 1]) {                      // legs via IK
    const s = side ? 1 : -1, p = ph + (side ? Math.PI : 0);
    const fwd = mode === "walk" ? 0.34 * Math.sin(p) : 0.02 * s;
    const lift = mode === "walk" ? Math.max(0, 0.13 * Math.sin(p + Math.PI / 2)) : 0;
    const hip = k[11 + side];
    const [kf, ky] = ik2(hip[1], fwd, lift, 0.45, 0.45);
    k[13 + side] = [hip[0], ky, kf];
    k[15 + side] = [hip[0], lift, fwd];
  }
  return k;
}

function makePerson(id, opts) {
  const cloud = [];
  for (let i = 0; i < 130; i++)
    cloud.push({
      bone: BONES[(Math.random() * BONES.length) | 0],
      t: Math.random(), ox: (Math.random() - 0.5) * 0.16,
      oy: (Math.random() - 0.5) * 0.16, oz: (Math.random() - 0.5) * 0.16,
      tw: Math.random() * Math.PI * 2,
    });
  return Object.assign(
    { id, cloud, kp: null, live: false, bpm: 12.5 + Math.random() * 4.5 }, opts);
}

let persons = [
  makePerson(1, { mode: "walk", cx: -3.2, cz: 0.4, r: 1.9, speed: 0.55, ph0: 0 }),
  makePerson(2, { mode: "stand", cx: -0.6, cz: -1.6, r: 0, speed: 0, ph0: 2 }),
  makePerson(3, { mode: "walk", cx: 5.3, cz: 1.2, r: 1.2, speed: -0.45, ph0: 3 }), // behind wall
];

function personWorldPose(p, t) {
  if (p.kp) return { kp: p.kp, x: p.kp[11][0], z: p.kp[11][2] };   // live feed
  const a = p.ph0 + t * p.speed;
  const x = p.cx + Math.cos(a) * p.r, z = p.cz + Math.sin(a) * p.r;
  const heading = p.mode === "walk" ? a + Math.PI / 2 * Math.sign(p.speed || 1) : 0.4;
  const local = walkPose(t + p.ph0, p.mode);
  const ch = Math.cos(heading), sh = Math.sin(heading);
  const kp = local.map(([lx, ly, lz]) =>
    [x + lx * ch + lz * sh, ly, z - lx * sh + lz * ch]);
  return { kp, x, z };
}

/* ---------- live WebSocket feed (optional) ---------- */
const wsUrl = new URLSearchParams(location.search).get("ws");
if (wsUrl) {
  try {
    const ws = new WebSocket(wsUrl);
    ws.onmessage = ev => {
      const msg = JSON.parse(ev.data);
      if (!msg.persons) return;
      persons = msg.persons.map(pp => {
        const ex = persons.find(q => q.id === pp.id) || makePerson(pp.id, {});
        ex.kp = pp.keypoints; ex.live = true;
        return ex;
      });
    };
  } catch (e) { console.warn("ws:", e); }
}

/* ---------- drawing ---------- */
function drawFloor(t, poses) {
  for (const d of FLOOR) {
    let amp = 0.30;
    for (const n of NODES) {
      const r = Math.hypot(d.x - n.x, d.z - n.z);
      amp += Math.max(0, 0.45 * Math.sin(r * 2.6 - t * 3.4)) * Math.exp(-r * 0.20);
    }
    for (const ps of poses) {        // body perturbation hot-spots
      const r = Math.hypot(d.x - ps.x, d.z - ps.z);
      amp += 0.8 * Math.exp(-r * r * 2.2);
    }
    const p = project(d.x, 0, d.z);
    if (!p) continue;
    if (viewMode === "breath") {
      // breathing heatmap: warm bloom pulsing at each person's breath rate
      let h = 0;
      for (let i = 0; i < poses.length; i++) {
        const ps = poses[i], pr = persons[i];
        const ph = 0.5 + 0.5 * Math.sin(t * pr.bpm / 60 * 2 * Math.PI);
        const r2 = (d.x - ps.x) ** 2 + (d.z - ps.z) ** 2;
        h += (0.35 + 0.65 * ph) * Math.exp(-r2 / 0.9);
      }
      sprite(SPR_GREEN, p, 0.09, Math.min(0.5, amp * 0.45));
      if (h > 0.04) sprite(SPR_AMBER, p, 0.11 + 0.05 * h, Math.min(1, h));
      if (h > 0.55) sprite(SPR_RED, p, 0.13, Math.min(1, (h - 0.55) * 1.8));
    } else {
      sprite(SPR_GREEN, p, 0.10 * Math.min(1.6, 0.55 + amp), Math.min(0.95, amp));
    }
  }
}

/* ---------- RF tomography (voxel attenuation grid + link mesh) ---------- */
const ANCHORS = [];
for (let i = 0; i <= 5; i++) ANCHORS.push([-8 + i * 3.2, -5], [-8 + i * 3.2, 5]);
ANCHORS.push([-8, 0], [8, 0]);

function heatColor(v, a) {
  const s = [[15, 45, 90], [25, 170, 125], [235, 210, 60], [255, 70, 40]];
  const f = Math.min(0.999, Math.max(0, v)) * (s.length - 1);
  const i = f | 0, u = f - i;
  const c = s[i].map((x, k) => Math.round(x + (s[i + 1][k] - x) * u));
  return `rgba(${c[0]},${c[1]},${c[2]},${a})`;
}

function distSeg(ax, az, bx, bz, px, pz) {
  const dx = bx - ax, dz = bz - az;
  const u = Math.max(0, Math.min(1, ((px - ax) * dx + (pz - az) * dz) / (dx * dx + dz * dz)));
  return Math.hypot(px - (ax + u * dx), pz - (az + u * dz));
}

function drawTomography(t, poses) {
  ctx.globalCompositeOperation = "source-over";
  const st = 0.5;
  for (let x = -8; x < 8; x += st) {
    for (let z = -5; z < 5; z += st) {
      const cx = x + st / 2, cz = z + st / 2;
      let v = 0.05 + 0.025 * Math.sin(cx * 1.4 + cz * 0.9 + t * 0.8);
      for (const ps of poses)
        v += Math.exp(-((cx - ps.x) ** 2 + (cz - ps.z) ** 2) / 0.55);
      v = Math.min(1, v);
      const q = [project(x, 0, z), project(x + st, 0, z),
                 project(x + st, 0, z + st), project(x, 0, z + st)];
      if (!q.every(Boolean)) continue;
      ctx.globalAlpha = 1;
      ctx.fillStyle = heatColor(v, 0.12 + 0.72 * v);
      ctx.beginPath();
      q.forEach((c, i) => i ? ctx.lineTo(c.x, c.y) : ctx.moveTo(c.x, c.y));
      ctx.closePath(); ctx.fill();
      ctx.strokeStyle = "rgba(60,120,160,0.10)";
      ctx.lineWidth = 1; ctx.stroke();
    }
  }
  ctx.globalCompositeOperation = "lighter";
  for (const n of NODES) {                  // node→anchor RF link mesh
    for (const [ax, az] of ANCHORS) {
      let block = 0;
      for (const ps of poses)
        block += Math.exp(-(distSeg(n.x, n.z, ax, az, ps.x, ps.z) ** 2) / 0.18);
      block = Math.min(1, block);
      poly3([[n.x, 0.9, n.z], [ax, 0.9, az]],
        block > 0.3 ? "#ff6a45" : "#3fa9e8",
        1, block > 0.3 ? 0.10 + 0.30 * block : 0.06);
    }
  }
}

function drawDome(cx, cz, R, t) {
  const seg = 36;
  for (const lat of [0.18, 0.45, 0.72]) {           // latitude rings
    const y = R * Math.sin(lat * Math.PI / 2), r = R * Math.cos(lat * Math.PI / 2);
    const ring = [];
    for (let i = 0; i <= seg; i++) {
      const a = i / seg * Math.PI * 2;
      ring.push([cx + r * Math.cos(a), y, cz + r * Math.sin(a)]);
    }
    poly3(ring, "#3fa9e8", 1, 0.20);
  }
  for (let m = 0; m < 10; m++) {                    // meridians
    const a = m / 10 * Math.PI * 2, arc = [];
    for (let i = 0; i <= 14; i++) {
      const e = i / 14 * Math.PI / 2;
      arc.push([cx + R * Math.cos(e) * Math.cos(a), R * Math.sin(e), cz + R * Math.cos(e) * Math.sin(a)]);
    }
    poly3(arc, "#3fa9e8", 1, 0.13);
  }
  const pulse = (t * 0.55) % 1;                     // expanding scan ring
  const ring = [];
  for (let i = 0; i <= seg; i++) {
    const a = i / seg * Math.PI * 2;
    ring.push([cx + R * pulse * Math.cos(a), 0.012, cz + R * pulse * Math.sin(a)]);
  }
  poly3(ring, "#6fd6ff", 1.6, 0.5 * (1 - pulse));
}

function drawWall() {
  if (!wallOn) return;
  const { x, z0, z1, h } = WALL;
  ctx.globalAlpha = 1;
  const corners = [[x, 0, z0], [x, 0, z1], [x, h, z1], [x, h, z0]]
    .map(c => project(...c));
  if (corners.every(Boolean)) {
    ctx.fillStyle = "rgba(90,120,150,0.16)";
    ctx.beginPath();
    corners.forEach((c, i) => i ? ctx.lineTo(c.x, c.y) : ctx.moveTo(c.x, c.y));
    ctx.closePath(); ctx.fill();
  }
  for (let i = 0; i <= 10; i++)                      // grid lines
    poly3([[x, i / 10 * h, z0], [x, i / 10 * h, z1]], "#5a7896", 1, 0.16);
  for (let i = 0; i <= 14; i++)
    poly3([[x, 0, z0 + (z1 - z0) * i / 14], [x, h, z0 + (z1 - z0) * i / 14]], "#5a7896", 1, 0.12);
  const top = project(x, h + 0.18, (z0 + z1) / 2);
  if (top) {
    ctx.globalAlpha = 0.7; ctx.fillStyle = "#8fb4c4";
    ctx.font = `${Math.max(9, 0.10 * top.s)}px monospace`;
    ctx.textAlign = "center";
    ctx.fillText("CONCRETE WALL — RF PENETRATION", top.x, top.y);
  }
}

function drawPerson(p, pose, t) {
  const throughWall = wallOn && pose.x > WALL.x;
  const spr = throughWall ? SPR_CYAN : SPR_GREEN;
  const col = throughWall ? "#5fc8ff" : "#2ee87f";
  for (const [a, b] of BONES) line3(pose.kp[a], pose.kp[b], col, 0.022, 0.85);
  for (let i = 0; i < 17; i++) {
    const j = pose.kp[i];
    sprite(spr, project(j[0], j[1], j[2]), i === 0 ? 0.16 : 0.10, 0.9);
  }
  for (const c of p.cloud) {                         // CSI scatter cloud
    const A = pose.kp[c.bone[0]], B = pose.kp[c.bone[1]];
    const tw = 0.5 + 0.5 * Math.sin(t * 7 + c.tw);
    const jx = A[0] + (B[0] - A[0]) * c.t + c.ox * tw;
    const jy = A[1] + (B[1] - A[1]) * c.t + c.oy * tw;
    const jz = A[2] + (B[2] - A[2]) * c.t + c.oz * tw;
    sprite(spr, project(jx, jy, jz), 0.045, 0.18 + 0.4 * tw);
  }
  if (viewMode === "breath") {              // pulsing chest ring at breath rate
    const c5 = pose.kp[5], c6 = pose.kp[6];
    const chest = [(c5[0] + c6[0]) / 2, (c5[1] + c6[1]) / 2 - 0.12, (c5[2] + c6[2]) / 2];
    const ph = Math.sin(t * p.bpm / 60 * 2 * Math.PI);
    const R = 0.30 + 0.06 * ph;
    const ring = [];
    for (let i = 0; i <= 28; i++) {
      const a = i / 28 * Math.PI * 2;
      ring.push([chest[0] + R * Math.cos(a), chest[1], chest[2] + R * Math.sin(a)]);
    }
    poly3(ring, "#ffb347", 1.6, 0.35 + 0.30 * ph);
    sprite(SPR_AMBER, project(...chest), 0.22 + 0.08 * ph, 0.55);
  }
  const head = project(pose.kp[0][0], pose.kp[0][1] + 0.32, pose.kp[0][2]);
  if (head) {
    ctx.globalAlpha = 0.85;
    ctx.fillStyle = viewMode === "breath" ? "#ffb347"
      : throughWall ? "#6fd6ff" : "#27e07c";
    ctx.font = `${Math.max(9, 0.085 * head.s)}px monospace`;
    ctx.textAlign = "center";
    const tag = viewMode === "breath"
      ? `${(p.bpm + 0.3 * Math.sin(t * 0.1 + p.id)).toFixed(1)} bpm`
      : p.live ? "LIVE" : throughWall ? "THROUGH-WALL" : p.mode.toUpperCase();
    ctx.fillText(`ID ${p.id} · ${tag}`, head.x, head.y);
  }
}

function drawNodes(t) {
  NODES.forEach((n, i) => {
    const p = project(n.x, 0.07, n.z);
    if (!p) return;
    const s = 0.13 * p.s;
    ctx.globalAlpha = 0.9; ctx.fillStyle = "#1b2b33";
    ctx.strokeStyle = "#6fd6ff"; ctx.lineWidth = 1;
    ctx.fillRect(p.x - s / 2, p.y - s / 2, s, s * 0.62);
    ctx.strokeRect(p.x - s / 2, p.y - s / 2, s, s * 0.62);
    sprite(SPR_WHITE, p, 0.07, 0.6 + 0.4 * Math.sin(t * 4 + i * 2));
    ctx.globalAlpha = 0.65; ctx.fillStyle = "#8fb4c4";
    ctx.font = `${Math.max(8, 0.07 * p.s)}px monospace`;
    ctx.textAlign = "center";
    ctx.fillText(`ESP32-${i + 1}`, p.x, p.y - s * 0.55);
  });
}

/* ---------- HUD ---------- */
const $ = id => document.getElementById(id);
const csiCtx = $("csi").getContext("2d");

function updateHud(t, poses) {
  $("m-presence").textContent = persons.length ? "DETECTED" : "CLEAR";
  $("m-persons").textContent = String(persons.length);
  $("m-breath").textContent = (13.6 + 1.4 * Math.sin(t * 0.11)).toFixed(1) + " bpm";
  $("m-heart").textContent = (71 + 4 * Math.sin(t * 0.23) + Math.random() * 1.5).toFixed(0) + " bpm";
  $("m-rssi").textContent = (-42 + 2.5 * Math.sin(t * 0.7) + Math.random()).toFixed(1) + " dBm";
  $("m-conf").textContent = (0.94 + 0.04 * Math.sin(t * 0.4)).toFixed(2);

  const tdiv = $("targets");
  tdiv.innerHTML = "";
  poses.forEach((ps, i) => {
    const p = persons[i];
    const d = Math.hypot(ps.x - NODES[0].x, ps.z - NODES[0].z).toFixed(1);
    const tw = wallOn && ps.x > WALL.x;
    const el = document.createElement("div");
    el.className = "tgt" + (tw ? " wall" : "");
    el.innerHTML = `<span>ID ${p.id} ${tw ? "· WALL" : ""}</span><span>${d} m</span>`;
    tdiv.appendChild(el);
  });

  csiCtx.clearRect(0, 0, 220, 48);                  // 56-subcarrier bars
  for (let i = 0; i < 56; i++) {
    const a = Math.abs(Math.sin(i * 0.23 + t * 1.7)) * 0.65 +
      Math.abs(Math.sin(i * 0.71 - t * 2.3)) * 0.25 + Math.random() * 0.1;
    csiCtx.fillStyle = `rgba(39,224,124,${0.35 + a * 0.6})`;
    csiCtx.fillRect(i * 3.9 + 1, 46 - a * 42, 2.6, a * 42 + 2);
  }
}

/* ---------- controls ---------- */
$("btn-pause").onclick = () => {
  paused = !paused;
  $("btn-pause").textContent = paused ? "RESUME" : "PAUSE";
  $("badge-live").textContent = paused ? "● PAUSED" : "● LIVE";
  $("badge-live").classList.toggle("paused", paused);
};
$("btn-wall").onclick = () => {
  wallOn = !wallOn;
  $("btn-wall").textContent = wallOn ? "WALL: ON" : "WALL: OFF";
};
const setMode = m => {
  viewMode = viewMode === m ? "sense" : m;
  $("btn-breath").classList.toggle("on", viewMode === "breath");
  $("btn-tomo").classList.toggle("on", viewMode === "tomo");
};
$("btn-breath").onclick = () => setMode("breath");
$("btn-tomo").onclick = () => setMode("tomo");
$("btn-person").onclick = () => {
  const id = Math.max(...persons.map(p => p.id)) + 1;
  persons.push(makePerson(id, {
    mode: "walk",
    cx: -4 + Math.random() * 8, cz: -2 + Math.random() * 4,
    r: 1 + Math.random() * 1.5,
    speed: (Math.random() > 0.5 ? 1 : -1) * (0.4 + Math.random() * 0.4),
    ph0: Math.random() * 6,
  }));
};

/* ---------- main loop ---------- */
let last = performance.now(), frames = 0, fpsT = 0;

function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  if (!paused) simTime += dt;
  const t = simTime;

  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.globalCompositeOperation = "source-over";
  const bg = ctx.createLinearGradient(0, 0, 0, H);
  bg.addColorStop(0, "#060a12");
  bg.addColorStop(1, "#030608");
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, W, H);

  const poses = persons.map(p => personWorldPose(p, t));

  ctx.globalCompositeOperation = "lighter";
  if (viewMode === "tomo") {
    drawTomography(t, poses);
  } else {
    drawFloor(t, poses);
    drawDome(NODES[1].x, NODES[1].z, 2.4, t);
    drawDome(NODES[2].x, NODES[2].z, 4.2, t * 0.8);
  }
  drawNodes(t);
  ctx.globalCompositeOperation = "source-over";
  drawWall();
  ctx.globalCompositeOperation = "lighter";

  poses
    .map((ps, i) => ({ ps, i, z: project(ps.x, 1, ps.z)?.z ?? 0 }))
    .sort((a, b) => b.z - a.z)
    .forEach(({ ps, i }) => drawPerson(persons[i], ps, t));

  ctx.globalAlpha = 1;
  ctx.globalCompositeOperation = "source-over";

  frames++; fpsT += dt;
  if (fpsT > 0.5) {
    $("fps").textContent = Math.round(frames / fpsT) + " fps";
    frames = 0; fpsT = 0;
    updateHud(t, poses);
  }
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

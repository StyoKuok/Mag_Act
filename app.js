"use strict";
const $ = (id) => document.getElementById(id);
function configCopy(modes = ["M", "M", "H"]) {
  return {
    ...structuredClone(DEFAULTS),
    description:
      "Nominal thin windings. H = matching, M = opposing, off = removed.",
    modes,
    robot: { ...referenceRobot },
    resistance_ohm: [null, null, null],
  };
}
function pose() {
  const p = Lab.initial();
  if (cfg.modes.join("") !== "HHM") p.yaw = Math.PI / 6;
  p.z = p.vz = 0;
  if (cfg.xyz) {
    const c = Math.cos(p.yaw),
      s = Math.sin(p.yaw);
    p.R = [
      [c, s, 0],
      [-s, c, 0],
      [0, 0, 1],
    ];
    p.omega = [0, 0, 0];
  }
  return p;
}
let cfg = configCopy(),
  sim = Lab.create(cfg, true),
  state = pose(),
  time = 0,
  auto = true,
  running = true,
  I = sim.script(0),
  history = [],
  trail = [],
  cache = [],
  dirty = true;
const colors = ["#b75225", "#2a65bd", "#8654b2"],
  mint = "#007f75",
  gold = "#b77900",
  orange = "#ca4c16",
  lime = "#437614";
const gl = $("rig").getContext("2d"),
  ctx = $("dish").getContext("2d"),
  dc = $("dial").getContext("2d");
const plate = new Image(),
  bot = new Image();
plate.src = "dish.webp";
bot.src = "gripper.png";
const rad = 2 * Math.PI;
const unit = 960 / 59;
const clamp = (x, l, h) => Math.max(l, Math.min(x, h));
let angle = -0.82,
  tilt = 0.48,
  open = 0,
  goal = 0;
function label(c, text, x, y, size, color, align = "center") {
  c.fillStyle = color;
  c.font = "bold " + size + "px Garamond, Georgia, serif";
  c.textAlign = align;
  c.textBaseline = "middle";
  c.fillText(text, x, y);
}
function path(c, points, col, w, fill = false) {
  c.beginPath();
  points.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y)));
  c.strokeStyle = col;
  c.lineWidth = w;
  if (fill) {
    c.fillStyle = col;
    c.fill();
  } else c.stroke();
}
function dot(c, x, y, r, col, stroke = 0) {
  c.beginPath();
  c.arc(x, y, r, 0, rad);
  if (stroke) {
    c.strokeStyle = col;
    c.lineWidth = stroke;
    c.stroke();
  } else {
    c.fillStyle = col;
    c.fill();
  }
}
function arrow(c, x, y, dx, dy, color, w = 4) {
  let n = Math.hypot(dx, dy);
  if (n < 1) return;
  let r = Math.min(n * 0.4, 3.4 * w + 2),
    a = x + dx,
    b = y + dy,
    u = (dx * r) / n,
    v = (dy * r) / n;
  path(
    c,
    [
      [x, y],
      [a - u * 0.86, b - v * 0.86],
    ],
    color,
    Math.min(w, n * 0.22),
  );
  path(
    c,
    [
      [a, b],
      [a - u + v * 0.46, b - v - u * 0.46],
      [a - u - v * 0.46, b - v + u * 0.46],
    ],
    color,
    0,
    true,
  );
}
let dish3D = true,
  dishAz = -0.75,
  dishEl = 0.73;
function dishMode(flag) {
  dish3D = flag;
  $("tilted").classList.toggle("on", flag);
  $("flat").classList.toggle("on", !flag);
  $("fieldLabel").textContent = flag ? "↗ Field B" : "↗ Field Bxy";
  $("hint").textContent = cfg.xyz
    ? flag
      ? "Drag to orbit. Select a field vector to probe."
      : "XY projection · switch to 3D to inspect depth."
    : flag
      ? "Drag to rotate. Click a vector to probe. Switch to XY to move the robot."
      : "Drag to reposition the robot. Double-click to recenter.";
}
$("tilted").onclick = () => dishMode(true);
$("flat").onclick = () => dishMode(false);
$("rigField").onclick = () => {
  $("rigField").classList.toggle("on");
  dirty = true;
};
function drawBath(a) {
  const camera = camera3D(dishAz, dishEl, 17, 480, 480);
  modelMesh.render(ctx, camera, true);
  const project = camera.project;
  if (trail.length > 1)
    path(
      ctx,
      trail.map(([x, y, z]) =>
        project([(x - 480) / unit, (480 - y) / unit, z]),
      ),
      mint,
      4,
    );
  if ($("bathField").checked) spatial.overlay(ctx, project, 53, true);
  const origin = project([state.x * 1000, state.y * 1000, state.z * 1000]);
  const size =
    118 /
    Math.max(
      0.5,
      Math.hypot(...a.F) * 1e6,
      Math.hypot(state.vx, state.vy, state.vz) * 1e3,
    );
  for (const [vx, vy, vz, color, s] of [
    [a.F[0] * 1e6, a.F[1] * 1e6, (a.F[2] ?? 0) * 1e6, orange, 1],
    [state.vx * 1e3, state.vy * 1e3, state.vz * 1e3, lime, -1],
  ]) {
    const [x, y] = project([
      (vx * size) / 17,
      (vy * size) / 17,
      (vz * size) / 17,
    ]);
    arrow(ctx, origin[0], origin[1] + s * 8, x - 480, y - 480, "white", 9);
    arrow(ctx, origin[0], origin[1] + s * 8, x - 480, y - 480, color, 6);
  }
  const mark = state.R
    ? project(
        state.R[0].map(
          (v, k) =>
            v * cfg.robot.length * 0.47 + [state.x, state.y, state.z][k] * 1000,
        ),
      )
    : project([
        state.x * 1000 + cfg.robot.length * 0.47 * Math.cos(state.yaw),
        state.y * 1000 + cfg.robot.length * 0.47 * Math.sin(state.yaw),
        0,
      ]);
  dot(ctx, ...mark.slice(0, 2), 7, "#283e51");
  dot(ctx, ...mark.slice(0, 2), 5, "#ffcc50");
}
function geometry() {
  spatial.rebuild();
  cache = [];
  for (let x = -20; x <= 20; x += 4)
    for (let y = -20; y <= 20; y += 4)
      if (Math.hypot(x, y) < 21.8)
        cache.push([x, y, sim.map(x / 1000, y / 1000)]);
  dirty = true;
}
function dish(a) {
  ctx.clearRect(0, 0, 960, 960);
  if (dish3D) return drawBath(a);
  ctx.save();
  ctx.beginPath();
  ctx.arc(480, 480, 453, 0, rad);
  ctx.clip();
  if (plate.naturalWidth) ctx.drawImage(plate, 0, 0, 960, 960);
  const x = 480 + state.x * 1000 * unit,
    y = 480 - state.y * 1000 * unit;
  let fields = cache.map(([x, y, A]) => sim.field(A, spatial.currents()));
  let mag = Math.max(0.00001, ...fields.map((B) => Math.hypot(B[0], B[1])));
  if ($("bathField").checked)
    cache.forEach(([u, v], idx) => {
      const [bx, by] = fields[idx],
        px = 480 + unit * u,
        py = 480 - unit * v;
      const dx = (bx * 58) / mag,
        dy = (-by * 58) / mag;
      if (Math.hypot(px - x, py - y) > 73)
        arrow(ctx, px - dx / 2, py - dy / 2, dx, dy, "#125766", 3.5);
    });
  if (trail.length > 1) {
    path(ctx, trail, "#164656", 7);
    path(ctx, trail, mint, 3);
  }
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-state.yaw);
  ctx.scale(sim.scale[0], sim.scale[1]);
  ctx.shadowColor = "#10243377";
  ctx.shadowBlur = 12;
  ctx.shadowOffsetY = 7;
  if (bot.naturalWidth)
    ctx.drawImage(bot, -4 * unit, -4 * unit, 8 * unit, 8 * unit);
  ctx.restore();
  let px = Math.sin(state.yaw) * 14,
    py = Math.cos(state.yaw) * 14;
  const forceScale =
    125 /
    Math.max(
      0.5,
      Math.hypot(...a.F) * 1e6,
      Math.hypot(state.vx, state.vy) * 1e3,
    );
  for (const [sign, u, v, c] of [
    [1, a.F[0] * 1e6, a.F[1] * 1e6, orange],
    [-1, state.vx * 1e3, state.vy * 1e3, lime],
  ]) {
    arrow(
      ctx,
      x + sign * px,
      y + sign * py,
      u * forceScale,
      -v * forceScale,
      "#203843",
      9,
    );
    arrow(
      ctx,
      x + sign * px,
      y + sign * py,
      u * forceScale,
      -v * forceScale,
      c,
      6,
    );
  }
  dot(
    ctx,
    x + 46 * sim.scale[0] * Math.cos(state.yaw),
    y - 46 * sim.scale[0] * Math.sin(state.yaw),
    7,
    "#142736",
  );
  dot(
    ctx,
    x + 46 * sim.scale[0] * Math.cos(state.yaw),
    y - 46 * sim.scale[0] * Math.sin(state.yaw),
    5,
    "#ffd367",
  );
  ctx.restore();
  if (!$("bathField").checked) return;
  arrow(ctx, 24, 886, 58, 0, mint, 3);
  label(ctx, (mag * 1000).toFixed(2) + " mT", 24, 923, 27, "#334e5b", "left");
}
function face(x, y, r) {
  for (let radius of [r, r * 0.5]) dot(dc, x, y, radius, "#c4cfd5", 2);
  path(
    dc,
    [
      [x - r, y],
      [x + r, y],
    ],
    "#a9bac4",
    2,
  );
  path(
    dc,
    [
      [x, y - r],
      [x, y + r],
    ],
    "#a9bac4",
    2,
  );
  for (let i = 0; i < 36; i++) {
    const u = Math.cos((i * rad) / 36),
      v = Math.sin((i * rad) / 36);
    path(
      dc,
      [
        [x + u * r, y + v * r],
        [x + u * (r - 7), y + v * (r - 7)],
      ],
      "#87949f",
      2,
    );
  }
}
function meters(a) {
  dc.clearRect(0, 0, 700, 735);
  face(350, 207, 166);
  const parts = axes.map((k) => sim.part(a.A, drive.command(), k));
  let u = 0,
    v = 0,
    s = 0.000005;
  for (const [x, y] of parts) {
    u += x;
    v += y;
    s = Math.max(s, Math.hypot(u, v));
  }
  let x = 350,
    y = 207;
  parts.forEach(([p, q], i) => {
    let dx = (p * 159) / s,
      dy = (-q * 159) / s;
    arrow(dc, x, y, dx, dy, colors[i], 6);
    x += dx;
    y += dy;
  });
  arrow(dc, 350, 207, x - 350, y - 207, mint, 7);
  const magnitude = Math.hypot(...a.m) || 1;
  arrow(
    dc,
    350,
    207,
    (95 * a.m[0]) / magnitude,
    (-95 * a.m[1]) / magnitude,
    gold,
    5,
  );
  label(
    dc,
    "Bxy   " + (Math.hypot(a.B[0], a.B[1]) * 1000).toFixed(3) + " mT",
    350,
    409,
    39,
    mint,
  );
  let f = Math.hypot(a.F[0], a.F[1]) * 1e6,
    vv = Math.hypot(state.vx, state.vy) * 1e3,
    r = 108 / Math.max(0.5, f, vv);
  face(168, 555, 115);
  face(532, 555, 115);
  arrow(dc, 168, 555, r * a.F[0] * 1e6, -r * a.F[1] * 1e6, orange, 7);
  arrow(dc, 532, 555, r * state.vx * 1e3, -r * state.vy * 1e3, lime, 7);
  label(dc, "F   " + f.toFixed(2) + " µN", 168, 708, 34, orange);
  label(dc, "v   " + vv.toFixed(2) + " mm/s", 532, 708, 34, lime);
  const pair = (v, s) =>
    "(" +
    v
      .slice(0, 2)
      .map((x) => (x * s).toFixed(3))
      .join(", ") +
    ")";
  $("localB").textContent = pair(a.B, 1e3) + " mT";
  $("localT").textContent = (a.tau * 1e9).toFixed(2) + " nN m";
  $("localG").textContent =
    "[" +
    [a.dx[0], a.dy[0], a.dx[1], a.dy[1]]
      .map((x) => (x * 1e3).toFixed(2))
      .join("  ")
      .replace(/^(\S+  \S+)  /, "$1 / ") +
    "] mT/m";
  $("localF").textContent = pair(a.F, 1e6) + " µN";
  $("localD").textContent =
    pair([state.vx, state.vy], -sim.linear * 1e6) + " µN";
  $("localA").textContent = pair(a.net, 1e3 / sim.mass) + " mm/s²";
  let stats = [
    [
      "Body yaw",
      (Math.atan2(Math.sin(state.yaw), Math.cos(state.yaw)) * 360) / rad,
      "°",
    ],
    ["Magnetic torque", a.tau * 1e9, "nN m"],
    ["Gradient Gxx", a.dx[0] * 1e3, "mT/m"],
    ["Net force", Math.hypot(...a.net) * 1e6, "µN"],
  ];
  $("values").innerHTML = stats
    .map(
      ([key, n, u]) =>
        "<div>" + key + "<b>" + n.toFixed(3) + " " + u + "</b></div>",
    )
    .join("");
}
// Project annular winding surfaces with per-facet depth order and real radii.
let showCoils = true;
function zoomTo(v) {
  $("zoom").value = clamp(v, 0.4, 6);
  $("fitView").textContent = (+$("zoom").value).toFixed(2) + "×";
  dirty = true;
}
$("zoom").oninput = (e) => zoomTo(+e.target.value);
$("less").onclick = () => zoomTo(+$("zoom").value / 1.25);
$("more").onclick = () => zoomTo(+$("zoom").value * 1.25);
$("fitView").onclick = () => zoomTo(1);
$("rig").addEventListener(
  "wheel",
  (e) => {
    if (e.ctrlKey) return;
    e.preventDefault();
    zoomTo(+$("zoom").value * Math.exp(-Math.sign(e.deltaY) * 0.14));
  },
  { passive: false },
);
$("hideCoils").onclick = () => {
  showCoils = !showCoils;
  $("hideCoils").textContent = showCoils ? "Hide coils" : "Show coils";
  $("hideCoils").setAttribute("aria-pressed", !showCoils);
  $("explode").disabled = !showCoils;
  if (!showCoils) $("rigField").classList.add("on");
  dirty = true;
};
function rig() {
  const applied = drive.winding();
  const co = Math.cos(angle),
    si = Math.sin(angle),
    ct = Math.cos(tilt),
    st = Math.sin(tilt);
  const span = Math.max(
    55,
    ...cfg.radius_mm.map((r, i) =>
      cfg.modes[i] === "off"
        ? 0
        : Math.hypot(r + 14, cfg.half_spacing_mm[i] + 24 + open * 300),
    ),
  );
  const zoom =
    +$("zoom").value *
    (showCoils
      ? (240 + open * 90) / span
      : 183 /
        Math.max(
          30,
          ...cfg.radius_mm.filter((_, i) => cfg.modes[i] !== "off"),
        ));
  function proj([x, y, z]) {
    let d = x * co + y * si;
    return [
      400 + (-si * x + co * y) * zoom,
      245 + (st * d - ct * z) * zoom,
      ct * d + st * z,
    ];
  }
  gl.clearRect(0, 0, 800, 490);
  let polygons = [];
  for (let k = 0; k < 3; k++)
    for (const sign of [-1, 1]) {
      if (!showCoils || cfg.modes[k] === "off") continue;
      let center = sign * (cfg.half_spacing_mm[k] + open * [310, 310, 200][k]);
      let r = cfg.radius_mm[k],
        w = cfg.pack_width_mm[k],
        dep = cfg.pack_depth_mm[k];
      const point = (a, r, z) => {
        let p = [];
        p[k] = center + z;
        p[(k + 1) % 3] = r * Math.cos(a);
        p[(k + 2) % 3] = r * Math.sin(a);
        return proj(p);
      };
      let end = point(0, 0, 0);
      gl.setLineDash([6, 7]);
      path(gl, [[400, 245], end], colors[k], 1.7);
      gl.setLineDash([]);
      for (let j = 0; j < 64; j++) {
        const a = (j * rad) / 64,
          b = ((j + 1) * rad) / 64;
        const shade = 0.72 + 0.26 * Math.cos(a + angle + k);
        let copper = [
          194 + Math.min(58, Math.abs(applied[k * 2 + Number(sign < 0)]) * 47),
          82,
          38,
        ];
        for (const [h1, h2, r1, r2, metal] of [
          [-w / 2, w / 2, r + dep / 2, r + dep / 2, true],
          [-w / 2, w / 2, r - dep / 2, r - dep / 2, true],
          ...[-1, 1].map((s) => [
            (s * w) / 2,
            (s * w) / 2,
            r - dep / 2,
            r + dep / 2 + 2,
            false,
          ]),
        ]) {
          const points = [
            point(a, r1, h1),
            point(b, r1, h1),
            point(b, r2, h2),
            point(a, r2, h2),
          ];
          const color =
            "rgb(" +
            (metal ? copper : [228, 223, 206])
              .map((v) => Math.round(v * shade))
              .join(",") +
            ")";
          polygons.push([points.reduce((s, p) => s + p[2], 0), points, color]);
        }
      }
    }
  polygons.sort((a, b) => a[0] - b[0]);
  for (const [, pts, c] of polygons) {
    path(gl, pts, c, 1, true);
    path(gl, [...pts, pts[0]], c, 1.1);
  }
  for (let k = 0; k < 3; k++) {
    const p = [0, 0, 0];
    p[k] = 41 / zoom;
    const q = proj(p),
      u = q[0] - 400,
      v = q[1] - 245;
    arrow(gl, 62, 416, u, v, colors[k], 3);
    label(gl, "XYZ"[k], 62 + u * 1.34, 416 + v * 1.34, 22, colors[k]);
  }
  if ($("rigField").classList.contains("on"))
    spatial.overlay(
      gl,
      proj,
      showCoils ? 30 : 48 * Math.sqrt(+$("zoom").value),
      false,
    );
  dirty = false;
}
function setAuto(v) {
  auto = v;
  $("auto").classList.toggle("on", v);
}
function play(v) {
  running = v;
  $("play").textContent = v ? "Pause" : "Resume";
}
function reset() {
  state = pose();
  debt = 0;
  trail = [];
  history = [];
  time = 0;
  dishMode(dish3D);
}
function setI(values) {
  I = values.map((v, k) => (cfg.modes[k] === "off" ? 0 : clamp(v, -2, 2)));
  dirty = true;
  for (let k = 0; k < 3; k++) {
    $("i" + k).value = I[k].toFixed(3);
    $("s" + k).value = I[k];
  }
}
for (let k = 0; k < 3; k++) {
  const row = document.createElement("div");
  row.className = "control";
  row.style.color = colors[k];
  row.innerHTML =
    "<b>I" +
    "xyz"[k] +
    '</b><input aria-label="Current ' +
    k +
    '" type="range" id="s' +
    k +
    '" min="-2" max="2" step=".001"><input aria-label="Current value ' +
    k +
    '" type="number" id="i' +
    k +
    '" min="-2" max="2" step=".001"> A';
  $("controls").append(row);
  $("s" + k).style.accentColor = colors[k];
  $("s" + k).oninput = (e) => {
    setAuto(false);
    I[k] = +e.target.value;
    $("i" + k).value = I[k].toFixed(3);
    dirty = true;
  };
  $("i" + k).oninput = (e) => {
    setAuto(false);
    if (e.target.value !== "") {
      I[k] = clamp(+e.target.value, -2, 2);
      $("s" + k).value = I[k];
      dirty = true;
    }
  };
  $("i" + k).onchange = () => setI(I);
}
$("auto").onclick = () => {
  reset();
  setAuto(true);
  setI(sim.script(0).map((x) => clamp(x, -2, 2)));
  play(true);
};
$("turn").onclick = () => {
  reset();
  setAuto(false);
  setI(cfg.modes.map((m, k) => (m === "H" ? [0.32, 0.56, 0][k] : 0)));
  play(true);
};
$("push").onclick = () => {
  setAuto(false);
  setI(cfg.modes.map((m, k) => (m === "M" ? [0.65, -0.73, -1.1][k] : I[k])));
  play(true);
};
$("reverse").onclick = () => {
  setAuto(false);
  setI(I.map((v, k) => (cfg.modes[k] === "M" ? -v : v)));
  play(true);
};
$("play").onclick = () => play(!running);
$("reset").onclick = () => {
  reset();
  if (auto) setI(sim.script(0).map((x) => clamp(x, -2, 2)));
};
$("zero").onclick = () => {
  setAuto(false);
  if (cfg.six) drive.manual(Array(6).fill(0));
  else setI([0, 0, 0]);
};
$("explode").onclick = () => {
  goal = 1 - goal;
  $("explode").textContent = goal ? "Assemble" : "Explode";
};
function grab(canvas, callback) {
  let p = null;
  canvas.onpointerdown = (e) => {
    canvas.setPointerCapture(e.pointerId);
    p = e;
    callback(e, 0, 0);
  };
  canvas.onpointermove = (e) => {
    if (p) {
      callback(e, e.clientX - p.clientX, e.clientY - p.clientY);
      p = e;
    }
  };
  canvas.onlostpointercapture = () => (p = null);
}
grab($("rig"), (_, x, y) => {
  angle += x * 0.013;
  tilt = clamp(tilt + y * 0.012, -1.4, 1.4);
  dirty = true;
});
grab($("dish"), (e, dx, dy) => {
  if (dish3D) {
    dishAz += dx * 0.011;
    dishEl = clamp(dishEl + dy * 0.011, -1.57, 1.57);
    return;
  }
  if (cfg.xyz) return;
  const rect = $("dish").getBoundingClientRect();
  const x = ((e.clientX - rect.left) / rect.width - 0.5) * 0.059,
    y = (0.5 - (e.clientY - rect.top) / rect.height) * 0.059;
  if (Math.hypot(x, y) > sim.limit) return;
  setAuto(false);
  Object.assign(state, { x, y, vx: 0, vy: 0 });
  trail = [];
  history = [];
});
$("dish").ondblclick = () => reset();
const fields = [
  ["pack_width_mm", "Axial width (mm)", 1, 60],
  ["pack_depth_mm", "Radial depth (mm)", 1, 40],
  ["resistance_ohm", "Resistance (Ω)", 0, 10000],
  ["moment_Am2", "Dipole moment (A m²)", 1e-6, 5e-4],
  ["mass_kg", "Mass (kg)", 1e-6, 0.001],
  ["drag_Ns_m", "Linear drag (N s/m)", 0.0002, 0.01],
  ["drag_rot_Nms", "Yaw drag (N m s)", 1e-8, 2e-7],
  ["inertia_z_kgm2", "Yaw inertia (kg m²)", 1e-10, 1e-8],
];
function settings(p) {
  $("params").innerHTML = "<div><b></b><b>X</b><b>Y</b><b>Z</b></div>";
  for (const [key, name, min, max] of fields) {
    const many = Array.isArray(p[key]),
      row = document.createElement("div");
    if (!many) row.className = "solo";
    row.innerHTML =
      "<span>" +
      name +
      "</span>" +
      []
        .concat(p[key])
        .map(
          (v, j) =>
            "<input " +
            (key === "resistance_ohm" ? "" : "required") +
            ' id="' +
            key +
            j +
            '" aria-label="' +
            name +
            j +
            '" type="number" step="' +
            (key === "turns" ? 1 : "any") +
            '" min="' +
            min +
            '" max="' +
            max +
            '" value="' +
            (v ?? "") +
            '">',
        )
        .join("");
    $("params").append(row);
  }
  $("validation").textContent =
    "The ±2 A slider range is illustrative. The thin-loop solver omits winding clearance.";
}
$("config").onclick = () => {
  settings(cfg);
  $("setup").showModal();
};
$("cancel").onclick = () => $("setup").close();
$("defaults").onclick = () => settings(configCopy());
$("settings").onsubmit = (e) => {
  e.preventDefault();
  for (const [k] of fields) {
    let get = (j) => ($(k + j).value === "" ? null : +$(k + j).value);
    cfg[k] = Array.isArray(cfg[k]) ? [0, 1, 2].map(get) : get(0);
  }
  configure(cfg, true, I);
  $("setup").close();
};
function download(name, data) {
  let a = document.createElement("a");
  a.download = name;
  a.href = URL.createObjectURL(new Blob([data]));
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
$("save").onclick = () =>
  download(
    "rig.json",
    JSON.stringify(
      { ...cfg, initial_current_A: I, winding_A: drive.winding() },
      null,
      2,
    ),
  );
$("trace").onclick = () =>
  download(
    "motion.csv",
    "time_s,x_mm,y_mm,z_mm,yaw_rad,Xplus_A,Xminus_A,Yplus_A,Yminus_A,Zplus_A,Zminus_A,Bx_T,By_T,Bz_T,Fx_N,Fy_N,Fz_N,vx_m_s,vy_m_s,vz_m_s\n" +
      history.map((r) => r.join(",")).join("\n"),
  );
let then = performance.now(),
  debt = 0,
  prevUpdate = 0;
function frame(now) {
  if (window.navigationLab?.enabled) {
    then = now;
    window.navigationLab.frame(now);
    requestAnimationFrame(frame);
    return;
  }
  if (running && !$("setup").open) {
    debt += Math.min(0.08, (now - then) / 1000);
    while (debt >= 0.005) {
      if (auto) I = sim.script(time).map((x) => clamp(x, -2, 2));
      if (!drive.tick()) break;
      const input = drive.command();
      const local = sim.observe(state, input);
      const stiffness =
        (Math.hypot(...local.m) * Math.hypot(...local.B)) / sim.inertia;
      const n =
        cfg.robot.model === "induced"
          ? 1
          : Math.max(1, Math.ceil((0.005 * Math.sqrt(stiffness)) / 0.5));
      let hit = false;
      for (let j = 0; j < n; j++) {
        const prev = state.R ? { ...state, omega: state.omega.slice() } : null;
        sim.step(state, input, 0.005 / n);
        if (state.R) {
          const h = [cfg.robot.length, cfg.robot.width, cfg.robot.height];
          const vertical = state.R.reduce(
            (s, r, i) => s + (Math.abs(r[2]) * h[i]) / 2,
            0,
          );
          const radial = state.R.reduce(
            (s, r, i) => s + (Math.hypot(r[0], r[1]) * h[i]) / 2,
            0,
          );
          if (
            Math.abs(state.z) * 1000 + vertical > 2 ||
            Math.hypot(state.x, state.y) * 1000 + radial > 23.91
          ) {
            state = prev;
            hit = true;
            break;
          }
        }
      }
      if (hit) {
        drive.stop("Dish boundary reached · recenter to restart");
        play(false);
        $("hint").textContent = "Boundary reached. Recenter and resume.";
        break;
      }
      time += 0.005;
      debt -= 0.005;
      if (Math.hypot(state.x, state.y) > sim.limit) {
        const k = sim.limit / Math.hypot(state.x, state.y);
        state.x *= k;
        state.y *= k;
        state.vx = 0;
        state.vy = 0;
        play(false);
        $("hint").textContent = "Boundary reached. Recenter and resume.";
        break;
      }
      if (auto && time >= 12 - 1e-9) {
        setI(sim.script(12));
        play(false);
        setAuto(false);
        break;
      }
    }
    if (auto) setI(sim.script(time).map((x) => clamp(x, -2, 2)));
  }
  then = now;
  if (now - prevUpdate >= 31) {
    const a = sim.observe(state, drive.command());

    if (
      !$("setup").open &&
      (!history.length || history[history.length - 1][0] !== time)
    ) {
      trail.push([
        480 + state.x * 1000 * unit,
        480 - state.y * 1000 * unit,
        state.z * 1000,
      ]);
      history.push([
        time,
        state.x * 1000,
        state.y * 1000,
        state.z * 1000,
        state.yaw,
        ...drive.winding(),
        ...a.B,
        a.F[0],
        a.F[1],
        a.F[2] ?? 0,
        state.vx,
        state.vy,
        state.vz,
      ]);
      if (trail.length > 1600) trail.shift();
      if (history.length > 20000) history.shift();
    }
    drive.display(a);
    spatial.draw(now);
    bodyView.draw(a);
    $("electrical").textContent = cfg.resistance_ohm
      .map((r, k) =>
        r === null || cfg.modes[k] === "off"
          ? ""
          : cfg.six
            ? "XYZ"[k] +
              " winding loss  " +
              (
                r *
                (drive.winding()[2 * k] ** 2 + drive.winding()[2 * k + 1] ** 2)
              ).toFixed(2) +
              " W"
            : "XYZ"[k] +
              " series pair   " +
              (2 * r * I[k]).toFixed(2) +
              " V  ·  " +
              (2 * r * I[k] ** 2).toFixed(2) +
              " W",
      )
      .filter(Boolean)
      .join("     |     ");
    dish(a);
    meters(a);
    $("clock").textContent = time.toFixed(2) + " s";
    if (Math.abs(goal - open) > 0.001) {
      open += (goal - open) * 0.17;
      dirty = true;
    }
    if (dirty) rig();
    prevUpdate = now;
  }
  requestAnimationFrame(frame);
}
const dimensions = [
  ["diam", "Diameter · mm", "radius_mm", 90, 450, 2],
  ["turns", "Turns", "turns", 1, 500, 1],
  ["gap", "Gap · mm", "half_spacing_mm", 30, 500, 2],
];
const axes = [0, 1, 2];
for (const k of axes) {
  const el = document.createElement("div");
  const axis = "XYZ"[k];
  el.innerHTML =
    '<label><b style="color:' +
    colors[k] +
    '">' +
    axis +
    ' pair</b><select id="mode' +
    k +
    '"><option value="M">Maxwell</option><option value="H">Helmholtz</option><option value="off">Removed</option></select></label>';
  $("pairs").append(el);
  $("mode" + k).onchange = (e) => {
    const reinstall = cfg.modes[k] === "off";
    cfg.modes[k] = e.target.value;
    if (reinstall) I[k] = 0.4;
    configure(cfg, false, I);
  };
  for (const [id, name, key, min, max, factor] of dimensions) {
    const label = document.createElement("label");
    label.textContent = name;
    const input = document.createElement("input");
    Object.assign(input, {
      type: "number",
      id: id + k,
      min,
      max,
      step: key === "turns" ? "1" : "any",
      required: true,
    });
    input.setAttribute("aria-label", axis + " " + name);
    label.append(input);
    el.append(label);
    input.onchange = () => {
      if (!input.reportValidity()) {
        input.value = cfg[key][k] * factor;
        return;
      }
      cfg[key][k] = input.valueAsNumber / factor;
      configure(cfg, false, I);
    };
  }
}
function configure(next, restart, currents) {
  cfg = next;
  bodyView.sync();
  sim = Lab.create(cfg, true);
  geometry();
  if (restart) reset();
  else history = [];
  drive.sync();
  setAuto(!currents && !cfg.six);
  setI(currents ?? sim.script(0));
  if (restart) play(!currents);
  const modes = cfg.modes;
  for (const k of axes) {
    const off = modes[k] === "off";
    $("mode" + k).value = modes[k];
    $("mode" + k)
      .closest("div")
      .classList.toggle("off", off);
    $("s" + k).disabled = $("i" + k).disabled = off;
    for (const [id, , key, , , factor] of dimensions) {
      $(id + k).value = cfg[key][k] * factor;
      $(id + k).disabled = off;
    }
  }
  const planar =
    modes.slice(0, 2).includes("H") &&
    cfg.robot.model !== "induced" &&
    Math.abs(cfg.robot.elevation) < 90;
  $("turn").disabled = !planar;
  $("turn").title = planar
    ? "Apply a horizontal bias"
    : "Install an X or Y Helmholtz pair for direct heading control.";
  $("push").disabled = $("reverse").disabled = !modes.includes("M");
  $("auto").disabled = modes.every((m) => m === "off");
  $("summary").textContent =
    modes
      .map(
        (m, k) =>
          "XYZ"[k] +
          "   " +
          { M: "opposing (+I, −I)", H: "matching (+I, +I)", off: "removed" }[m],
      )
      .join("    /    ") +
    "     ·     " +
    (planar
      ? "Turn applies a horizontal field at the center."
      : "Turn needs a horizontal Helmholtz pair and an in-plane dipole component.");
  if (cfg.six)
    $("summary").textContent =
      cfg.modes
        .map((m, k) => "XYZ"[k] + (m === "off" ? " removed" : " independent"))
        .join("  /  ") +
      "  ·  Select Removed to disconnect a pair. Switch to Three pairs to use the selected polarity.";
  $("error").textContent = "";
  $("mmh").classList.toggle("on", !cfg.six && modes.join("") === "MMH");
  $("hhm").classList.toggle("on", !cfg.six && modes.join("") === "HHM");
}
$("mmh").onclick = () => configure(configCopy(), true);
$("hhm").onclick = () => configure(configCopy(["H", "H", "M"]), true);
$("fit").onclick = () => {
  cfg.modes.forEach((m, k) => {
    if (m !== "off")
      cfg.half_spacing_mm[k] =
        (cfg.radius_mm[k] * (m === "M" ? Math.sqrt(3) : 1)) / 2;
  });
  configure(cfg, false, I);
};
function readPreset(data) {
  const next = configCopy();
  const check = (v, lo, hi) => Number.isFinite(v) && v >= lo && v <= hi;
  const triple = (a, valid) =>
    Array.isArray(a) && a.length === 3 && a.every(valid);
  if (!triple(data.modes, (v) => ["M", "H", "off"].includes(v)))
    throw Error("modes");
  next.modes = data.modes;
  next.six = data.six === true;
  next.xyz = data.xyz === true;
  if (
    next.six &&
    (!Array.isArray(data.winding_A) ||
      data.winding_A.length !== 6 ||
      !data.winding_A.every((v) => check(v, -2, 2)))
  )
    throw Error("winding_A");
  if (data.robot) next.robot = validateBody(data.robot);
  for (const [, , key, min, max, factor] of dimensions) {
    if (
      !triple(
        data[key],
        (v) =>
          check(v * factor, min, max) &&
          typeof v === "number" &&
          (key !== "turns" || Number.isInteger(v)),
      )
    )
      throw Error(key);
    next[key] = data[key];
  }
  for (const [key, , min, max] of fields) {
    const valid = (v) =>
      check(v, min, max) || (key === "resistance_ohm" && v === null);
    const value = data[key] === undefined ? next[key] : data[key];
    if (!(Array.isArray(next[key]) ? triple(value, valid) : valid(value)))
      throw Error(key);
    next[key] = value;
  }
  if (!triple(data.initial_current_A, (v) => check(v, -2, 2)))
    throw Error("initial_current_A");
  return next;
}
$("import").onclick = () => $("loader").click();
$("loader").onchange = async (e) => {
  const file = e.target.files[0];
  if (!file) return;
  e.target.value = "";
  try {
    if (file.size > 65536) throw Error("file size");
    const data = JSON.parse(await file.text());
    configure(readPreset(data), true, data.initial_current_A);
    if (cfg.six) drive.apply(data.winding_A);
  } catch (err) {
    $("error").textContent =
      "Unable to load this configuration. Check the JSON format and parameter ranges.";
  }
};
const modelMesh = createMesh(),
  bodyView = createBody(),
  spatial = createSpatialView(),
  drive = createDrive();
configure(cfg, true);
requestAnimationFrame(frame);

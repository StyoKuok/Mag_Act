"use strict";
// Cache the three independent field maps in SI. The camera rotates the
// projection only. Slice coordinates and the probe stay in the lab frame.
function createSpatialView() {
  const canvas = $("space"),
    c = canvas.getContext("2d");
  let az = -0.94,
    el = 0.49,
    spin = false,
    last = 0;
  const probe = [4, -3, 6];
  let grid = [],
    half = 20,
    probeMap,
    derivatives;
  const bathGrid = [],
    coilGrid = [];
  let following = false,
    picks = new Map();
  function currents() {
    return drive
      .command()
      .map((v, j) =>
        $("layer").value === "all" ||
        +$("layer").value === (cfg.six ? j >> 1 : j)
          ? v
          : 0,
      );
  }
  function available(p) {
    return axes.every(
      (k) =>
        cfg.modes[k] === "off" ||
        Math.hypot(
          Math.abs(p[k]) - cfg.half_spacing_mm[k],
          Math.hypot(p[(k + 1) % 3], p[(k + 2) % 3]) - cfg.radius_mm[k],
        ) > Math.max(0.02 * cfg.radius_mm[k], 1),
    );
  }
  function follow(v) {
    following = v;
    $("follow").classList.toggle("on", v);
  }
  function move(p) {
    if (p.some((x) => Math.abs(x) > half))
      $("span").value = Math.ceil(Math.max(...p.map(Math.abs)));
    probe.splice(0, 3, ...p);
    rebuild();
    dirty = true;
  }
  $("follow").onclick = () => follow(!following);
  $("origin").onclick = () => {
    follow(false);
    move([0, 0, 0]);
  };
  $("layer").onchange = () => {
    dirty = true;
  };
  for (const id of ["space", "rig", "dish"]) {
    const el = $(id);
    let first;
    el.addEventListener("pointerdown", (e) => (first = [e.clientX, e.clientY]));
    el.addEventListener("pointerup", (e) => {
      if (
        !first ||
        Math.hypot(e.clientX - first[0], e.clientY - first[1]) > 5 ||
        (id === "dish" && (!dish3D || !$("bathField").checked)) ||
        (id === "rig" && !$("rigField").classList.contains("on"))
      )
        return;
      const r = el.getBoundingClientRect(),
        scale = Math.min(r.width / el.width, r.height / el.height);
      const x = el.width / 2 + (e.clientX - r.left - r.width / 2) / scale,
        y = el.height / 2 + (e.clientY - r.top - r.height / 2) / scale;
      let best = 14 / scale,
        selected;
      for (const [p, u, v, dx, dy] of picks.get(el) || []) {
        const t = clamp(
          ((x - u) * dx + (y - v) * dy) / (dx * dx + dy * dy || 1),
          0,
          1,
        );
        const d = Math.hypot(x - u - t * dx, y - v - t * dy);
        if (d < best) {
          selected = p;
          best = d;
        }
      }
      if (selected) {
        follow(false);
        move(selected);
      }
    });
  }
  function overlay(c, project, size, bath) {
    const list = bath ? bathGrid : coilGrid;
    const origin = project([0, 0, 0]),
      amps = currents();
    const mapped = list.map(([p, A]) => [p, project(p), sim.field(A, amps)]);
    const peak = Math.max(0, ...mapped.map(([, q, b]) => Math.hypot(...b)));
    const hits = [];
    const axis = project([1, 0, 0]),
      axisY = project([0, 1, 0]);
    const zoom = Math.hypot(axis[0] - origin[0], axisY[0] - origin[0]);
    const color = $("layer").value === "all" ? mint : colors[+$("layer").value];
    for (const [p, [x, y], b] of mapped) {
      const [u, v] = project(
        b.map((t) => (peak > 1e-15 ? (size * t) / (peak * zoom) : 0)),
      );
      const dx = u - origin[0],
        dy = v - origin[1];
      hits.push([p, x, y, dx, dy]);
      c.globalAlpha = bath ? 0.76 : 0.88;
      dot(c, x, y, 2.1, "#879faa");
      arrow(c, x, y, dx, dy, "#ffffff", bath ? 5 : 4);
      arrow(c, x, y, dx, dy, color, bath ? 3.7 : 3);
    }
    c.globalAlpha = 1;
    picks.set(c.canvas, hits);
    const [x, y] = project(probe);
    if (Math.hypot(x - origin[0], y - origin[1]) < c.canvas.height * 0.48) {
      dot(c, x, y, 9, "white", 5);
      dot(c, x, y, 8, "#182f44", 3);
    }
    label(
      c,
      "Peak  " + (peak * 1e3).toFixed(3) + " mT",
      c.canvas.width - 24,
      c.canvas.height - 30,
      bath ? 26 : 22,
      color,
      "right",
    );
  }
  function sample(p) {
    return sim.map(...p.map((x) => x / 1000));
  }
  function init() {
    bathGrid.length = coilGrid.length = 0;
    const extent = Math.max(
      30,
      ...cfg.radius_mm.filter((_, k) => cfg.modes[k] !== "off"),
    );
    for (let x = -2; x <= 2; x++)
      for (let y = -2; y <= 2; y++)
        for (let z = -2; z <= 2; z++) {
          const p = [x, y, z].map((q) => q * extent * 0.36);
          if (available(p)) coilGrid.push([p, sample(p)]);
          if (Math.hypot(x, y) < 2.4 && Math.abs(z) === 1) {
            const q = [9 * x, 9 * y, z * 1.75];
            bathGrid.push([q, sample(q)]);
          }
        }
    rebuild();
  }
  function rebuild() {
    dirty = true;
    half = +$("span").value;
    $("extent").value = "±" + half + " mm";
    const slice = $("slice").value;
    const n = slice === "3D" ? 2 : 4;
    const rows = axes.map((k) => {
      let input = $("p" + k);
      input.min = -half;
      input.max = half;
      probe[k] = clamp(probe[k], -half, half);
      if (input !== document.activeElement) input.value = probe[k];
      return slice === "3D" || slice.includes("XYZ"[k])
        ? Array.from({ length: 2 * n + 1 }, (_, i) => ((i - n) * half) / n)
        : [probe[k]];
    });
    grid = [];
    for (let x of rows[0])
      for (let y of rows[1])
        for (let z of rows[2]) {
          const p = [x, y, z];
          if (available(p)) grid.push([p, sample(p)]);
        }
    updateProbe();
  }
  function updateProbe() {
    probeMap = available(probe) ? sample(probe) : null;
    if (!probeMap) return;
    derivatives = axes.map((k) => {
      const plus = probe.slice(),
        minus = probe.slice();
      plus[k] += 0.01;
      minus[k] -= 0.01;
      const a = sample(plus),
        b = sample(minus);
      return a.map((v, j) => (v - b[j]) / 2e-5);
    });
  }
  for (let k of axes) {
    const labelEl = document.createElement("label");
    labelEl.textContent = "XYZ"[k];
    labelEl.style.color = colors[k];
    const input = document.createElement("input");
    Object.assign(input, {
      id: "p" + k,
      type: "number",
      step: "any",
      required: true,
    });
    input.oninput = () => {
      if (input.validity.valid) {
        follow(false);
        probe[k] = input.valueAsNumber;
        rebuild();
      }
    };
    input.onchange = () => (input.value = probe[k]);
    labelEl.append(input);
    $("probe").append(labelEl);
  }
  $("span").oninput = rebuild;
  $("slice").onchange = rebuild;
  function rotate(flag) {
    spin = flag;
    $("orbit").classList.toggle("on", spin);
    $("orbit").textContent = spin ? "Stop orbit" : "Orbit";
  }
  $("orbit").onclick = () => rotate(!spin);
  $("home").onclick = () => {
    rotate(false);
    az = -0.94;
    el = 0.49;
  };
  grab(canvas, (_, dx, dy) => {
    rotate(false);
    az += dx * 0.009;
    el = clamp(el + dy * 0.009, -Math.PI / 2, Math.PI / 2);
  });
  function row(name, color, values) {
    return (
      '<tr><th style="color:' +
      color +
      '">' +
      name +
      "</th>" +
      values
        .map(
          (v) =>
            "<td>" + (Math.abs(v) < 5e-8 ? 0 : v * 1000).toFixed(4) + "</td>",
        )
        .join("") +
      "</tr>"
    );
  }
  function draw(now) {
    if (spin) az += Math.min(now - last, 100) * 0.00038;
    last = now;
    if (following) {
      const p = [state.x * 1000, state.y * 1000, state.z * 1000];
      if ($("slice").value === "3D" && p.every((x) => Math.abs(x) <= half)) {
        probe.splice(0, 3, ...p);
        axes.forEach((k) => ($("p" + k).value = p[k].toFixed(3)));
        updateProbe();
        dirty = true;
      } else move(p);
    }
    const layer = $("layer").value,
      all = layer === "all",
      col = all ? mint : colors[+layer];
    const currents = drive
      .command()
      .map((v, j) => (all || +layer === (cfg.six ? j >> 1 : j) ? v : 0));
    const ca = Math.cos(az),
      sa = Math.sin(az),
      ce = Math.cos(el),
      se = Math.sin(el);
    const scale = 220 / half;
    function project([x, y, z]) {
      let depth = x * ca + y * sa;
      return [
        660 + scale * (y * ca - x * sa),
        415 + scale * (depth * se - z * ce),
        (depth * ce + z * se) / half,
      ];
    }
    const B = probeMap ? sim.field(probeMap, currents) : [0, 0, 0];
    const vectors = grid.map(([p, A]) => [
      project(p),
      sim.field(A, currents),
      p,
    ]);
    vectors.sort(([a], [b]) => a[2] - b[2]);
    const peak = Math.max(
      Math.hypot(...B),
      ...vectors.map(([, v]) => Math.hypot(...v)),
    );
    const size = $("slice").value === "3D" ? 77 : 50;
    const gain = peak > 1e-15 ? size / (peak * scale) : 0;
    c.clearRect(0, 0, 1320, 840);
    for (const k of axes) {
      for (let i of [-1, 1])
        for (let j of [-1, 1]) {
          let p = [];
          p[k] = -half;
          p[(k + 1) % 3] = i * half;
          p[(k + 2) % 3] = j * half;
          let q = p.slice();
          q[k] = half;
          path(c, [project(p), project(q)], "#bbcad1", 1.8);
        }
      const a = [0, 0, 0];
      a[k] = half * 1.27;
      const b = project(a);
      c.setLineDash([6, 7]);
      path(c, [[660, 415], b], colors[k], 2);
      c.setLineDash([]);
      label(
        c,
        "+" + "XYZ"[k],
        660 + (b[0] - 660) * 1.1,
        415 + (b[1] - 415) * 1.1,
        27,
        colors[k],
      );
    }
    function glyph([x, y, depth], v, active = false) {
      const [u, w] = project(v.map((t) => t * gain));
      const dx = u - 660,
        dy = w - 415;
      c.globalAlpha = active ? 1 : clamp(0.74 + depth * 0.2, 0.34, 1);
      if (active) {
        dot(c, x, y, 12, "white");
        dot(c, x, y, 10, "#25394a", 3);
        dot(c, x, y, 5, "#b77900");
        arrow(c, x, y, dx, dy, "white", 11);
        arrow(c, x, y, dx, dy, "#263c50", 7);
      } else {
        dot(c, x, y, 2.7, "#9aadba");
        arrow(c, x, y, dx, dy, col, 4.1);
      }
      c.globalAlpha = 1;
    }
    const hits = [];
    for (const [a, v, p] of vectors) {
      glyph(a, v);
      const q = project(v.map((t) => t * gain));
      hits.push([p, a[0], a[1], q[0] - 660, q[1] - 415]);
    }
    picks.set(canvas, hits);
    const base = project(probe);
    glyph(base, B, true);
    label(
      c,
      (all ? "Combined" : "XYZ"[layer] + " pair") +
        "   /   " +
        $("slice").value,
      38,
      46,
      34,
      col,
      "left",
    );
    if (gain) arrow(c, 40, 791, size, 0, col, 4.1);
    label(
      c,
      (peak * 1000).toFixed(4) + " mT",
      gain ? size + 57 : 40,
      791,
      29,
      col,
      "left",
    );
    label(
      c,
      probeMap
        ? "Probe   |B|   " + (Math.hypot(...B) * 1000).toFixed(4) + " mT"
        : "Near winding",
      1280,
      791,
      30,
      "#263c50",
      "right",
    );
    if (!probeMap) {
      $("selection").textContent = $("direction").textContent =
        "Too close to a thin winding. Move the probe.";
      $("readings").textContent =
        $("gradient").textContent =
        $("gradientTitle").textContent =
          "";
      return;
    }
    const mag = Math.hypot(...B);
    $("direction").textContent =
      "|B| " +
      (mag * 1000).toFixed(4) +
      " mT  ·  " +
      (mag > 1e-15
        ? "Unit vector (" + B.map((v) => (v / mag).toFixed(3)).join(", ") + ")"
        : "Direction undefined");
    $("selection").textContent =
      (all ? "Combined" : "XYZ"[layer] + " pair") +
      "   ·   (" +
      probe.map((x) => x.toFixed(2)).join(", ") +
      ") mm    ·    " +
      $("direction").textContent;
    $("readings").innerHTML =
      axes
        .map((k) =>
          row("XYZ"[k], colors[k], sim.part(probeMap, drive.command(), k)),
        )
        .join("") + row("Sum", mint, sim.field(probeMap, drive.command()));
    const G = derivatives.map((A) => sim.field(A, currents));
    $("gradientTitle").textContent = all
      ? "Combined field"
      : "XYZ"[layer] + " pair";
    $("gradient").innerHTML = axes
      .map((k) =>
        row(
          "B" + "xyz"[k],
          "#29414e",
          G.map((d) => d[k]),
        ),
      )
      .join("");
  }
  return { rebuild: init, draw, overlay, currents, follow, isFollowing: () => following };
}

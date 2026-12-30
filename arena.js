"use strict";
function createArena(canvas, mini = false) {
  const c = canvas.getContext("2d"),
    P = Planning,
    V = Tank;
  let az = -1.02,
    el = 0.54,
    orbit = false,
    scale = unit,
    volume = false,
    project,
    zoom = 1;
  function view(flag) {
    orbit = flag;
    if (mini) return;
    $("overhead").classList.toggle("on", !flag);
    $("oblique").classList.toggle("on", flag);
    $("editHint").textContent = flag
      ? "Drag to orbit. Scroll to zoom. Switch to XY to edit."
      : "Drag a marker or an obstacle. Select an object to resize it.";
  }
  function point(e) {
    const b = canvas.getBoundingClientRect();
    return [
      (((e.clientX - b.left) / b.width - 0.5) * 960) / scale,
      ((0.5 - (e.clientY - b.top) / b.height) * 960) / scale,
    ];
  }
  canvas.onwheel = (e) => {
    if (!orbit) return;
    e.preventDefault();
    zoom = clamp(zoom * Math.exp(-0.001 * e.deltaY), 0.6, 2.4);
  };
  function line(points, color, w, fill = false) {
    path(c, points.map(project), color, w, fill);
  }
  function ring(x, y, z, r) {
    return Array.from({ length: 65 }, (_, i) => [
      x + Math.cos((i * rad) / 64) * r,
      y + Math.sin((i * rad) / 64) * r,
      z,
    ]);
  }
  function frameBox(center, half, color, w, fill) {
    const corners = Array.from({ length: 8 }, (_, i) =>
      center.map((x, k) => x + ((i >> k) & 1 ? 1 : -1) * half[k]),
    );
    for (const ids of [
      [0, 1, 3, 2],
      [4, 5, 7, 6],
      [0, 1, 5, 4],
      [2, 3, 7, 6],
      [0, 2, 6, 4],
      [1, 3, 7, 5],
    ]) {
      const points = ids.map((i) => corners[i]);
      if (fill) line(points, fill, 0, true);
      line([...points, points[0]], color, w);
    }
  }
  function solid(o, t, selected, pad) {
    const [x, y, z] = V.center(o, t),
      col = selected ? "#e08a26" : "#436075";
    if (o.type === "Box") {
      frameBox(
        [x, y, z],
        o.core,
        col,
        selected ? 4 : 2,
        selected ? "#e58e3225" : "#41698724",
      );
      if (pad)
        frameBox(
          [x, y, z],
          o.core.map((x) => x + pad),
          "#98552066",
          1,
        );
    } else {
      const a = project([x - o.core[0], y - o.core[1], z]),
        b = project([x + o.core[0], y + o.core[1], z]);
      const r = o.r * scale;
      const fill = c.createLinearGradient(a[0], a[1] - r, b[0] + r, b[1] + r);
      fill.addColorStop(0, "#c8dee5eb");
      fill.addColorStop(0.5, "#7992a5eb");
      fill.addColorStop(1, "#405564eb");
      if (pad) path(c, [a, b], "#b6531915", 2 * (r + pad * scale));
      path(c, [a, b], col, 2 * r + 4);
      path(c, [a, b], fill, 2 * r);
      if (!o.core[0] && !o.core[1]) {
        dot(c, ...a.slice(0, 2), r + 2, col);
        dot(c, ...a.slice(0, 2), r, fill);
      }
    }
    if (orbit)
      line(
        [
          [x, y, -16],
          [x, y, z],
        ],
        "#547e9188",
        1.5,
      );
  }
  function flat(o, t, selected, pad) {
    const y = P.at(o, t),
      r = o.r;
    function outline(z, expand) {
      const list = [];
      for (let k = 0; k < 4; k++)
        for (let i = 0; i <= 10; i++) {
          const a = ((k + i / 10) * Math.PI) / 2;
          list.push([
            o.x +
              (k === 0 || k === 3 ? o.a : -o.a) +
              (r + expand) * Math.cos(a),
            y + (k < 2 ? o.b : -o.b) + (r + expand) * Math.sin(a),
            z,
          ]);
        }
      return [...list, list[0]];
    }
    if (pad) {
      line(outline(0, pad), "#c475281a", 0, true);
      line(outline(0, pad), "#b65c2688", 1.8);
    }
    const base = outline(0, 0);
    c.save();
    c.shadowColor = "#172b3c62";
    c.shadowBlur = 14;
    c.shadowOffsetY = 9;
    line(base, "#415563", 0, true);
    c.restore();
    if (orbit)
      for (let i = 1; i < 9; i++) line(outline(i / 5, 0), "#42596a", 0, true);
    const [x0, y0] = project([o.x, y]),
      h = Math.max(7, o.h * scale * 0.5);
    const g = c.createLinearGradient(x0 - h, y0 - h, x0 + h, y0 + h);
    g.addColorStop(0, "#bac8ce");
    g.addColorStop(0.45, "#8399aa");
    g.addColorStop(1, "#526777");
    const top = outline(orbit ? 1.8 : 0, 0);
    line(top, g, 0, true);
    line(
      top,
      selected ? "#fb9b2c" : o.travel ? "#c15125" : "#455e70",
      selected ? 5 : 2.2,
    );
  }
  function draw({
    map,
    route,
    edges,
    tree,
    highlight,
    preview,
    ready,
    selected,
    options,
    row,
    rows,
    index,
    ranges,
    ghost,
    nominalTrace,
    trailColor = mint,
  }) {
    volume = !!map.volume;
    scale = orbit ? (volume ? 13.7 : 16.5) * zoom : volume ? 18 : unit;
    const cam = camera3D(az, el, scale, 480, 480);
    project = ([x, y, z = 0]) =>
      orbit ? cam.project([x, y, z]) : [480 + x * scale, 480 - y * scale, z];
    const t = row?.t || 0,
      p = row?.p || map.start,
      pad = $("inflate").checked ? options.radius + options.margin : 0;
    c.clearRect(0, 0, 960, 960);
    c.lineJoin = c.lineCap = "round";
    if (volume) {
      frameBox([0, 0, 0], V.half, "#7799ab99", 2, "#83b6c311");
      for (let i = -16; i <= 16; i += 4) {
        line(
          [
            [-22, i, -16],
            [22, i, -16],
          ],
          "#446b8126",
          1.2,
        );
        line(
          [
            [i, -18, -16],
            [i, 18, -16],
          ],
          "#446b8126",
          1.2,
        );
      }
      if (pad)
        frameBox(
          [0, 0, 0],
          V.half.map((h) => h - pad),
          "#b65c2655",
          1,
        );
    } else {
      if (orbit) modelMesh.bath(c, cam);
      else if (plate.naturalWidth) {
        c.save();
        c.beginPath();
        c.arc(480, 480, 453, 0, rad);
        c.clip();
        c.drawImage(plate, 0, 0, 960, 960);
        c.restore();
      }
      const wall = (r) =>
        map.square
          ? [
              [1, 1],
              [1, -1],
              [-1, -1],
              [-1, 1],
              [1, 1],
            ].map((q) => q.map((x) => x * (16.8 - r)))
          : ring(0, 0, 0, P.R - r);
      line(wall(0), "#27536a88", map.square ? 6 : 2);
      if (pad) line(wall(pad), "#b65c2688", 2);
    }
    const origin = project(p);
    if (!mini && $("navField").checked && row) {
      const fields = cache
        .filter(([x, y]) => !volume || Math.abs(y) <= 18)
        .map(([x, y, A]) => {
          const z = p[2] || 0;
          return [
            [x, y, z],
            sim.field(z ? sim.map(x / 1000, y / 1000, z / 1000) : A, row.amps),
          ];
        });
      const max = Math.max(
        0.000001,
        ...fields.map(([, B]) => Math.hypot(...B)),
      );
      for (const [q, B] of fields) {
        const a = project(q),
          b = project(q.map((x, k) => x + (3 * B[k]) / max));
        arrow(c, a[0], a[1], b[0] - a[0], b[1] - a[1], "#125766aa", 3);
      }
    }
    for (const o of map.obs) {
      if (o.travel)
        line(
          [
            [o.x, o.y - o.travel, o.z],
            [o.x, o.y + o.travel, o.z],
          ],
          "#cd612caa",
          3,
        );
      if (volume) solid(o, t, o === selected, pad);
      else flat(o, t, o === selected, pad);
    }
    if (preview || $(mini ? "raceTrees" : "search").checked) {
      function links(list, color, width) {
        c.beginPath();
        for (const [a, b] of list) {
          c.moveTo(...project(a).slice(0, 2));
          c.lineTo(...project(b).slice(0, 2));
        }
        c.strokeStyle = color;
        c.lineWidth = width;
        c.stroke();
      }
      if ($("road").checked)
        links(tree.roadmap, tree.parents.size ? "#62788739" : "#52758a7a", 1.1);
      if ($("retired").checked) {
        c.setLineDash([4, 5]);
        links(tree.replaced, "#cb702a9c", 2);
        c.setLineDash([]);
      }
      const strong = preview || !row;
      links(
        tree.parents.values(),
        strong ? "#1a6099ab" : "#1b588347",
        strong ? 2 : 1.6,
      );
      c.beginPath();
      const radius = tree.parents.size > 1200 ? 1.8 : 2.7;
      for (const [, node] of tree.parents.values()) {
        const [x, y] = project(node);
        c.moveTo(x + radius, y);
        c.arc(x, y, radius, 0, rad);
      }
      c.fillStyle = strong ? "#244e81be" : "#27528269";
      c.fill();
      if (highlight.length) {
        line(highlight, "#fffbf6", 9);
        line(highlight, "#de7124", 5);
        dot(c, ...project(highlight[0]).slice(0, 2), 8, "#ca4c16");
      }
      if (preview && edges) {
        const last = route.events[edges - 1];
        line(last.slice(0,2), orange, 5);
        dot(c, ...project(last[1]).slice(0, 2), 6, orange);
      }
    }
    if (!preview && !ready && (mini || $("showPlan").checked)) {
      c.setLineDash([13, 9]);
      line(route.path, "#2d5496", 5);
      c.setLineDash([]);
    }
    if (row) {
      if (row.prediction && (!mini || $("raceForecast").checked)) {
        c.save();
        c.setLineDash([7, 5]);
        // Mark obstacle positions at the same times as the predicted robot.
        c.setLineDash([]);
        row.prediction.forEach((q, i) => {
          if (i % 4) return;
          dot(c, ...project(q).slice(0, 2), 5, "#b02b7b");
          if (!i) return;
          for (const o of map.obs)
            if (o.travel) {
              c.globalAlpha = 0.15 + i / 70;
              const time = row.decisionTime + i * 0.1;
              if (volume) solid(o, time, false, 0);
              else flat(o, time, false, 0);
            }
        });
        c.restore();
      }
      if ($(mini ? "raceRays" : "rays").checked)
        ranges.forEach((d, i) => {
          const yaw = row.s.yaw + (i * rad) / ranges.length;
          const u = volume
            ? V.direction(i, ranges.length, row.s.yaw)
            : [Math.cos(yaw), Math.sin(yaw)];
          const q = project(p.map((x, k) => x + d * u[k])),
            hit = d < options.range;
          path(
            c,
            [origin, q],
            hit ? "#067f9680" : "#08738d30",
            ranges.length > 100 ? 1.2 : 2,
          );
          if (hit) dot(c, q[0], q[1], ranges.length > 100 ? 2.4 : 4, "#00728b");
        });
      if (ghost?.length) {
        c.setLineDash([8, 7]);
        line(ghost, "#925423", 4);
        c.setLineDash([]);
        dot(c, ...project(ghost.at(-1)).slice(0, 2), 10, "#925423", 4);
      }
      if (nominalTrace?.length) {
        c.setLineDash([12, 6]);
        line(nominalTrace, "#00796b", 6);
        c.setLineDash([]);
      }
      if (index) {
        const trace = rows.slice(0, index + 1).map((r) => r.p);
        line(trace, "#ffffffbb", 10);
        line(trace, trailColor, mini ? 8 : 6);
      }
      if ($(mini ? "raceForecast" : "search").checked)
        for (const q of row.candidates) line([p, q], "#bd822970", 1.8);
      if (pad)
        line(ring(p[0], p[1], p[2] || 0, options.radius), "#bf682a", 2.5);
      if (volume || orbit) {
        if (volume && orbit) line([p, [p[0], p[1], -16]], "#087e75", 2);
        modelMesh.robot(
          c,
          orbit ? cam : camera3D(-Math.PI / 2, Math.PI / 2, scale, 480, 480),
          row.s,
        );
      } else if (!orbit) {
        c.save();
        c.translate(...origin.slice(0, 2));
        c.rotate(-row.s.yaw);
        c.scale(...sim.scale.slice(0, 2));
        if (bot.naturalWidth)
          c.drawImage(bot, -4 * scale, -4 * scale, 8 * scale, 8 * scale);
        c.restore();
      }
      if (mini && options.execution !== "ideal") {
        const drawB = (B, col, w) => {
          const q = project([
            p[0] + B[0] * 5000,
            p[1] + B[1] * 5000,
            (p[2] ?? 0) + B[2] * 5000,
          ]);
          arrow(
            c,
            origin[0],
            origin[1],
            q[0] - origin[0],
            q[1] - origin[1],
            col,
            w,
          );
        };
        drawB(row.nominalB, "#fff", 10);
        drawB(row.B, "#743bad", 6);
      }
      const nose = row.s.R?.[0] || [Math.cos(row.s.yaw), Math.sin(row.s.yaw)];
      dot(
        c,
        ...project(
          p.map((x, k) => x + 0.45 * cfg.robot.length * nose[k]),
        ).slice(0, 2),
        5,
        "#ffca56",
      );
      for (const [v, color, sign] of [
        [row.F.map((x) => x * 1e6), orange, -1],
        [row.vel, lime, 1],
      ]) {
        const q = project(
          p.map((x, k) => x + (v[k] * 4) / Math.max(2.5, Math.hypot(...v))),
        );
        arrow(
          c,
          origin[0],
          origin[1] + sign * 6,
          q[0] - origin[0],
          q[1] - origin[1],
          color,
          5,
        );
      }
    }
    if (row?.prediction && (!mini || $("raceForecast").checked)) {
      line(row.prediction, "#ffffffbf", 6);
      line(row.prediction, "#a91d71", 3);
      dot(c, ...project(row.prediction.at(-1)).slice(0, 2), 6, "#a91d71");
    }
    if (mini && row && options.execution !== "ideal") {
      // Fixed lab-frame XY compass, independently of the rendering camera.
      const x = 848,
        y = 104;
      dot(c, x, y, 85, "#f5f8f9eb");
      dot(c, x, y, 85, "#92a6ad", 2);
      path(
        c,
        [
          [x - 75, y],
          [x + 75, y],
        ],
        "#c0cdd2",
        2,
      );
      path(
        c,
        [
          [x, y - 75],
          [x, y + 75],
        ],
        "#c0cdd2",
        2,
      );
      label(c, "Bxy", x, y + 111, 25, "#536a76");
      const scale =
        70 /
        Math.max(0.0006, Math.hypot(...row.nominalB), Math.hypot(...row.B));
      arrow(
        c,
        x,
        y,
        row.nominalB[0] * scale,
        -row.nominalB[1] * scale,
        "#557589",
        13,
      );
      arrow(c, x, y, row.B[0] * scale, -row.B[1] * scale, "#8245ab", 7);
      dot(c, x, y, 5, "#243e4d");
    }
    for (const [q, s, col] of [
      [map.start, "S", mint],
      [map.goal, "G", "#b95022"],
    ]) {
      const [x, y] = project(q);
      if (volume && orbit) line([q, [q[0], q[1], -16]], col, 2);
      dot(c, x, y, 15, col, 4);
      dot(c, x, y, 6, col);
      const offset = P.dist(p, q) < 3.5 ? 69 : 33;
      dot(c, x, y - offset, 17, col);
      label(c, s, x, y - offset + 1, 23, "white");
    }
    const a = project([0, 0, 0]);
    for (let k = 0; k < (orbit ? 3 : 2); k++) {
      const b = project([0, 1, 2].map((j) => (j === k ? 53 / scale : 0)));
      const dx = b[0] - a[0],
        dy = b[1] - a[1];
      arrow(c, 78, 865, dx, dy, colors[k], 4);
      label(c, "XYZ"[k], 78 + dx * 1.32, 865 + dy * 1.32, 20, colors[k]);
    }
    if (!orbit) {
      path(
        c,
        [
          [740, 914],
          [740, 922],
          [740 + 5 * scale, 922],
          [740 + 5 * scale, 914],
        ],
        "#365365",
        3,
      );
      label(c, "5 mm", 740 + 2.5 * scale, 893, 23, "#365365");
    }
  }
  return {
    draw,
    view,
    point,
    pick(e, tree) {
      const b = canvas.getBoundingClientRect(),
        x = (960 * (e.clientX - b.left)) / b.width,
        y = (960 * (e.clientY - b.top)) / b.height;
      let best = null,
        d = 40;
      for (const [, q] of tree.parents.values()) {
        const [u, v] = project(q),
          gap = Math.hypot(u - x, v - y);
        if (gap < d) {
          best = q;
          d = gap;
        }
      }
      return best;
    },
    get orbit() {
      return orbit;
    },
    camera(angle, elevation, factor) {
      az = angle;
      el = elevation;
      zoom = factor;
    },
    rotate(dx, dy) {
      az += dx * 0.009;
      el = clamp(el + dy * 0.009, 0.12, 1.55);
    },
  };
}

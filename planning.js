/*
The MIT License (MIT)

Copyright (c) 2016 - now Atsushi Sakai and other contributors:
https://github.com/AtsushiSakai/PythonRobotics/contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/
"use strict";
// Millimetres, world XY, radians. Obstacles are axis-aligned rounded boxes.
// A disk and a capsule are the two degenerate rounded-box cases.
const Planning = (() => {
  const V = typeof module !== "undefined" ? require("./volume.js") : Tank;
  const R = 23.91,
    dist = (a, b) =>
      Math.hypot(a[0] - b[0], a[1] - b[1], (a[2] ?? 0) - (b[2] ?? 0)),
    pi = Math.PI;
  const methods = {
    astar: "A*",
    dijkstra: "Dijkstra",
    theta: "Theta*",
    weighted: "Weighted A*",
    bfs: "Breadth-first",
    greedy: "Greedy best-first",
    rrt: "RRT",
    star: "RRT*",
    prm: "PRM · KD-tree",
    dwa: "A* + DWA",
    mpc: "A* + MPC",
    timed: "Space-time A*",
  };
  function random(seed) {
    let x = seed >>> 0;
    return () => {
      x = (Math.imul(1664525, x) + 1013904223) >>> 0;
      return x / 4294967296;
    };
  }
  function obstacle(type, x, y, w, h = w, travel = 0) {
    if (type === "Disk") h = w;
    const r = type === "Box" ? 0 : Math.min(w, h) / 2;
    return { type, x, y, w, h, travel, r, a: w / 2 - r, b: h / 2 - r };
  }
  const at = (o, t) => o.y + (o.travel ? o.travel * Math.sin(0.68 * t) : 0);
  function gap(o, p, t = 0) {
    const x = Math.abs(p[0] - o.x) - o.a,
      y = Math.abs(p[1] - at(o, t)) - o.b;
    return (
      Math.hypot(Math.max(0, x), Math.max(0, y)) +
      Math.min(0, Math.max(x, y)) -
      o.r
    );
  }
  function clear(m, p, t = 0) {
    if (m.volume) return V.clear(m, p, t);
    let d = m.square
      ? 16.8 - Math.max(Math.abs(p[0]), Math.abs(p[1]))
      : R - Math.hypot(...p);
    for (const o of m.obs) d = Math.min(d, gap(o, p, t));
    return d;
  }
  function disk(x, y, u, v, r) {
    const q = x * u + y * v,
      d = q * q + r * r - x * x - y * y;
    if (d < 0 || q > 0) return Infinity;
    return -q - Math.sqrt(d);
  }
  function box(x, y, u, v, a, b) {
    const tx = u ? (-a - x) / u : -Infinity,
      xx = u ? (a - x) / u : Infinity;
    const ty = v ? (-b - y) / v : -Infinity,
      yy = v ? (b - y) / v : Infinity;
    if ((!u && Math.abs(x) > a) || (!v && Math.abs(y) > b)) return Infinity;
    const lo = Math.max(0, Math.min(tx, xx), Math.min(ty, yy));
    return lo <= Math.min(Math.max(tx, xx), Math.max(ty, yy)) ? lo : Infinity;
  }
  // Exact first hit on the Minkowski sum of a rectangle and a disk.
  function hit(o, p, u, v, pad, t) {
    const x = p[0] - o.x,
      y = p[1] - at(o, t),
      r = o.r + pad,
      a = o.a,
      b = o.b;
    if (!a && !b) return disk(x, y, u, v, r);
    if (!r) return box(x, y, u, v, a, b);
    let d = Math.min(box(x, y, u, v, a + r, b), box(x, y, u, v, a, b + r));
    for (const i of [-a, a])
      for (const j of [-b, b]) d = Math.min(d, disk(x - i, y - j, u, v, r));
    return d;
  }
  function edge(m, p, q, pad, t = 0) {
    if (m.volume) return V.edge(m, p, q, pad, t);
    if (clear(m, q, t) <= pad || clear(m, p, t) <= pad) return false;
    const d = dist(p, q);
    if (!d) return true;
    for (const o of m.obs) {
      if (
        Math.min(p[0], q[0]) > o.x + o.w / 2 + pad ||
        Math.max(p[0], q[0]) < o.x - o.w / 2 - pad ||
        Math.min(p[1], q[1]) > at(o, t) + o.h / 2 + pad ||
        Math.max(p[1], q[1]) < at(o, t) - o.h / 2 - pad
      )
        continue;
      if (hit(o, p, (q[0] - p[0]) / d, (q[1] - p[1]) / d, pad, t) <= d)
        return false;
    }
    return true;
  }
  function scan(m, p, yaw, t, n, range) {
    if (m.volume) return V.scan(m, p, yaw, t, n, range);
    const rays = [];
    for (let j = 0; j < n; j++) {
      const angle = yaw + (j * 2 * pi) / n,
        u = Math.cos(angle),
        v = Math.sin(angle),
        dot = p[0] * u + p[1] * v;
      let d =
        Math.sqrt(Math.max(0, R * R - p[0] ** 2 - p[1] ** 2 + dot * dot)) - dot;
      if (m.square)
        d = Math.min(
          u ? (Math.sign(u) * 16.8 - p[0]) / u : Infinity,
          v ? (Math.sign(v) * 16.8 - p[1]) / v : Infinity,
        );
      for (const o of m.obs) d = Math.min(d, hit(o, p, u, v, 0, t));
      rays.push(Math.min(range, Math.max(0, d)));
    }
    return rays;
  }
  function scene(env, count, diam, shape, seed, start, goal, pad) {
    if (env.startsWith("3D"))
      return V.scene(
        env,
        count,
        diam,
        shape,
        seed,
        start,
        goal,
        pad,
        random(seed),
      );
    const m = { square: env === "Square", obs: [], start, goal, env, seed };
    const wall = (...args) => m.obs.push(obstacle(...args));
    if (env === "Passage") {
      for (const side of [-1, 1]) wall("Box", 0, side * 12, 4, 16);
    }
    if (env === "Maze") {
      wall("Box", -6, -7, 2, 21);
      wall("Box", 6, 7, 2, 21);
    }
    if (env === "Vessel") {
      for (const s of [-1, 1]) {
        wall("Capsule", -8, s * 13 + 1, 14, 2.4);
        wall("Capsule", 8, s * 13 - 1, 14, 2.4);
      }
      wall("Disk", 0, 0, 3.5);
    }
    if (env === "Crossing") wall("Disk", 0, 0, diam, diam, 8);
    const rng = random(seed);
    m.obs.length = Math.min(count, m.obs.length);
    for (let i = 0; i < 3000 && m.obs.length < count; i++) {
      const type =
        shape === "Mixed"
          ? ["Disk", "Box", "Capsule"][Math.floor(rng() * 3)]
          : shape;
      const w = diam,
        h =
          type === "Box" ? diam * 0.8 : type === "Capsule" ? diam * 0.53 : diam;
      const x = (rng() - 0.5) * 43,
        y = (rng() - 0.5) * 43;
      const o = obstacle(type, x, y, w, h);
      if (
        clear(m, [x, y]) < Math.hypot(w, h) / 2 + 0.6 ||
        [start, goal].some((p) => gap(o, p) < pad + 0.9)
      )
        continue;
      if (
        m.obs.some(
          (other) =>
            other.travel && Math.abs(x - other.x) < (w + other.w) / 2 + 1,
        )
      )
        continue;
      if (env === "Vessel" && Math.abs(y) < 9) continue;
      m.obs.push(o);
    }
    return m;
  }
  function length(path) {
    return path.slice(1).reduce((s, p, i) => s + dist(path[i], p), 0);
  }
  class Queue {
    data = [];
    push(item) {
      let i = this.data.length;
      this.data.push(item);
      while (i) {
        const j = (i - 1) >> 1;
        if (this.data[j].score <= item.score) break;
        this.data[i] = this.data[j];
        i = j;
      }
      this.data[i] = item;
    }
    pop() {
      const a = this.data,
        first = a[0],
        last = a.pop();
      if (a.length) {
        let i = 0;
        while (2 * i + 1 < a.length) {
          let j = 2 * i + 1;
          if (j + 1 < a.length && a[j + 1].score < a[j].score) j++;
          if (last.score <= a[j].score) break;
          a[i] = a[j];
          i = j;
        }
        a[i] = last;
      }
      return first;
    }
  }
  function trace(node) {
    const path = [];
    for (let n = node; n; n = n.parent) path.push(n.p);
    return path.reverse();
  }
  function graph(m, method, neighbors, visible, events, stats) {
    const queue = new Queue(),
      best = new Map(),
      closed = new Set();
    const put = (p, parent, g) => {
      const key = p.join(),
        h = dist(p, m.goal);
      if (closed.has(key) || best.get(key) <= g) return;
      if (parent) events.push([parent.p, p, best.has(key) ? "relax" : "grow"]);
      best.set(key, g);
      const score =
        method === "greedy"
          ? h
          : method === "bfs" || method === "dijkstra" || method === "prm"
            ? g
            : g + h * (method === "weighted" ? 1.6 : 1);
      queue.push({ key, p, parent, g, score });
    };
    put(m.start, null, 0);
    while (queue.data.length) {
      const n = queue.pop();
      if (closed.has(n.key) || best.get(n.key) < n.g) continue;
      closed.add(n.key);
      if (!dist(n.p, m.goal)) return trace(n);
      stats.expanded++;
      for (const p of neighbors(n.p)) {
        if (closed.has(p.join())) continue;
        const parent =
          method === "theta" && n.parent && visible(n.parent.p, p)
            ? n.parent
            : n;
        put(p, parent, parent.g + (method === "bfs" ? 1 : dist(parent.p, p)));
      }
    }
    return [];
  }
  function grid(m, method, pad, events, stats) {
    const step = m.volume ? 2 : 0.8,
      visible = (a, b) => edge(m, a, b, pad);
    function neighbors(p) {
      const list = [];
      if (
        dist(p, m.goal) < (m.volume ? 1.75 : 1.5) * step &&
        visible(p, m.goal)
      )
        list.push(m.goal);
      const x = Math.round(p[0] / step),
        y = Math.round(p[1] / step);
      for (let i = x - 1; i <= x + 1; i++)
        for (let j = y - 1; j <= y + 1; j++) {
          const z = m.volume ? Math.round(p[2] / step) : 0;
          for (
            let k = z - Number(!!m.volume);
            k <= z + Number(!!m.volume);
            k++
          ) {
            const q = m.volume
              ? [i * step, j * step, k * step]
              : [i * step, j * step];
            if (dist(q, p) > 1e-7 && visible(p, q)) list.push(q);
          }
        }
      return list;
    }
    return graph(m, method, neighbors, visible, events, stats);
  }

  const KD =
    typeof module !== "undefined"
      ? require("./kdTree.js").kdTree
      : globalThis.kdTree;
  const samplePoint = (m, rng) =>
    m.volume
      ? V.half.map((h) => h * (2 * rng() - 1))
      : [48 * rng() - 24, 48 * rng() - 24];
  function roadmap(m, pad, rng, events, stats) {
    const points = [m.start, m.goal];
    for (let i = 0; i < 14000 && points.length < (m.volume ? 1400 : 470); i++) {
      const p = samplePoint(m, rng);
      if (clear(m, p) > pad) points.push(p);
    }
    const tree = new KD(points.slice(), dist, m.volume ? [0, 1, 2] : [0, 1]),
      links = new Map(points.map((p) => [p, new Set()]));
    for (const p of points) {
      for (const [q, d] of tree.nearest(p, m.volume ? 20 : 15)) {
        if (q === p || d > 7 || links.get(p).has(q) || !edge(m, p, q, pad))
          continue;
        links.get(p).add(q);
        links.get(q).add(p);
        events.push([p, q, "roadmap"]);
      }
    }
    return graph(m, "prm", (p) => links.get(p), null, events, stats);
  }
  function treePlan(m, pad, rng, star, events, stats) {
    const root = { p: m.start, g: 0, kids: new Set() },
      nodes = [root];
    const lookup = new Map([[root.p, root]]);
    const tree = new KD([root.p], dist, m.volume ? [0, 1, 2] : [0, 1]);
    function reparent(n, parent, g) {
      if (n.parent) n.parent.kids.delete(n);
      parent.kids.add(n);
      n.parent = parent;
      const delta = g - n.g;
      const stack = [n];
      while (stack.length) {
        const child = stack.pop();
        child.g += delta;
        stack.push(...child.kids);
      }
    }
    const step = 3.2;
    for (let i = 0; i < (m.volume ? 5200 : star ? 1900 : 3200); i++) {
      const sample = rng() < 0.1 ? m.goal : samplePoint(m, rng);
      const [[near, d]] = tree.nearest(sample, 1);
      if (d < 1e-8) continue;
      const p = near.map((x, k) => x + (sample[k] - x) * Math.min(1, step / d));
      if (!edge(m, near, p, pad)) continue;
      const n = { p, g: 0, kids: new Set() };
      const from = lookup.get(near);
      reparent(n, from, from.g + dist(near, p));
      const changes = [];
      if (star) {
        const radius = Math.min(
          5,
          43 *
            Math.pow(
              Math.log(nodes.length + 1) / (nodes.length + 1),
              1 / m.start.length,
            ),
        );
        const around = tree
          .nearest(p, Math.min(nodes.length, 64), radius)
          .map(([q, w]) => [lookup.get(q), w]);
        for (const [q, w] of around)
          if (q.g + w < n.g - 1e-9 && edge(m, q.p, p, pad))
            reparent(n, q, q.g + w);
        for (const [q, w] of around)
          if (n.g + w < q.g - 1e-9 && edge(m, p, q.p, pad)) {
            reparent(q, n, n.g + w);
            changes.push([n.p, q.p, "rewire"]);
          }
      }
      lookup.set(p, n);
      tree.insert(p);
      nodes.push(n);
      stats.expanded++;
      events.push([n.parent.p, p, "grow"], ...changes);
      if (!star && dist(p, m.goal) <= step && edge(m, p, m.goal, pad)) break;
    }
    let best = null,
      cost = Infinity;
    for (const n of nodes) {
      const d = dist(n.p, m.goal);
      if (d <= step && n.g + d < cost && edge(m, n.p, m.goal, pad)) {
        best = n;
        cost = n.g + d;
      }
    }
    if (!best) return [];
    const path = trace(best);
    if (dist(best.p, m.goal) > 1e-8) {
      events.push([best.p, m.goal, "goal"]);
      path.push(m.goal);
    }
    return path;
  }
  // Space-time A* follows the position + time state and wait action of
  // PythonRobotics, with continuous geometry and a speed-dependent clock.
  const interval = (map, speed) => (map.volume ? 2 : 1.6) / speed;
  function timedSearch(map, pad, speed, events, stats) {
    const moving = map.obs.filter((o) => o.travel),
      fixed = { ...map, obs: map.obs.filter((o) => !o.travel) };
    const h = map.volume ? 2 : 1.6,
      dt = interval(map, speed);
    const dirs = map.start.flatMap((_, i) =>
      [-1, 1].map((s) => map.start.map((_, j) => (i === j ? s : 0))),
    );
    if (moving.length) dirs.push(map.start.map(() => 0));
    const queue = new Queue(),
      seen = new Set();
    const cost = (p) =>
      Math.max(
        0,
        Math.ceil(
          p.reduce((s, x, i) => s + Math.abs(x - map.goal[i]), 0) / h - 1e-8,
        ) - 1,
      );
    const start = {
      p: map.start,
      ix: map.start.map(() => 0),
      tick: 0,
      score: 0,
    };
    queue.push(start);
    const key = (p, n) => p.join() + (moving.length ? "@" + n : "");
    seen.add(key(start.p, 0));
    const pieces = Math.max(1, Math.ceil(dt / 0.06));
    const guard = moving.length
      ? ((speed + Math.max(...moving.map((o) => 0.68 * o.travel))) * dt) /
        (2 * pieces)
      : 0;
    while (queue.data.length) {
      const node = queue.pop();
      if (dist(node.p, map.goal) < 1e-8) return trace(node);
      if (stats.expanded >= 16000) {
        stats.note = "Space-time search budget reached.";
        return [];
      }
      const tick = node.tick + 1;
      if (tick * dt > 60) continue;
      stats.expanded++;
      const candidates = dirs.map((d) => {
        const ix = node.ix.map((x, i) => x + d[i]);
        return { ix, p: ix.map((x, i) => +(map.start[i] + x * h).toFixed(9)) };
      });
      if (dist(node.p, map.goal) <= h + 1e-9)
        candidates.unshift({ p: map.goal });
      for (const { p, ix } of candidates) {
        const id = key(p, tick);
        if (seen.has(id) || !edge(fixed, node.p, p, pad)) continue;
        let safe = true;
        if (moving.length)
          for (let j = 0; j <= pieces; j++) {
            const f = j / pieces,
              q = node.p.map((x, i) => x + f * (p[i] - x));
            const time = (node.tick + f) * dt;
            if (
              moving.some(
                (o) =>
                  (map.volume ? V.gap(o, q, time) : gap(o, q, time)) <=
                  pad + guard,
              )
            ) {
              safe = false;
              break;
            }
          }
        if (!safe) continue;
        seen.add(id);
        events.push([
          node.p,
          p,
          dist(node.p, p) < 1e-8 ? "wait" : "grow",
          node.tick,
          tick,
        ]);
        queue.push({ p, ix, tick, parent: node, score: tick + cost(p) });
      }
    }
    return [];
  }
  // The final tree is a snapshot of the accepted parent for every
  // discovered vertex, including the open frontier at termination.
  function treeAt(events, end = events.length) {
    const parents = new Map(),
      replaced = [],
      roadmap = [];
    for (let i = 0; i < end; i++) {
      const event = events[i];
      if (event[2] === "roadmap") {
        roadmap.push(event);
        continue;
      }
      const id = event[1].join() + (event.length > 3 ? "@" + event[4] : "");
      if (parents.has(id)) replaced.push(parents.get(id));
      parents.set(id, event);
    }
    return { parents, replaced, roadmap };
  }
  function plan(m, method, pad, speed = 2.5) {
    const events = [],
      stats = { expanded: 0 },
      rng = random(m.seed),
      start = performance.now();
    if (
      clear(m, m.start) <= pad ||
      clear(
        method === "timed" ? { ...m, obs: m.obs.filter((o) => !o.travel) } : m,
        m.goal,
      ) <= pad
    )
      return {
        path: [],
        events,
        expanded: 0,
        reason: "Start or goal lacks clearance.",
      };
    const path =
      method === "timed"
        ? timedSearch(m, pad, speed, events, stats)
        : method === "prm"
          ? roadmap(m, pad, rng, events, stats)
          : method === "rrt" || method === "star"
            ? treePlan(m, pad, rng, method === "star", events, stats)
            : grid(
                m,
                ["mpc", "dwa"].includes(method) ? "astar" : method,
                pad,
                events,
                stats,
              );
    return {
      path,
      events,
      expanded: stats.expanded,
      interval: method === "timed" ? interval(m, speed) : undefined,
      ms: performance.now() - start,
      length: length(path),
      reason: path.length
        ? ""
        : stats.note ||
          "No route found. Edit obstacles or reduce the clearance.",
    };
  }
  // Holonomic dynamic window. Use measured body velocity, a reachable
  // velocity disk and a finite braking distance in a moving scene.
  function windowVelocity(
    m,
    p,
    v,
    target,
    speed,
    r,
    t,
    scanRanges,
    yaw,
    range,
  ) {
    const accel = 8,
      period = 0.1,
      horizon = 0.7;
    let best = Infinity,
      choice = p.map(() => 0),
      candidates = [];
    const hits = scanRanges.flatMap((d, i) => {
      if (d >= range) return [];
      if (m.volume)
        return [
          V.direction(i, scanRanges.length, yaw).map((u, k) => p[k] + d * u),
        ];
      const a = yaw + (2 * pi * i) / scanRanges.length;
      return [[p[0] + d * Math.cos(a), p[1] + d * Math.sin(a)]];
    });
    for (let x = -4; x <= 4; x++)
      for (let y = -4; y <= 4; y++)
        for (let z = m.volume ? -4 : 0; z <= (m.volume ? 4 : 0); z++) {
          if (x * x + y * y + z * z > 16) continue;
          const vel = v.map((u, k) => u + ([x, y, z][k] * accel * period) / 4),
            s = Math.hypot(...vel);
          if (s > speed + 0.001) continue;
          let closest = Infinity,
            q = p;
          for (let j = 1; j <= 7; j++) {
            const dt = (j * horizon) / 7;
            q = p.map((u, i) => u + dt * vel[i]);
            closest = Math.min(closest, clear(m, q, t + dt) - r);
            if (closest <= 0.03) break;
          }
          if (closest <= 0.03) continue;
          const braking = p.map(
            (u, i) => u + vel[i] * (period + s / (2 * accel)),
          );
          if (hits.some((h) => dist(h, braking) < r + 0.05)) continue;
          candidates.push(q);
          const desired = Math.min(speed, dist(p, target) / horizon);
          const score =
            dist(q, target) +
            0.115 / (closest + 0.03) +
            0.12 * Math.abs(s - desired);
          if (score < best) {
            best = score;
            choice = vel;
          }
        }
    return { choice, candidates };
  }
  return {
    dist,
    scan,
    clear,
    edge,
    scene,
    plan,
    methods,
    interval,
    treeAt,
    random,
    gap,
    at,
    obstacle,
    windowVelocity,
    R,
    length,
  };
})();
if (typeof module !== "undefined") module.exports = Planning;

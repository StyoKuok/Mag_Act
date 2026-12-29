"use strict";
// Controller for the public tabletop demonstration. The simulator is the
// sole writer of pose after initialization. Coordinates on the map are mm.
const NavigationMotion = (() => {
  const P = typeof module !== "undefined" ? require("./planning.js") : Planning;
  const dt = 0.005;
  const xy = (s) => (s.R ? [s.x, s.y, s.z] : [s.x, s.y]).map((x) => 1000 * x);
  const velocity = (s) =>
    (s.R ? [s.vx, s.vy, s.vz] : [s.vx, s.vy]).map((x) => 1000 * x);
  const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);
  function mapAt(sim, s) {
    const h = 1e-5,
      p = [s.x, s.y, s.z];
    const A = sim.map(...p);
    const columns = [0, 1, 2].map((k) => {
      const l = p.slice(),
        r = p.slice();
      l[k] -= h;
      r[k] += h;
      const a = sim.map(...r),
        b = sim.map(...l);
      return a.map((v, j) => (v - b[j]) / (2 * h));
    });
    return { A, columns };
  }
  // Damped least squares in mT and microNewtons. Hold the dipole near
  // 45 degrees so both planar components couple to the opposing windings.
  function allocate(sim, s, goal, t = 0) {
    const m = sim.observe(s, [0, 0, 0, 0, 0, 0]).m;
    const { A, columns } = mapAt(sim, s);
    const dims = s.R ? [0, 1, 2] : [0, 1];
    const rows = dims.map((k) =>
      Array.from({ length: 6 }, (_, j) => A[3 * j + k] * 1000),
    );
    for (const col of columns.slice(0, dims.length))
      rows.push(
        Array.from(
          { length: 6 },
          (_, j) => dot(col.slice(3 * j, 3 * j + 3), m) * 1e6,
        ),
      );
    // Near the centre the gradient columns can lose rank. Change the
    // bias direction over time and regularize the current solution.
    const bias = s.R
      ? [1.5, 2 * Math.cos(6 * t), 2 * Math.sin(6 * t)]
      : [0.43, 0.43];
    const target = [...bias, ...goal.map((v) => v * sim.linear * 1000)];
    const n = target.length;
    const aug = rows.map((r, i) => [
      ...rows.map((q, j) => dot(r, q) + (i === j ? (s.R ? 0.08 : 1e-6) : 0)),
      target[i],
    ]);
    for (let j = 0; j < n; j++) {
      const a = aug[j],
        scale = a[j];
      for (let i = 0; i <= n; i++) a[i] /= scale;
      for (let k = 0; k < n; k++)
        if (k !== j) {
          const b = aug[k],
            factor = b[j];
          for (let i = 0; i <= n; i++) b[i] -= a[i] * factor;
        }
    }
    const amps = rows[0].map((_, k) =>
      rows.reduce((v, r, i) => v + r[k] * aug[i][n], 0),
    );
    const scale = Math.max(1, ...amps.map((x) => Math.abs(x) / 2));
    return amps.map((v) => v / scale);
  }
  function inspect(sim, s, amps) {
    const a = sim.observe(s, amps),
      { columns } = mapAt(sim, s);
    const cols = columns.map((c) => sim.field(c, amps));
    return {
      ...a,
      G: [0, 1, 2].flatMap((k) => cols.map((c) => c[k])),
      parts: [0, 1, 2].map((k) => sim.part(a.A, amps, k)),
    };
  }
  function begin(sim, cfg, map, route, options) {
    const { method, speed, radius, beams, range } = options;
    if (!route.length) throw Error("Plan a route first.");
    if (
      cfg.robot.model === "induced" ||
      (!map.volume && Math.abs(cfg.robot.elevation) > 89.9)
    )
      throw Error("Select a permanent in-plane moment in Actuation.");
    if (cfg.modes.some((m) => m === "off"))
      throw Error("Install all three pairs in Actuation.");
    const s = {
      x: map.start[0] / 1000,
      y: map.start[1] / 1000,
      z: (map.start[2] ?? 0) / 1000,
      vx: 0,
      vy: 0,
      vz: 0,
      w: 0,
      yaw: Math.PI / 4 - (cfg.robot.azimuth * Math.PI) / 180,
    };
    if (map.volume) {
      const c = Math.cos(s.yaw),
        u = Math.sin(s.yaw);
      s.R = [
        [c, u, 0],
        [-u, c, 0],
        [0, 0, 1],
      ];
      s.omega = [0, 0, 0];
    }
    // Bound the look-ahead on sparse paths without altering their geometry.
    if (map.volume)
      route = [
        route[0],
        ...route.slice(1).flatMap((q, i) => {
          const p = route[i],
            n = Math.ceil(P.dist(p, q) / 1.4);
          return Array.from({ length: n }, (_, j) =>
            p.map((x, k) => x + ((q[k] - x) * (j + 1)) / n),
          );
        }),
      ];
    const rows = [];
    let index = 0,
      cmd = map.start.map(() => 0),
      amps = [0, 0, 0, 0, 0, 0],
      candidates = [],
      travelled = 0,
      status = "",
      minGap = Infinity;
    function record() {
      const t = rows.length * dt,
        p = xy(s),
        vel = velocity(s);
      const clearance = P.clear(map, p, t) - radius;
      minGap = Math.min(clearance, minGap);
      if (clearance <= 0) status = "Contact";
      else if (P.dist(p, map.goal) < 0.42) status = "Goal reached";
      else if (t >= 60) status = "Time limit";
      if (!status && rows.length % 20 === 0) {
        while (index + 1 < route.length && P.dist(p, route[index]) < 0.28)
          index++;
        while (
          index + 1 < route.length &&
          P.dist(p, route[index + 1]) <= (map.volume ? 2.0 : 2.2) &&
          P.edge(map, p, route[index + 1], radius + 0.14, t)
        )
          index++;
        const target = route[index],
          d = P.dist(p, target);
        if (method === "dwa") {
          const result = P.windowVelocity(
            map,
            p,
            vel,
            target,
            speed,
            radius,
            t,
            P.scan(map, p, s.yaw, t, beams, range),
            s.yaw,
            range,
          );
          cmd = result.choice;
          candidates = result.candidates;
        } else
          cmd = target.map(
            (v, k) => (v - p[k]) * Math.min(5, speed / Math.max(d, 1e-8)),
          );
      }
      if (status) amps = [0, 0, 0, 0, 0, 0];
      else if (rows.length % 4 === 0) amps = allocate(sim, s, cmd, t);
      const a = sim.observe(s, amps);
      if (![...a.B, ...a.F, ...p, ...vel, ...amps].every(Number.isFinite))
        throw Error("Non-finite response. Check the magnetic configuration.");
      rows.push({
        s: s.R ? { ...s, omega: s.omega.slice() } : { ...s },
        p,
        t,
        amps,
        B: a.B,
        F: a.F,
        tau: a.tau,
        vel,
        clearance,
        minGap,
        travelled,
        index,
        candidates,
        cmd: status ? cmd.map(() => 0) : cmd,
      });
    }
    record();
    function advance() {
      if (status) return;
      const last = rows.at(-1);
      const n = Math.max(
        1,
        Math.ceil(
          (dt *
            Math.sqrt(
              (Math.hypot(...last.B) * Math.hypot(...sim.observe(s, amps).m)) /
                sim.inertia,
            )) /
            0.5,
        ),
      );
      for (let j = 0; j < n; j++) sim.step(s, amps, dt / n);
      travelled += P.dist(xy(s), last.p);
      record();
    }
    return {
      rows,
      route,
      advance,
      get status() {
        return status;
      },
    };
  }
  return { begin, inspect, dt, allocate };
})();
if (typeof module !== "undefined") module.exports = NavigationMotion;

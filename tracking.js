"use strict";
// Controller for the public tabletop demonstration. The simulator is the
// sole writer of pose after initialization. Coordinates on the map are mm.
const NavigationMotion = (() => {
  const P = typeof module !== "undefined" ? require("./planning.js") : Planning;
  const MPC =
    typeof module === "undefined" ? PredictiveControl : require("./mpc.js");
  const dt = 0.005;
  // Each trial owns its stochastic processes. Playback only reads saved samples.
  // Use separate streams for azimuth, gain and each independent gradient term.
  function processFor(model, seed, rate, channel) {
    const rng = P.random((seed ^ Math.imul(channel + 1, 0x9e3779b9)) >>> 0);
    const normal = () =>
      Math.sqrt(-2 * Math.log(1 - rng())) * Math.cos(2 * Math.PI * rng());
    const rho = Math.exp(-2 * Math.PI * rate * dt);
    const sigma = Math.sqrt(1 - rho * rho);
    let x = 0;
    switch (model) {
      case "periodic":
        return (t) =>
          Math.sin(2 * Math.PI * rate * t * (channel === 0 ? 0.7 : 1));
      case "white":
        return normal;
      case "ou":
        x = normal();
        return () => (x = rho * x + sigma * normal());
      case "walk":
        return () => {
          x += normal() * Math.sqrt(rate * dt);
          while (Math.abs(x) > 2) x = Math.sign(x) * 4 - x;
          return x;
        };
      case "burst": {
        const prob = -Math.expm1(-rate * dt),
          decay = Math.exp(-dt / 0.25);
        return () => {
          x *= decay;
          if (rng() < prob) x += (rng() < 0.5 ? -1 : 1) * (0.75 + 1.25 * rng());
          return x;
        };
      }
      case "ripple": {
        // Random carrier phases and slowly wandering frequencies and envelopes.
        const waves = Array.from({ length: 4 }, (_, i) => ({
          phase: rng() * 2 * Math.PI,
          freq: rate * (0.35 + 0.55 * i + 0.25 * rng()),
          offset: normal(),
          amp: normal(),
        }));
        const a = Math.exp(-rate * dt),
          b = Math.sqrt(1 - a * a);
        return () => {
          let sum = 0;
          for (const w of waves) {
            w.offset = a * w.offset + b * normal();
            w.amp = a * w.amp + b * normal();
            w.phase +=
              2 * Math.PI * dt * w.freq * (1 + 0.3 * Math.tanh(w.offset));
            sum += (1 + 0.5 * Math.tanh(w.amp)) * Math.sin(w.phase);
          }
          return sum / Math.sqrt(2);
        };
      }
      default:
        throw Error("Unknown field noise model");
    }
  }
  function createNoise(o, volume) {
    const model = o.noiseModel ?? "periodic",
      seed = o.noiseSeed ?? 17,
      rate = o.hz ?? 1;
    const channels = Array.from({ length: volume ? 7 : 4 }, (_, i) =>
      processFor(model, seed, rate, i),
    );
    return (t) => channels.map((sample) => sample(t));
  }
  // A uniform bias sets the local azimuth. An independent first-order field
  // adds a symmetric, trace-free Jacobian, anchored at the start of each step.
  function flutter(
    B,
    t,
    o,
    values = createNoise(o, false)(t),
    origin = [0, 0, 0],
  ) {
    const [direction, strength, u, v, w = 0, h = 0, d = 0] = values;
    const gain = Math.max(0.02, 1 + 0.01 * o.ripple * strength);
    const angle = ((o.swing * Math.PI) / 180) * direction;
    const scale = (o.gradientNoise ?? 0) * 0.001;
    const gradient = [u - d / 2, v, w, v, -u - d / 2, h, w, h, d].map(
      (x) => x * scale,
    );
    const c = Math.cos(angle) - 1,
      s = Math.sin(angle);
    return {
      gain,
      angle,
      gradient,
      origin,
      bias: [gain * (c * B[0] - s * B[1]), gain * (s * B[0] + c * B[1]), 0],
    };
  }
  function crossTrack(p, path) {
    let best = P.dist(p, path[0]);
    for (let i = 1; i < path.length; i++) {
      const a = path[i - 1],
        b = path[i];
      let num = 0,
        den = 0;
      for (let k = 0; k < p.length; k++) {
        const d = b[k] - a[k];
        num += (p[k] - a[k]) * d;
        den += d * d;
      }
      const f = Math.max(0, Math.min(1, num / (den || 1)));
      let sq = 0;
      for (let k = 0; k < p.length; k++)
        sq += (p[k] - a[k] - f * (b[k] - a[k])) ** 2;
      best = Math.min(best, Math.sqrt(sq));
    }
    return best;
  }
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
  function allocate(sim, s, goal, t = 0, limit = 2, designDrag = sim.linear) {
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
    const target = [...bias, ...goal.map((v) => v * designDrag * 1000)];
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
    const scale = Math.max(1, ...amps.map((x) => Math.abs(x) / limit));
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
    const ideal = options.execution === "ideal";
    const scheduled =
      method === "timed" && (ideal || map.obs.some((o) => o.travel));
    const original = route;
    const noise =
      options.execution === "flutter"
        ? createNoise(options, !!map.volume)
        : null;
    let maxError = 0,
      peakDrag = 0,
      peakTransverse = 0,
      dragWork = 0;
    let prediction = null,
      disturbance,
      effort = 0,
      peak = 0,
      squared = 0,
      planningMs = 0,
      updates = 0;
    if (!route.length) throw Error("Plan a route first.");
    if (
      !ideal &&
      (cfg.robot.model === "induced" ||
        (!map.volume && Math.abs(cfg.robot.elevation) > 89.9))
    )
      throw Error("Select a permanent in-plane moment in Actuation.");
    if (!ideal && cfg.modes.every((m) => m === "off"))
      throw Error("Install at least one pair in Actuation.");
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
    if (map.volume && !scheduled)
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
    function timedTarget(t) {
      const u = Math.min(route.length - 1, t / P.interval(map, speed));
      const k = Math.floor(u),
        a = route[k],
        b = route[Math.min(route.length - 1, k + 1)];
      return a.map((x, j) => x + (b[j] - x) * (u - k));
    }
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
      if (!status && scheduled) {
        index = Math.min(
          route.length - 1,
          Math.ceil(t / P.interval(map, speed)),
        );
        const delta = timedTarget(t + (ideal ? dt : 0.08)).map(
          (x, k) => x - p[k],
        );
        cmd = delta.map(
          (x) =>
            x *
            Math.min(
              ideal ? 1 / dt : 12.5,
              speed / Math.max(1e-10, Math.hypot(...delta)),
            ),
        );
      } else if (!status && rows.length % 20 === 0) {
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
        const start = performance.now();
        if (method === "mpc") {
          prediction = MPC.solve(
            map,
            route,
            index,
            p,
            vel,
            t,
            options,
            prediction?.moves,
            ideal ? 0 : sim.mass / (options.designDrag ?? sim.linear),
          );
          cmd = prediction.choice;
        } else if (method === "dwa") {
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
        if (method === "mpc" || method === "dwa") {
          planningMs += performance.now() - start;
          updates++;
        }
      }
      if (status || ideal) amps = [0, 0, 0, 0, 0, 0];
      else if (rows.length % 4 === 0)
        amps = allocate(sim, s, cmd, t, options.limit, options.designDrag);
      const nominal = ideal
        ? { B: [0, 0, 0], F: p.map(() => 0), tau: 0 }
        : sim.observe(s, amps);
      disturbance =
        noise && !status
          ? flutter(nominal.B, t, options, noise(t), [s.x, s.y, s.z])
          : undefined;
      const a = disturbance ? sim.observe(s, amps, disturbance) : nominal;
      // Force in N, velocity stored in mm/s. Resolve perpendicular to the
      // instantaneous direction of travel, including vertical motion in XYZ.
      let dragMagnitude, transverse, dragPower;
      if (!ideal) {
        dragMagnitude = Math.hypot(...a.viscous);
        const speed2 = dot(vel, vel),
          workRate = dot(a.viscous, vel);
        dragPower = -workRate * 0.001;
        transverse =
          speed2 > 0
            ? Math.hypot(
                ...a.viscous.map((f, i) => f - (vel[i] * workRate) / speed2),
              )
            : 0;
        if (transverse < 1e-12 * dragMagnitude) transverse = 0;
        peakDrag = Math.max(peakDrag, dragMagnitude);
        peakTransverse = Math.max(peakTransverse, transverse);
        if (rows.length)
          dragWork += dt * 0.5 * (rows.at(-1).dragPower + dragPower);
      }
      const error = crossTrack(p, original);
      squared += error * error;
      maxError = Math.max(maxError, error);
      peak = Math.max(peak, ...amps.map(Math.abs));
      if (![...a.B, ...a.F, ...p, ...vel, ...amps].every(Number.isFinite))
        throw Error("Non-finite response. Check the magnetic configuration.");
      rows.push({
        s: s.R ? { ...s, omega: s.omega.slice() } : { ...s },
        p,
        t,
        amps,
        B: a.B,
        F: a.F,
        viscous: a.viscous,
        dragMagnitude,
        transverse,
        dragPower,
        peakDrag: ideal ? undefined : peakDrag,
        peakTransverse: ideal ? undefined : peakTransverse,
        dragWork: ideal ? undefined : dragWork,
        tau: a.tau,
        vel,
        clearance,
        minGap,
        travelled,
        index,
        candidates,
        prediction: prediction?.forecast,
        forecastGap: prediction?.gap,
        decisionTime: Math.floor(rows.length / 20) * 0.1,
        nominalB: nominal.B,
        disturbance,
        peak,
        effort,
        error,
        maxError,
        rms: Math.sqrt(squared / (rows.length + 1)),
        updates,
        planningMs,
        cmd: status ? cmd.map(() => 0) : cmd,
      });
    }
    let cursor = 1;
    record();
    function advance() {
      if (status) return;
      const last = rows.at(-1);
      if (ideal) {
        const active = method === "mpc" || method === "dwa" || scheduled;
        if (!active) {
          // Exact constant arc-length traversal of the global polyline.
          let budget = speed * dt;
          const pos = last.p.slice();
          while (budget > 1e-10 && cursor < original.length) {
            const q = original[cursor],
              d = P.dist(pos, q);
            if (d <= budget) {
              pos.splice(0, pos.length, ...q);
              cursor++;
              budget -= d;
            } else {
              for (let k = 0; k < pos.length; k++)
                pos[k] += ((q[k] - pos[k]) * budget) / d;
              budget = 0;
            }
          }
          cmd = pos.map((x, k) => (x - last.p[k]) / dt);
          last.cmd = cmd;
        }
        for (let k = 0; k < cmd.length; k++) {
          const key = "xyz"[k];
          s["v" + key] = cmd[k] / 1000;
          s[key] += dt * s["v" + key];
        }
        if (Math.hypot(...cmd) > 1e-9) {
          if (Math.hypot(cmd[0], cmd[1]) > 1e-9)
            s.yaw = Math.atan2(cmd[1], cmd[0]);
          if (s.R) {
            const a = s.yaw,
              b = Math.atan2(cmd[2], Math.hypot(cmd[0], cmd[1]));
            const c = Math.cos(a),
              u = Math.sin(a),
              h = Math.cos(b),
              g = Math.sin(b);
            s.R = [
              [c * h, u * h, g],
              [-u, c, 0],
              [-c * g, -u * g, h],
            ];
          }
        }
      } else {
        effort += dt * dot(amps, amps);
        const n = Math.max(
          1,
          Math.ceil(
            (dt *
              Math.sqrt(
                (Math.hypot(...last.B) *
                  Math.hypot(...sim.observe(s, amps).m)) /
                  sim.inertia,
              )) /
              0.5,
          ),
        );
        for (let j = 0; j < n; j++) sim.step(s, amps, dt / n, disturbance);
      }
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
  return { begin, inspect, dt, allocate, crossTrack, flutter, createNoise };
})();
if (typeof module !== "undefined") module.exports = NavigationMotion;

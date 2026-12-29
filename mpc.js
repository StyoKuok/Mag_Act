"use strict";
// Finite-horizon direct shooting with a shifted warm start. The state is
// position and velocity in mm and mm/s. The input is a velocity setpoint.
// The nominal plant has first-order drag, not a car steering constraint.
const PredictiveControl = (() => {
  const P = typeof module === "undefined" ? Planning : require("./planning.js");
  const period = 0.1,
    steps = 16;
  const norm = (v) => Math.hypot(...v);
  const sub = (a, b) => a.map((x, k) => x - b[k]);
  const clip = (v, m) => {
    const n = norm(v);
    return n > m ? v.map((x) => (x * m) / n) : v;
  };
  function solve(map, path, index, p, v, t, options, warm, lag) {
    const { speed, radius } = options,
      zero = p.map(() => 0),
      decay = lag > 0 ? Math.exp(-period / lag) : 0;
    // Interpolate a time-indexed reference ahead of the current waypoint.
    let q = p,
      j = index;
    const refs = Array.from({ length: steps }, () => {
      let d = speed * period;
      while (d > 1e-9 && j < path.length) {
        const part = sub(path[j], q),
          n = norm(part);
        if (d >= n) {
          d -= n;
          q = path[j++];
        } else {
          q = q.map((x, k) => x + (d * part[k]) / n);
          break;
        }
      }
      return q;
    });
    let best = null,
      tries = 0;
    function test(sequence) {
      let pos = p,
        vel = v,
        cost = 0,
        gap = Infinity;
      const moves = [],
        forecast = [p];
      for (let i = 0; i < steps; i++) {
        const desired = sequence[i];
        const delta = clip(sub(desired, vel), 8 * period);
        const u = clip(
          vel.map((x, k) => x + delta[k]),
          speed,
        );
        const next = pos.map(
          (x, k) => x + period * u[k] + lag * (1 - decay) * (vel[k] - u[k]),
        );
        vel = u.map((x, k) => x + (vel[k] - x) * decay);
        const mid = next.map((x, k) => (x + pos[k]) * 0.5);
        const d =
          Math.min(
            P.clear(map, next, t + (i + 1) * period),
            P.clear(map, mid, t + (i + 0.5) * period),
          ) - radius;
        gap = Math.min(gap, d);
        const e = P.dist(next, refs[i]);
        cost +=
          (i === steps - 1 ? 5 : 1) * e * e +
          0.04 * norm(delta) ** 2 +
          0.18 * Math.max(0, 0.65 - d) ** 2;
        if (d < 0.06) cost += 1e4 * (0.06 - d) ** 2 + 100;
        if (best && cost >= best.cost) return;
        moves.push(u);
        forecast.push(next);
        pos = next;
      }
      best = { moves, forecast, cost, gap };
      tries++;
    }
    const direct = refs.map((q, i) =>
      sub(q, i ? refs[i - 1] : p).map((x) => x / period),
    );
    test(direct);
    if (warm) test([...warm.slice(1), direct.at(-1)]);
    test(Array(steps).fill(zero));
    // Competing side steps and waits escape local minima near a crossing.
    if (
      map.obs.some((o) => o.travel) ||
      best.gap < 0.35 ||
      P.dist(p, refs[0]) < 0.01
    ) {
      for (let axis = 0; axis < p.length; axis++)
        for (const sign of [-1, 1]) {
          const lateral = p.map((_, k) => (axis === k ? sign * speed : 0));
          for (const n of [6, steps])
            test(direct.map((u, i) => (i < n ? lateral : u)));
        }
      for (const n of [4, 9, 13])
        test(direct.map((u, i) => (i < n ? zero : u)));
    }
    // Block coordinate search on the input sequence, in receding horizon.
    for (const magnitude of [1, 0.36]) {
      for (const [l, h] of [
        [0, 5],
        [5, 10],
        [10, 16],
      ]) {
        const base = best.moves;
        for (let axis = 0; axis < p.length; axis++)
          for (const sign of [-1, 1]) {
            const seq = base.slice();
            for (let k = l; k < h; k++) {
              seq[k] = base[k].slice();
              seq[k][axis] += sign * magnitude * speed;
            }
            test(seq);
          }
      }
    }
    return {
      ...best,
      choice: best.moves[0],
      period,
      steps,
      improvements: tries,
    };
  }
  return { solve, period, steps };
})();
if (typeof module !== "undefined") module.exports = PredictiveControl;

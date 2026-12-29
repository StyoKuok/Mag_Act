"use strict";
// Rounded solids in an idealized deep rectangular tank, in millimetres.
const Tank = (() => {
  const half = [22, 18, 16];
  function solid(type, x, y, z, w, h, d, travel = 0) {
    if (type === "Sphere") d = h = w;
    if (type === "Capsule") d = Math.min(w, h);
    const r = type === "Box" ? 0 : Math.min(w, h, d) / 2;
    return {
      type,
      x,
      y,
      z,
      w,
      h,
      d,
      travel,
      r,
      core: [w / 2 - r, h / 2 - r, d / 2 - r],
    };
  }
  function center(o, t) {
    return [o.x, o.y + o.travel * Math.sin(0.68 * t), o.z];
  }
  function gap(o, p, t) {
    const c = center(o, t),
      v = p.map((x, k) => Math.abs(x - c[k]) - o.core[k]);
    return (
      Math.hypot(...v.map((x) => Math.max(x, 0))) +
      Math.min(0, Math.max(...v)) -
      o.r
    );
  }
  function clear(m, p, t) {
    let d = Math.min(...half.map((h, k) => h - Math.abs(p[k])));
    for (const o of m.obs) d = Math.min(d, gap(o, p, t));
    return d;
  }
  // Split at crossings of the core's slab planes. On each interval the
  // squared distance from a ray to the core is a quadratic in travel.
  function hit(o, p, u, t, pad, limit) {
    const c = center(o, t),
      a = o.core,
      r = o.r + pad;
    const x = p.map((v, k) => v - c[k]);
    let near = 0,
      far = limit;
    for (let k = 0; k < 3; k++) {
      const b = a[k] + r;
      if (!u[k]) {
        if (Math.abs(x[k]) > b) return Infinity;
        continue;
      }
      const lo = (-b - x[k]) / u[k],
        hi = (b - x[k]) / u[k];
      near = Math.max(near, Math.min(lo, hi));
      far = Math.min(far, Math.max(lo, hi));
      if (far < near) return Infinity;
    }
    if (!r) return near;
    const cuts = [near, far];
    for (let k = 0; k < 3; k++)
      if (u[k] && a[k])
        for (const s of [-1, 1]) {
          const b = (s * a[k] - x[k]) / u[k];
          if (b > near && b < far) cuts.push(b);
        }
    cuts.sort((a, b) => a - b);
    for (let i = 1; i < cuts.length; i++) {
      const l = cuts[i - 1],
        h = cuts[i],
        m = (l + h) / 2;
      let A = 0,
        B = 0,
        C = -r * r;
      for (let k = 0; k < 3; k++) {
        const v = x[k] + m * u[k];
        if (Math.abs(v) <= a[k]) continue;
        const offset = x[k] - Math.sign(v) * a[k];
        A += u[k] * u[k];
        B += offset * u[k];
        C += offset * offset;
      }
      if (A * l * l + 2 * B * l + C <= 1e-10) return l;
      const disc = B * B - A * C;
      if (A && disc >= -1e-10) {
        const q = (-B - Math.sqrt(Math.max(0, disc))) / A;
        if (q >= l - 1e-10 && q <= h + 1e-10) return Math.max(l, q);
      }
    }
    return Infinity;
  }
  function edge(m, p, q, pad, t) {
    if (clear(m, q, t) <= pad || clear(m, p, t) <= pad) return false;
    const d = q.map((x, k) => x - p[k]),
      n = Math.hypot(...d);
    if (!n) return true;
    const u = d.map((x) => x / n);
    return m.obs.every((o) => hit(o, p, u, t, pad, n) > n);
  }
  // Equal-area directions, starting at the zenith cap. Azimuth follows yaw.
  function direction(i, n, yaw) {
    const z = 1 - (2 * i + 1) / n,
      r = Math.sqrt(1 - z * z),
      az = yaw + i * Math.PI * (3 - Math.sqrt(5));
    return [r * Math.cos(az), r * Math.sin(az), z];
  }
  function scan(m, p, yaw, t, n, range) {
    return Array.from({ length: n }, (_, i) => {
      const u = direction(i, n, yaw);
      let d = Math.min(
        range,
        ...u.map((v, k) =>
          v ? (Math.sign(v) * half[k] - p[k]) / v : Infinity,
        ),
      );
      for (const o of m.obs) d = Math.min(d, hit(o, p, u, t, 0, d));
      return Math.max(0, d);
    });
  }
  function scene(env, count, w, shape, seed, start, goal, pad, rng) {
    const m = { volume: true, env, seed, start, goal, obs: [] };
    const add = (...args) => m.obs.push(solid(...args));
    if (env === "3D Gates") {
      add("Box", -6, 0, -8, 2, 36, 16);
      add("Box", 6, 0, 8, 2, 36, 16);
    } else if (env === "3D Slalom") {
      add("Box", -6, -7, 0, 2, 22, 32);
      add("Box", 6, 0, 8, 2, 36, 16);
    } else {
      add("Sphere", 0, 0, 0, 8);
      add("Capsule", -7, 7, 4, 9, 4, 4);
      add("Sphere", 8, -7, -5, 5);
    }
    m.obs.length = Math.min(count, m.obs.length);
    for (let i = 0; i < 2000 && m.obs.length < count; i++) {
      const type =
        shape === "Mixed"
          ? ["Sphere", "Box", "Capsule"][Math.floor(rng() * 3)]
          : shape;
      const p = half.map((h) => (rng() * 2 - 1) * h);
      const o = solid(type, ...p, w, type === "Capsule" ? w * 0.5 : w, w);
      if (
        clear(m, p, 0) < Math.hypot(o.w, o.h, o.d) / 2 + 0.3 ||
        [start, goal].some((q) => gap(o, q, 0) < pad + 0.5)
      )
        continue;
      m.obs.push(o);
    }
    return m;
  }
  return { half, solid, center, gap, clear, edge, scan, scene, direction };
})();
if (typeof module !== "undefined") module.exports = Tank;

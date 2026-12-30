// Circular thin windings. Planar yaw or 3D rotation with scalar inertia.
const Lab = (() => {
  const N = 96,
    theta = Array.from({ length: N }, (_, i) => ((i + 0.5) * 2 * Math.PI) / N);
  const C = theta.map(Math.cos),
    S = theta.map(Math.sin);
  const fine = Array.from(
    { length: 1536 },
    (_, i) => ((i + 0.5) * 2 * Math.PI) / 1536,
  );
  const fineC = fine.map(Math.cos),
    fineS = fine.map(Math.sin);
  const dot = (a, b) => a.reduce((s, x, k) => s + x * b[k], 0);
  const cross = ([x, y, z], [u, v, w]) => [
    y * w - z * v,
    z * u - x * w,
    x * v - y * u,
  ];
  // Columns of the body-to-world rotation. Advance by a world-frame rotation.
  function rotate(p, r) {
    const h = Math.hypot(...r);
    if (!h) return p;
    const u = r.map((x) => x / h),
      v = cross(u, p),
      d = dot(u, p),
      c = Math.cos(h);
    return p.map((x, k) => c * x + Math.sin(h) * v[k] + (1 - c) * d * u[k]);
  }
  function create(params, individual = false) {
    const modes = params.modes || ["H", "H", "M"];
    const robot = params.robot || {
      length: 6,
      width: 3,
      height: 3,
      model: "direct",
      azimuth: 0,
      elevation: 0,
    };
    const scale = [robot.length / 6, robot.width / 3, robot.height / 3];
    const ratio = scale[0] * scale[1] * scale[2];
    const volume =
      (1e-9 * robot.length * robot.width * robot.height * (robot.fill ?? 1)) /
      100;
    const fixed =
      robot.model === "direct"
        ? params.moment_Am2 * ratio
        : robot.remanence * 1e3 * volume;
    const mass = params.mass_kg * ratio;
    const inertia =
      (params.inertia_z_kgm2 * ratio * (robot.length ** 2 + robot.width ** 2)) /
      45;
    const linear = params.drag_Ns_m * Math.cbrt(ratio);
    const rotational = params.drag_rot_Nms * ratio;
    // Coefficients refer to the body axes, independent of moment orientation.
    const [side = 1, normal = 1] = params.dragRatios ?? [];
    if (![side, normal].every((v) => Number.isFinite(v) && v > 0))
      throw Error("Drag ratios must be positive and finite.");
    const resistance = [linear, linear * side, linear * normal];
    function bodyAxes(s) {
      if (s.R) return s.R;
      const c = Math.cos(s.yaw),
        u = Math.sin(s.yaw);
      return [
        [c, u],
        [-u, c],
      ];
    }
    const world = (axes, values) =>
      values.map((_, j) =>
        axes.reduce((v, axis, i) => v + axis[j] * values[i], 0),
      );
    function dragForce(s) {
      const vel = s.R ? [s.vx, s.vy, s.vz] : [s.vx, s.vy];
      if (side === 1 && (!s.R || normal === 1))
        return vel.map((v) => -linear * v);
      const axes = bodyAxes(s);
      return world(
        axes,
        axes.map((axis, i) => -resistance[i] * dot(axis, vel)),
      );
    }
    // Integrate each principal direction exactly with force and orientation
    // held at the start of the substep, then return to lab coordinates.
    function translate(s, F, dt) {
      const axes = bodyAxes(s),
        keys = s.R ? ["x", "y", "z"] : ["x", "y"];
      const vel = keys.map((k) => s["v" + k]);
      const dv = [],
        dx = [];
      for (const [i, axis] of axes.entries()) {
        const c = resistance[i],
          tau = mass / c;
        const v = dot(axis, vel),
          terminal = dot(axis, F) / c;
        const change = (terminal - v) * -Math.expm1(-dt / tau);
        dv.push(change);
        dx.push(terminal * dt - tau * change);
      }
      const deltaV = world(axes, dv),
        deltaX = world(axes, dx);
      keys.forEach((k, i) => {
        s[k] += deltaX[i];
        s["v" + k] += deltaV[i];
      });
    }
    const limit = 0.001 * (23.91 - Math.hypot(robot.length, robot.width) / 2);
    const coils = [];
    for (let k = 0; k < 3; k++)
      for (const sign of [1, -1]) {
        if (modes[k] === "off") continue;
        const a = (k + 1) % 3,
          b = (k + 2) % 3;
        const R = params.radius_mm[k] * 0.001;
        const gain =
          ((1e-7 * params.turns[k] * 2 * Math.PI) / N) *
          R *
          (!individual && modes[k] === "M" ? sign : 1);
        coils.push({
          k,
          a,
          b,
          R,
          gain,
          slot: individual ? 2 * k + Number(sign < 0) : k,
          center: params.half_spacing_mm[k] * 0.001 * sign,
        });
      }
    function map(x, y, z = 0) {
      const p = [x, y, z],
        A = Array(individual ? 18 : 9).fill(0);
      for (const { k, a, b, R, gain, center, slot } of coils) {
        let X = p[k] - center,
          U = p[a],
          V = p[b],
          ax = 0,
          u = 0,
          v = 0;
        const near = Math.hypot(X, Math.hypot(U, V) - R) < 0.27 * R;
        const count = near ? fine.length : N,
          cos = near ? fineC : C,
          sin = near ? fineS : S;
        for (let i = 0; i < count; i++) {
          let c = cos[i],
            s = sin[i],
            du = U - R * c,
            dv = V - R * s,
            d2 = X * X + du * du + dv * dv;
          let m = (gain * (N / count)) / (d2 * Math.sqrt(d2));
          ax += m * (R - U * c - V * s);
          u += m * X * c;
          v += m * X * s;
        }
        A[3 * slot + k] += ax;
        A[3 * slot + a] += u;
        A[3 * slot + b] += v;
      }
      return A;
    }
    function expand(I) {
      return I.length === 6
        ? I
        : I.flatMap((v, k) => [v, modes[k] === "M" ? -v : v]);
    }
    function part(A, I, k) {
      if (!individual) return A.slice(3 * k, 3 * k + 3).map((v) => v * I[k]);
      const J = expand(I);
      return [0, 1, 2].map(
        (i) => A[6 * k + i] * J[2 * k] + A[6 * k + 3 + i] * J[2 * k + 1],
      );
    }
    function field(A, I) {
      const J = individual ? expand(I) : I;
      const v = [0, 0, 0];
      for (let j = 0; j < J.length; j++)
        for (let i = 0; i < 3; i++) v[i] += A[3 * j + i] * J[j];
      return v;
    }
    function observe(state, I, disturbance) {
      const { x, y, yaw, w } = state;
      const z = state.z ?? 0,
        A = map(x, y, z),
        B = field(A, I),
        h = 1e-5;
      // Local affine field B' = g B + b + H (r - r0). The same H enters
      // the force Jacobian and the field at all intermediate integration poses.
      if (disturbance) {
        const { gain, bias, gradient, origin } = disturbance;
        for (let k = 0; k < 3; k++) {
          B[k] = gain * B[k] + bias[k];
          if (gradient)
            B[k] +=
              gradient[3 * k] * (x - origin[0]) +
              gradient[3 * k + 1] * (y - origin[1]) +
              gradient[3 * k + 2] * (z - origin[2]);
        }
      }
      function diff(dx, dy, dz = 0) {
        const p = field(map(x + dx, y + dy, z + dz), I),
          q = field(map(x - dx, y - dy, z - dz), I);
        const axis = dx ? 0 : dy ? 1 : 2;
        return p.map(
          (val, i) =>
            ((disturbance?.gain ?? 1) * (val - q[i])) / (2 * h) +
            (disturbance?.gradient?.[3 * i + axis] ?? 0),
        );
      }
      const dx = diff(h, 0),
        dy = diff(0, h);
      const viscous = dragForce(state);
      const bearing = yaw + (robot.azimuth * Math.PI) / 180,
        pitch = (robot.elevation * Math.PI) / 180;
      let m =
        robot.model === "induced"
          ? B.map((b) => (b * volume * robot.chi) / (4e-7 * Math.PI))
          : [
              fixed * Math.cos(bearing) * Math.cos(pitch),
              fixed * Math.sin(bearing) * Math.cos(pitch),
              fixed * Math.sin(pitch),
            ];
      if (state.R) {
        if (robot.model !== "induced") {
          const phi = (robot.azimuth * Math.PI) / 180;
          const body = [
            Math.cos(phi) * Math.cos(pitch),
            Math.sin(phi) * Math.cos(pitch),
            Math.sin(pitch),
          ];
          m = body.map(
            (_, k) =>
              fixed *
              dot(
                body,
                state.R.map((r) => r[k]),
              ),
          );
        }
        const dz = diff(0, 0, h),
          F = [dx, dy, dz].map((col) => dot(col, m));
        const T = robot.model === "induced" ? [0, 0, 0] : cross(m, B);

        return {
          A,
          m,
          B,
          F,
          dx,
          dy,
          dz,
          T,
          tau: T[2],
          viscous,
          net: F.map((f, i) => f + viscous[i]),
        };
      }
      const F = [dx, dy].map((d) => d.reduce((s, x, i) => s + x * m[i], 0));
      const tau = robot.model === "induced" ? 0 : m[0] * B[1] - m[1] * B[0];
      return {
        A,
        m,
        B,
        F,
        tau,
        dx,
        dy,
        viscous,
        net: F.map((f, i) => f + viscous[i]),
        torque: tau - rotational * w,
      };
    }
    function step(state, I, dt = 0.005, disturbance) {
      const a = observe(state, I, disturbance),
        c = linear,
        drag = mass / c,
        decay = Math.exp(-dt / drag);
      const directional = side !== 1 || (state.R && normal !== 1);
      if (directional) translate(state, a.F, dt);
      if (state.R) {
        const relaxation = inertia / rotational;
        const rotation = state.omega.map((w, k) => {
          const terminal = a.T[k] / rotational;
          const change = (terminal - w) * -Math.expm1(-dt / relaxation);
          state.omega[k] += change;
          return dt * terminal - change * relaxation;
        });
        state.R = state.R.map((axis) => rotate(axis, rotation));
        state.yaw = Math.atan2(state.R[0][1], state.R[0][0]);
        state.w = state.omega[2];
      } else {
        const acc = a.torque / inertia;
        if ((dt * rotational) / inertia <= 1.5) {
          state.yaw += (state.w + 0.5 * acc * dt) * dt;
          state.w += dt * acc;
        } else {
          // Exactly integrate linear angular drag with frozen magnetic torque.
          const steady = a.tau / rotational,
            relax = inertia / rotational;
          const diff = (state.w - steady) * -Math.expm1(-dt / relax);
          state.yaw += steady * dt + diff * relax;
          state.w -= diff;
        }
      }
      if (directional) return;
      for (const [i, key] of (state.R
        ? ["x", "y", "z"]
        : ["x", "y"]
      ).entries()) {
        const v = state["v" + key],
          steady = a.F[i] / c;
        state[key] += dt * steady + drag * (1 - decay) * (v - steady);
        state["v" + key] = steady + decay * (v - steady);
      }
    }
    let m = map(0, 0);
    const gains = [
      field(m, [1, 0, 0])[0],
      field(m, [0, 1, 0])[1],
      field(map(1e-5, 0), [0, 0, 1])[0] / 1e-5,
    ];
    function script(t) {
      if (modes.join("") !== "HHM") {
        return modes.map((m, i) =>
          m === "off"
            ? 0
            : m === "M"
              ? [
                  0.48 * Math.cos(0.5 * t),
                  0.67 * Math.sin(0.76 * t),
                  -0.58 * Math.cos(0.56 * t),
                ][i]
              : [
                  0.44 * Math.cos(0.65 * t),
                  0.47 * Math.sin(0.65 * t),
                  0.31 * Math.cos(0.32 * t),
                ][i],
        );
      }
      function ramp(a, b) {
        let u = Math.min(1, Math.max(0, (t - a) / (b - a)));
        return u * u * (3 - 2 * u);
      }
      const q = ((45 * ramp(0.4, 2.1) + 88 * ramp(5.2, 7.4)) * Math.PI) / 180;
      const g =
        0.033 * ramp(2.65, 4.75) -
        0.015 * ramp(5.7, 7.6) -
        0.05 * ramp(8.25, 9.35) +
        0.032 * ramp(10.55, 11.65);
      return [
        (0.00088 * Math.cos(q)) / gains[0],
        (0.00088 * Math.sin(q)) / gains[1],
        g / gains[2],
      ];
    }
    return {
      map,
      field,
      part,
      expand,
      observe,
      step,
      script,
      gains,
      linear,
      resistance,
      dragForce,
      rotational,
      mass,
      inertia,
      limit,
      scale,
      volume,
    };
  }
  const initial = () => ({ x: 0, y: 0, yaw: 0, vx: 0, vy: 0, w: 0 });
  return { create, initial };
})();
if (typeof module !== "undefined") module.exports = Lab;

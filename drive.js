"use strict";
function createDrive() {
  let active = null,
    end = Infinity,
    programName = "",
    J = Array(6).fill(0),
    center = [];
  const names = ["X+", "X−", "Y+", "Y−", "Z+", "Z−"];
  function validate(row, n) {
    if (
      !Array.isArray(row) ||
      row.length !== n ||
      !Array.from(row).every(Number.isFinite)
    )
      throw Error("Expected " + n + " finite numbers.");
    return row;
  }
  function mix(common, difference) {
    validate(common, 3);
    validate(difference, 3);
    return common.flatMap((v, k) => [v + difference[k], v - difference[k]]);
  }
  function apply(row) {
    validate(row, 6);
    if (row.some((x) => Math.abs(x) > 2)) throw Error("Current outside ±2 A.");
    J = row.map((v, k) => (cfg.modes[k >> 1] === "off" ? 0 : v));
    J.forEach((v, k) => {
      if (document.activeElement !== $("j" + k))
        $("j" + k).value = v.toFixed(4);
    });
    dirty = true;
  }
  function command() {
    if (window.navigationLab?.enabled) return window.navigationLab.currents;
    return cfg.six ? J : I;
  }
  function winding() {
    return sim.expand(command());
  }
  function status(msg) {
    $("driveStatus").textContent = msg;
    $("stopProgram").hidden = !active;
  }
  function stop(msg = "Manual control") {
    if (active) play(false);
    active = null;
    end = Infinity;
    status(msg);
  }
  function snapshot() {
    const a = sim.observe(state, command());
    return {
      time_s: window.navigationLab?.enabled ? window.navigationLab.time : time,
      dt_s: 0.005,
      position_mm: [state.x, state.y, state.z].map((v) => v * 1000),
      velocity_mm_s: [state.vx, state.vy, state.vz].map((v) => v * 1000),
      body_axes: state.R
        ? state.R.map((v) => v.slice())
        : [
            [Math.cos(state.yaw), Math.sin(state.yaw), 0],
            [-Math.sin(state.yaw), Math.cos(state.yaw), 0],
            [0, 0, 1],
          ],
      omega_rad_s: state.omega?.slice() ?? [0, 0, state.w],
      field_T: a.B,
      moment_Am2: a.m,
      force_N: [a.F[0], a.F[1], a.F[2] ?? 0],
      torque_Nm: a.T ?? [0, 0, a.tau],
      current_A: winding().slice(),
      installed: cfg.modes.map((m) => m !== "off"),
      center_mT_A: center.slice(),
    };
  }
  function tick() {
    if (!active) return true;
    try {
      apply(active(snapshot()));
      if (time >= end - 1e-9) {
        stop(programName + " complete · final currents held");
        return false;
      }
      return true;
    } catch (e) {
      apply(Array(6).fill(0));
      stop("Stopped · " + e.message);
      return false;
    }
  }
  function sync() {
    if (active) stop("Program stopped after configuration change.");
    center = axes.map(
      (k) => sim.part(sim.map(0, 0, 0), [1, 1, 1, 1, 1, 1], k)[k] * 1000,
    );
    $("motion").value = cfg.xyz ? "xyz" : "xy";
    $("driveMode").value = cfg.six ? "six" : "pairs";
    $("independent").hidden = !cfg.six;
    $("controls").hidden = $("pairActions").hidden = !!cfg.six;
    if (cfg.six) apply(J);
    names.forEach(
      (_, k) => ($("j" + k).disabled = cfg.modes[k >> 1] === "off"),
    );
    status(
      cfg.six
        ? "Six independent currents · pair polarity bypassed"
        : "Three paired currents · polarity follows configuration",
    );
  }
  function switchTo(six, xyz, restart = false) {
    const resetPose = restart || !!cfg.xyz !== xyz;
    const initial = winding().slice();
    stop();
    cfg.six = six;
    cfg.xyz = xyz;
    if (six) J = initial;
    configure(cfg, resetPose, six ? I : [initial[0], initial[2], initial[4]]);
    if (xyz) dishMode(true);
  }
  function run(fn, until = Infinity, title = "Feedback controller") {
    if (typeof fn !== "function")
      throw TypeError("Expected a controller function.");
    switchTo(true, true, true);
    active = fn;
    end = until;
    programName = title;
    status(programName + " · 200 Hz simulation steps");
    play(true);
  }
  function parse(text) {
    const rows = text
      .trim()
      .split(/\r?\n/)
      .map((line) => {
        const values = line.split(",").map((s) => (s.trim() ? Number(s) : NaN));
        validate(values, 7);
        if (values.slice(1).some((x) => Math.abs(x) > 2))
          throw Error("Current outside ±2 A.");
        return values;
      });
    if (
      rows.length < 2 ||
      rows[0][0] !== 0 ||
      rows.some((r, i) => i && r[0] <= rows[i - 1][0])
    )
      throw Error("Use increasing times starting at 0 and at least two rows.");
    return rows;
  }
  function sequence(text) {
    const rows = parse(text);
    let k = 1;
    run(
      ({ time_s: t }) => {
        if (t < rows[k - 1][0]) k = 1;
        while (k < rows.length - 1 && t > rows[k][0]) k++;
        const a = rows[k - 1],
          b = rows[k],
          f = clamp((t - a[0]) / (b[0] - a[0]), 0, 1);
        return a.slice(1).map((v, j) => v + (b[j + 1] - v) * f);
      },
      rows[rows.length - 1][0],
      "Current sequence",
    );
  }
  function manual(row) {
    validate(row, 6);
    if (row.some((v) => Math.abs(v) > 2)) throw Error("Current outside ±2 A.");
    if (!cfg.six) switchTo(true, !!cfg.xyz);
    stop();
    apply(row);
  }
  function guarded(action) {
    return async () => {
      try {
        await action();
      } catch (e) {
        status(e.message);
      }
    };
  }
  names.forEach((name, k) => {
    const l = document.createElement("label"),
      input = document.createElement("input");
    l.style.color = colors[k >> 1];
    l.textContent = name + " · A";
    Object.assign(input, {
      id: "j" + k,
      type: "number",
      min: -2,
      max: 2,
      step: "any",
      required: true,
    });
    l.append(input);
    $("independent").append(l);
    input.onchange = () => {
      if (!input.reportValidity()) {
        input.value = J[k];
        return;
      }
      const row = J.slice();
      row[k] = input.valueAsNumber;
      manual(row);
    };
  });
  $("motion").onchange = (e) => switchTo(!!cfg.six, e.target.value === "xyz");
  $("driveMode").onchange = (e) =>
    switchTo(e.target.value === "six", !!cfg.xyz);
  $("sequence").value =
    "0,0,0,0,0,0,0\n1,0.45,0.15,0.3,0.1,0.2,0.05\n2,0.15,0.45,0.1,0.3,0.05,0.2\n3,0,0,0,0,0,0";
  $("runSequence").onclick = guarded(() => sequence($("sequence").value));
  $("saveSequence").onclick = guarded(() =>
    download(
      "currents.csv",
      parse($("sequence").value)
        .map((r) => r.join(","))
        .join("\n"),
    ),
  );
  $("copyCurrents").onclick = guarded(() => {
    const text = $("sequence").value.trim();
    const t = text ? Number(text.split("\n").pop().split(",")[0]) + 1 : 0;
    $("sequence").value =
      (text ? text + "\n" : "") +
      [t, ...winding().map((v) => v.toFixed(5))].join(",");
  });
  $("loadSequence").onclick = () => $("sequenceFile").click();
  $("sequenceFile").onchange = guarded(async () => {
    const file = $("sequenceFile").files[0];
    if (!file) return;
    $("sequenceFile").value = "";
    if (file.size > 4194304) throw Error("Use a CSV below 4 MiB.");
    const text = await file.text();
    parse(text);
    $("sequence").value = text.trim();
    status("Sequence loaded");
  });
  $("stopProgram").onclick = () => stop("Program stopped · currents held");
  $("runHook").onclick = () => run(userController);
  $("demo3").onclick = () => {
    const preset = configCopy();
    preset.moment_Am2 = 0.0004;
    Object.assign(preset.robot, {
      length: 3,
      width: 1.5,
      height: 1.5,
      elevation: 25,
    });
    configure(preset, true);
    run(userController, 12, "3D example · half-scale gripper");
  };
  function heightTrace() {
    const canvas = $("heightTrace");
    canvas.hidden = !cfg.xyz;
    if (!cfg.xyz) return;
    const w = (canvas.width = Math.max(
        600,
        Math.round(canvas.getBoundingClientRect().width * 2),
      )),
      h = (canvas.height = 210);
    const c = canvas.getContext("2d");
    const start = Math.max(0, time - 12),
      end = start + 12,
      x = (t) => 110 + ((w - 180) * (t - start)) / 12;
    const y = (z) => 90 - z * 39;
    for (const z of [-2, 0, 2]) {
      path(
        c,
        [
          [110, y(z)],
          [w - 70, y(z)],
        ],
        "#c7d5d9",
        2,
      );
      label(c, z + " mm", 92, y(z), 23, "#435b68", "right");
    }
    for (let t = 0; t <= 12; t += 3) {
      const v = start + t;
      label(c, v.toFixed(1) + " s", x(v), 191, 23, "#435b68");
    }
    const series = history
      .filter((row) => row[0] >= start)
      .map((row) => [x(row[0]), y(row[3])]);
    if (series.length > 1) path(c, series, mint, 5);
    dot(c, x(time), y(state.z * 1000), 7, mint);
    label(c, "Z", 35, 51, 26, mint);
  }
  function display(a) {
    heightTrace();
    const fmt = (v) => v.map((x) => x.toFixed(3)).join("   ");
    $("live").textContent =
      "Position (mm)   " +
      fmt([state.x * 1000, state.y * 1000, state.z * 1000]) +
      "     ·     Velocity (mm/s)   " +
      fmt([state.vx * 1000, state.vy * 1000, state.vz * 1000]) +
      "     ·     Force (µN)   " +
      fmt([a.F[0] * 1e6, a.F[1] * 1e6, (a.F[2] ?? 0) * 1e6]);
  }
  window.Microrobot = Object.freeze({
    mix,
    run,
    stop,
    sequence,
    read: snapshot,
    setCurrents: manual,
    play: () => play(true),
    pause: () => play(false),
  });
  return { command, winding, apply, sync, stop, tick, display, manual };
}

"use strict";
function createExperiments(editor) {
  const P = Planning,
    N = NavigationMotion;
  const colors = ["#116e9a", "#00796b", "#ad4b26"];
  const types = ["ideal", "magnetic", "flutter"],
    names = ["Ideal kinematics", "Nominal field", "Disturbed field"];
  const ids = [
    "raceSpeed",
    "raceLimit",
    "raceMoment",
    "raceDrag",
    "swing",
    "ripple",
    "flutterHz",
    "gradientNoise",
    "noiseSeed",
    "sideDrag",
    "normalDrag",
    "raceWidth",
  ];
  const base = [2.5, 2, 1, 1, 24, 30, 0.5, 6, 18, 1.5, 2, 8];
  const noiseInfo = {
    ou: [
      "Cutoff · Hz",
      "Ornstein–Uhlenbeck noise drifts back toward zero. Lower the cutoff for longer pushes in one direction.",
    ],
    ripple: [
      "Base · Hz",
      "Four waves with random phases, wandering frequencies and changing amplitudes produce irregular ripple.",
    ],
    white: [
      "Fixed · 200 Hz",
      "Independent Gaussian samples every 5 ms. Inertia and drag smooth most rapid changes.",
    ],
    walk: [
      "Diffusion · s⁻¹",
      "A random walk accumulates bias and reflects at twice the selected scale. Higher diffusion speeds up the drift.",
    ],
    burst: [
      "Events / s",
      "Random positive or negative pulses decay with a 0.25 s time constant. Each channel has its own pulse times.",
    ],
    periodic: [
      "Rate · Hz",
      "Gain and gradient oscillate at the selected frequency. Swing runs at 0.7× that rate. Set Gradient to zero for the original sine model.",
    ],
  };
  const hints = {
    custom:
      "Try a new planner or change one physical parameter. Edit map changes the shared scene.",
    narrow:
      "How narrow can the opening be before the bounding circle and margin block the route?",
    moving:
      "Compare fixed A*, DWA and MPC. Change the speed to alter the timing of the crossing.",
    wait: "Try a slower crossing. Space-time A* can wait or reroute while the local controllers have shorter horizons.",
    gates:
      "Rotate the tank and follow the climb and descent through both gates.",
    limited:
      "Raise the winding limit and compare travel time and cumulative current demand.",
    missing:
      "Restore the missing pair and compare guidance. Removed windings always receive zero current.",
    weak: "Increase the moment to see when the current limit stops dominating the motion.",
    drag: "Set Side / forward to 1 for identical magnetic runs. Try 1.5 or 2, then inspect transverse drag and clearance.",
    flutter:
      "Compare the orange trail with the green nominal trace. Try Gradient at 0 and 10 mT/m, then change the noise seed.",
  };
  const cards = colors.map((color, i) => {
    const el = document.createElement("div");
    el.style.setProperty("--lane", color);
    el.innerHTML =
      '<h3></h3><select aria-label="Planner ' +
      (i + 1) +
      '"></select><canvas width="960" height="960" aria-label="Navigation view ' +
      (i + 1) +
      '"></canvas><div class="laneStatus"></div><small></small><div class="laneDial"></div>';
    $("lanes").append(el);
    const sel = el.querySelector("select"),
      canvas = el.querySelector("canvas");
    for (const [key, name] of Object.entries(P.methods))
      sel.add(new Option(name, key));
    sel.value = ["astar", "dijkstra", "star"][i];
    sel.onchange = reset;
    return { el, sel, canvas, arena: createArena(canvas, true) };
  });
  for (const opt of $("layout").options)
    $("raceLayout").add(opt.cloneNode(true));
  for (const [key, name] of Object.entries(P.methods))
    $("raceMethod").add(new Option(name, key));
  let map,
    settings,
    models = [],
    epoch = 0,
    workers = [],
    ready = false,
    playing = false,
    phase = "search",
    progress = 0,
    accum = 0,
    step = 0,
    fast = false,
    byPlanner = false,
    byDrag = false,
    dirty = true;
  let az = -1.02,
    el = 0.54,
    zoom = 1,
    orbit = false,
    drag,
    lastSnapshot = "";
  const shared = () =>
    JSON.stringify([editor.getMap(), cfg, editor.settings()]);
  const current = () =>
    Math.max(0, ...models.map((m) => (m.run ? m.run.rows.length - 1 : 0)));
  const at = (m) => m.run?.rows[Math.min(step, m.run.rows.length - 1)];
  const finished = () => models.every((m) => !m.run || m.run.status || m.error);
  const stopped = (m) =>
    m.run && step >= m.run.rows.length - 1 && (m.run.status || m.error);
  function camera(flag) {
    orbit = flag;
    $("raceXY").classList.toggle("on", !flag);
    $("race3D").classList.toggle("on", flag);
    for (const c of cards) {
      c.arena.view(flag);
      c.arena.camera(az, el, zoom);
    }
    dirty = true;
  }
  for (const { canvas } of cards) {
    canvas.onpointerdown = (e) => {
      if (orbit) {
        drag = [e.clientX, e.clientY];
        canvas.setPointerCapture(e.pointerId);
      }
    };
    canvas.onpointermove = (e) => {
      if (!drag || !canvas.hasPointerCapture(e.pointerId)) return;
      az += (e.clientX - drag[0]) * 0.01;
      el = clamp(el + (e.clientY - drag[1]) * 0.01, 0.1, 1.55);
      drag = [e.clientX, e.clientY];
      camera(true);
    };
    canvas.onlostpointercapture = () => (drag = null);
    canvas.onwheel = (e) => {
      if (orbit) {
        e.preventDefault();
        zoom = clamp(zoom * Math.exp(-0.001 * e.deltaY), 0.6, 2.4);
        camera(true);
      }
    };
  }
  $("raceXY").onclick = () => camera(false);
  $("race3D").onclick = () => camera(true);
  function defaults() {
    ids.forEach((id, i) => ($(id).value = base[i]));
    $("noiseModel").value = "ou";
    $("dragModel").value = "isotropic";
    $("raceRemove").value = "";
    $("raceDrive").value = "magnetic";
  }
  function choose(env) {
    editor.layout(env);
    $("raceLayout").value = env;
    az = -1.02;
    el = 0.54;
    zoom = 1;
    camera(!!editor.getMap().volume);
  }
  function challenge() {
    const key = $("challenge").value;
    defaults();
    if (
      location.hash.startsWith("#experiments") &&
      location.protocol !== "file:"
    )
      window.history.replaceState(
        null,
        "",
        key === "custom" ? "#experiments" : "#experiments/" + key,
      );
    const env = {
      moving: "Crossing",
      wait: "Crossing",
      gates: "3D Gates",
      narrow: "Passage",
    }[key];
    if (key !== "custom") choose(env || "Dish");
    byPlanner = key === "moving" || key === "wait";
    $("raceMethod").value = key === "custom" ? $("method").value : "astar";
    cards.forEach(
      ({ sel }, i) =>
        (sel.value = (
          key === "wait"
            ? ["timed", "dwa", "mpc"]
            : byPlanner
              ? ["astar", "dwa", "mpc"]
              : ["astar", "dijkstra", "star"]
        )[i]),
    );
    if (key === "moving") $("raceSpeed").value = 3;
    if (key === "wait") $("raceSpeed").value = 2;
    if (key === "limited") $("raceLimit").value = 0.32;
    if (key === "weak") $("raceMoment").value = 0.2;
    if (key === "missing") $("raceRemove").value = "X";
    byDrag = key === "drag";
    if (key === "flutter") $("gradientNoise").value = 10;
    reset();
  }
  function open(example) {
    if (example && Object.hasOwn(hints, example)) {
      $("challenge").value = example;
      challenge();
      return;
    }
    if (example === "planners") {
      byDrag = false;
      byPlanner = true;
      defaults();
      $("challenge").value = "custom";
      cards.forEach(
        ({ sel }, i) => (sel.value = ["astar", "dijkstra", "star"][i]),
      );
      choose("Dish");
      reset();
      return;
    }
    if (shared() === lastSnapshot && ready) {
      dirty = true;
      return;
    }
    const m = editor.getMap();
    $("challenge").value = "custom";
    $("raceLayout").value = m.env;
    $("raceSpeed").value = editor.settings().speed;
    $("raceMethod").value = $("method").value;
    if (m.env === "Passage" && m.obs.length === 2)
      $("raceWidth").value =
        Math.abs(m.obs[0].y - m.obs[1].y) - (m.obs[0].h + m.obs[1].h) / 2;
    camera(!!m.volume);
    reset();
  }
  function controls() {
    $("planners").classList.toggle("on", byPlanner);
    $("executions").classList.toggle("on", !byPlanner && !byDrag);
    $("compareDrag").classList.toggle("on", byDrag);
    $("dragChoice").hidden = byDrag;
    const directional = byDrag || $("dragModel").value === "body";
    $("sideControl").hidden = !directional;
    $("normalControl").hidden = !directional || !map.volume;
    $("signals").classList.toggle("dragFirst", directional);
    $("perturb").hidden = byDrag;
    $("traceName").textContent = byDrag ? "Isotropic trace" : "Nominal trace";
    $("commonPlan").hidden = byPlanner;
    $("commonDrive").hidden = !byPlanner;
    $("ghostLabel").hidden = byPlanner;
    $("passageControl").hidden = map.env !== "Passage";
    $("nominalLabel").hidden = byPlanner;
    const inactive =
      byDrag || (byPlanner && $("raceDrive").value !== "flutter");
    const model = $("noiseModel").value;
    const [rateLabel, hint] = noiseInfo[model];
    $("rateLabel").textContent = rateLabel;
    $("flutterHz").hidden = model === "white";
    $("noiseHint").hidden = inactive;
    $("noiseHint").textContent = hint;
    $("perturb").classList.toggle("inactive", inactive);
    for (const id of [
      "swing",
      "ripple",
      "gradientNoise",
      "noiseModel",
      "noFlutter",
    ])
      $(id).disabled = inactive;
    $("flutterHz").disabled = inactive || model === "white";
    $("noiseSeed").disabled = $("resample").disabled =
      inactive || model === "periodic";
    names[1] = byDrag ? "Isotropic drag" : "Nominal field";
    names[2] = byDrag
      ? "Directional drag"
      : $("noiseModel").selectedOptions[0].textContent;
    $("raceHint").textContent = byDrag
      ? hints.drag
      : hints[$("challenge").value];
    for (const [i, c] of cards.entries()) {
      c.sel.hidden = !byPlanner;
      c.el.querySelector("h3").textContent = byPlanner
        ? "Planner " + (i + 1)
        : names[i];
      c.el.querySelector(".laneStatus").textContent = "Planning…";
      c.el.querySelector("small").textContent = "";
      c.el.querySelector(".laneDial").textContent = "";
      c.canvas.getContext("2d").clearRect(0, 0, 960, 960);
    }
  }
  function request(method) {
    const pad = settings.margin + settings.radius;
    const target = map,
      speed = settings.speed;
    const local = () => P.plan(target, method, pad, speed);
    if (location.protocol === "file:" || !window.Worker)
      return Promise.resolve(local());
    return new Promise((resolve) => {
      let worker;
      try {
        worker = new Worker("planner-worker.js");
      } catch {
        resolve(local());
        return;
      }
      workers.push(worker);
      worker.onmessage = (e) => {
        worker.terminate();
        resolve(e.data);
      };
      worker.onerror = (e) => {
        e.preventDefault();
        worker.terminate();
        resolve(local());
      };
      worker.postMessage({ map, method, pad, speed: settings.speed });
    });
  }
  function pause() {
    playing = fast = false;
    dirty = true;
  }
  async function reset() {
    if (
      location.hash.startsWith("#experiments/") &&
      $("challenge").value === "custom" &&
      location.protocol !== "file:" &&
      location.hash !== "#experiments/planners"
    )
      window.history.replaceState(null, "", "#experiments");
    const generation = ++epoch;
    pause();
    for (const w of workers) w.terminate();
    workers = [];
    ready = false;
    step = progress = accum = 0;
    phase = "search";
    map = structuredClone(editor.getMap());
    lastSnapshot = shared();
    controls();
    $("raceClock").textContent = "Planning…";
    $("raceTable").textContent = "";
    $("signalKey").textContent = "";
    for (const span of $("signals").querySelectorAll(".readings span"))
      span.textContent = "";
    $("raceNote").textContent = "";
    $("raceSeek").max = 0;
    for (const c of $("signals").querySelectorAll("canvas"))
      c.getContext("2d").clearRect(0, 0, c.width, c.height);
    for (const btn of $("raceMainControls").querySelectorAll("button"))
      btn.disabled = true;
    $("raceCSV").disabled = $("raceJSON").disabled = true;
    const [
      speed,
      limit,
      moment,
      drag,
      swing,
      ripple,
      hz,
      gradientNoise,
      noiseSeed,
      side,
      normal,
    ] = ids.map((id, i) => {
      const e = $(id),
        x = clamp(
          Number.isFinite(e.valueAsNumber) ? e.valueAsNumber : base[i],
          +e.min,
          +e.max,
        );
      e.value = id === "noiseSeed" ? Math.round(x) : x;
      return e.valueAsNumber;
    });
    settings = {
      ...editor.settings(),
      speed,
      limit,
      moment,
      drag,
      swing,
      ripple,
      hz,
      gradientNoise,
      noiseSeed,
      noiseModel: $("noiseModel").value,
      designDrag: sim.linear,
    };
    const device = structuredClone(cfg);
    const missing = "XYZ".indexOf($("raceRemove").value);
    if ($("raceRemove").value && missing >= 0) device.modes[missing] = "off";
    device.drag_Ns_m *= drag;
    device.drag_rot_Nms *= drag;
    device.moment_Am2 *= moment;
    device.robot.remanence *= moment;
    const directionDependent = byDrag || $("dragModel").value === "body";
    const ratios = [
      directionDependent ? side : 1,
      directionDependent && map.volume ? normal : 1,
    ];
    const coefficients = [1, ...ratios]
      .slice(0, map.volume ? 3 : 2)
      .map((x) => (x * drag * sim.linear * 1000).toFixed(3));
    $("dragCoefficients").textContent =
      (byDrag ? "Directional · " : "") +
      (map.volume ? "Forward / side / normal" : "Forward / side") +
      " · " +
      coefficients.join(" / ") +
      " mN·s/m";
    const methods = cards.map((c) =>
      byPlanner ? c.sel.value : $("raceMethod").value,
    );
    const unique = [...new Set(methods)];
    try {
      const plans = await Promise.all(unique.map(request));
      if (generation !== epoch) return;
      models = methods.map((method, i) => {
        const plan = plans[unique.indexOf(method)];
        const execution = byPlanner
          ? $("raceDrive").value
          : byDrag && i === 2
            ? "magnetic"
            : types[i];
        const dragRatios =
          execution === "ideal" || (byDrag && i === 1) ? [1, 1] : ratios;
        const trialDevice = { ...device, dragRatios };
        const options = {
          ...settings,
          method,
          execution,
          dragRatios,
        };
        const model = {
          plan,
          device: trialDevice,
          lane: i,
          options,
          error: plan.reason,
          run: null,
        };
        if (!plan.reason) {
          try {
            model.run = N.begin(
              Lab.create(trialDevice, true),
              trialDevice,
              map,
              plan.path,
              options,
            );
          } catch (e) {
            model.error = e.message;
          }
        }
        return model;
      });
      ready = true;
      for (const btn of $("raceMainControls").querySelectorAll("button"))
        btn.disabled = false;
      $("raceCSV").disabled = $("raceJSON").disabled = false;
      $("raceNote").textContent =
        (map.volume ? "XYZ" : "XY") +
        " · " +
        map.env +
        " · seed " +
        map.seed +
        " · " +
        map.obs.length +
        " obstacles · " +
        device.robot.length +
        " × " +
        device.robot.width +
        " × " +
        device.robot.height +
        " mm body · " +
        device.modes
          .map((m, i) => "XYZ"[i] + (m === "off" ? " off" : " on"))
          .join(" / ") +
        " · " +
        (byPlanner ? "Independent route searches" : "One shared route search");
      dirty = true;
    } catch (e) {
      if (generation === epoch) $("raceClock").textContent = e.message;
    }
  }
  $("challenge").onchange = challenge;
  $("raceLayout").onchange = () => {
    $("challenge").value = "custom";
    $("raceWidth").value = 8;
    choose($("raceLayout").value);
    reset();
  };
  function switchMode(planners, drag) {
    if (byDrag && !drag && $("challenge").value === "drag")
      $("challenge").value = "custom";
    byPlanner = planners;
    byDrag = drag;
    reset();
  }
  $("planners").onclick = () => switchMode(true, false);
  $("executions").onclick = () => switchMode(false, false);
  $("compareDrag").onclick = () => switchMode(false, true);
  $("dragCharts").onclick = () => {
    $("signals").classList.add("dragFirst");
    $("signalKey").scrollIntoView({ block: "start" });
  };
  $("noFlutter").onclick = () => {
    $("swing").value = $("ripple").value = $("gradientNoise").value = 0;
    reset();
  };
  $("resample").onclick = () => {
    $("noiseSeed").value =
      (+$("noiseSeed").value + 1 + Math.floor(Math.random() * 999999)) %
      1000000;
    reset();
  };
  $("defaultsRace").onclick = () => {
    defaults();
    $("challenge").value = "custom";
    if (map.env === "Passage") choose("Passage");
    reset();
  };
  for (const id of [
    ...ids,
    "dragModel",
    "noiseModel",
    "raceMethod",
    "raceDrive",
    "raceRemove",
  ])
    $(id).onchange = reset;
  $("raceWidth").onchange = () => {
    $("raceWidth").value = clamp(+$("raceWidth").value, 4, 20);
    if (map.obs.length < 2) choose("Passage");
    editor.resize(+$("raceWidth").value);
    reset();
  };
  for (const id of [
    "raceTrees",
    "raceRays",
    "raceForecast",
    "ghost",
    "nominalTrace",
  ])
    $(id).onchange = () => (dirty = true);
  function seek(i) {
    pause();
    phase = "motion";
    progress = 1;
    step = clamp(i, 0, current());
  }
  $("raceSeek").oninput = (e) => seek(+e.target.value);
  $("raceSkip").onclick = () => seek(0);
  $("raceReset").onclick = () => {
    seek(0);
    progress = 0;
    phase = "search";
    accum = 0;
  };
  $("raceBack").onclick = () => seek(step - 1);
  $("raceNext").onclick = () => {
    seek(step);
    advance(1);
  };
  $("raceFinish").onclick = () => {
    seek(current());
    playing = fast = true;
  };
  $("raceRun").onclick = () => {
    if (playing) pause();
    else {
      if (phase === "motion" && finished() && step === current())
        $("raceReset").click();
      playing = true;
    }
  };
  function advance(n) {
    const until = performance.now() + 21;
    const replay = Math.min(current() - step, n);
    step += replay;
    for (let j = replay; j < n && !finished(); j++) {
      for (const m of models) {
        if (!m.run || m.error || m.run.status) continue;
        try {
          m.run.advance();
        } catch (e) {
          m.error = e.message;
        }
      }
      step = current();
      if (performance.now() >= until) break;
    }
    if (finished() && step === current()) pause();
  }
  function tick(ms) {
    if (!playing) return;
    dirty = true;
    const dt = ms * +$("raceRate").value;
    if (phase === "search") {
      progress += dt / 4100;
      if (progress >= 1.25) {
        phase = "motion";
        progress = 1;
      }
    } else {
      accum += dt / (N.dt * 1000);
      advance(fast ? 12001 : Math.floor(accum));
      accum %= 1;
    }
  }

  const metrics = [
    ["Path length", "mm", (m) => (m.plan.path.length ? m.plan.length : null)],
    ["Search time", "ms", (m) => m.plan.ms],
    ["Expanded nodes", "", (m) => m.plan.expanded],
    ["Execution time", "s", (_, r) => r?.t],
    ["Distance traveled", "mm", (_, r) => r?.travelled],
    ["Minimum clearance", "mm", (_, r) => r?.minGap],
    ["Tracking error · RMS", "mm", (_, r) => r?.rms],
    ["Tracking error · peak", "mm", (_, r) => r?.maxError],
    [
      "Peak viscous drag",
      "µN",
      (_, r) => (r?.peakDrag == null ? null : r.peakDrag * 1e6),
    ],
    [
      "Peak transverse drag",
      "µN",
      (_, r) => (r?.peakTransverse == null ? null : r.peakTransverse * 1e6),
    ],
    [
      "Drag energy loss",
      "nJ",
      (_, r) => (r?.dragWork == null ? null : r.dragWork * 1e9),
    ],
    [
      "Offset from ideal",
      "mm",
      (m, r) =>
        byPlanner || !r || !models[0].run
          ? null
          : P.dist(
              r.p,
              models[0].run.rows[
                Math.min(
                  step,
                  m.run.rows.length - 1,
                  models[0].run.rows.length - 1,
                )
              ].p,
            ),
    ],
    [
      "Peak current",
      "A",
      (m, r) => (m.options.execution === "ideal" ? null : r?.peak),
    ],
    [
      "Integrated squared current",
      "A²·s",
      (m, r) => (m.options.execution === "ideal" ? null : r?.effort),
    ],
    [
      "Local updates",
      "",
      (m, r) => (["mpc", "dwa"].includes(m.options.method) ? r?.updates : null),
    ],
    [
      "Local planning time",
      "ms",
      (m, r) =>
        ["mpc", "dwa"].includes(m.options.method) ? r?.planningMs : null,
    ],
  ];
  const title = (m) =>
    byPlanner ? P.methods[m.options.method] : names[m.lane];
  const outcome = (m) =>
    m.error || stopped(m) || (phase === "search" ? "Ready" : "In progress");
  function table() {
    const head =
      "<thead><tr><th>Measure</th>" +
      models
        .map(
          (m, i) => '<th style="color:' + colors[i] + '">' + title(m) + "</th>",
        )
        .join("") +
      "</tr></thead>";
    const body = metrics
      .map(([label, unit, get]) => {
        return (
          "<tr><th>" +
          label +
          " <small>" +
          unit +
          "</small></th>" +
          models
            .map((m) => {
              const v = get(m, at(m));
              return (
                "<td>" + (v == null ? "—" : unit ? v.toFixed(3) : v) + "</td>"
              );
            })
            .join("") +
          "</tr>"
        );
      })
      .join("");
    $("raceTable").innerHTML =
      "<table>" + head + "<tbody>" + body + "</tbody></table>";
  }
  const plots = [
    ["Field strength · mT", (r) => Math.hypot(...r.B) * 1000, true],
    [
      "Field azimuth · °",
      (r) =>
        Math.hypot(r.B[0], r.B[1]) < 1e-12
          ? null
          : (Math.atan2(r.B[1], r.B[0]) * 180) / Math.PI,
      true,
    ],
    ["Tracking error · mm", (r) => r.error, false],
    ["Speed · mm/s", (r) => Math.hypot(...r.vel), false],
    ["Clearance · mm", (r) => r.clearance, false],
    ["Peak winding · A", (r) => Math.max(...r.amps.map(Math.abs)), true],
    ["Viscous drag · µN", (r) => r.dragMagnitude * 1e6, true],
    ["Transverse drag · µN", (r) => r.transverse * 1e6, true],
    ["Drag power loss · nW", (r) => r.dragPower * 1e9, true],
  ];
  for (const [title] of plots) {
    const pane = document.createElement("div");
    pane.innerHTML =
      "<b>" +
      title +
      '</b><canvas width="720" height="215" aria-label="' +
      title +
      '"></canvas>';
    $("signals").append(pane);
    const readout = document.createElement("div");
    readout.className = "readings";
    for (const color of colors) {
      const span = document.createElement("span");
      span.style.color = color;
      readout.append(span);
    }
    pane.append(readout);
    const canvas = pane.querySelector("canvas");
    const scrub = (e) => {
      if (!ready) return;
      const b = canvas.getBoundingClientRect();
      seek(
        Math.round(
          (current() * (((e.clientX - b.left) * 720) / b.width - 78)) / 614,
        ),
      );
    };
    canvas.onpointerdown = (e) => {
      canvas.setPointerCapture(e.pointerId);
      scrub(e);
    };
    canvas.onpointermove = (e) => {
      if (canvas.hasPointerCapture(e.pointerId)) scrub(e);
    };
  }
  function charts() {
    if (!$("signalKey").children.length) {
      $("signalKey").append(document.createElement("span"));
      models.forEach((m, i) => {
        const key = document.createElement("span");
        key.style.color = colors[i];
        key.textContent = (i === 1 ? "┄ " : "━ ") + title(m);
        $("signalKey").append(key);
      });
    }
    $("signalKey").firstChild.textContent =
      "Cursor · " + (step * N.dt).toFixed(3) + " s";
    const end = Math.max(1, current()),
      stride = Math.max(1, Math.ceil(end / 620));
    const x = (i) => 78 + (614 * i) / end;
    plots.forEach(([, get, mag], j) => {
      const c = $("signals")
        .children[j].querySelector("canvas")
        .getContext("2d");
      c.clearRect(0, 0, 720, 215);
      const readout = $("signals").children[j].querySelector(".readings");
      models.forEach((m, i) => {
        const r = at(m);
        const value =
          !r || (mag && m.options.execution === "ideal") ? null : get(r);
        readout.children[i].textContent =
          value == null
            ? ""
            : value.toFixed(3) + (step >= m.run.rows.length ? " (end)" : "");
      });
      let hi = 0.01,
        lo = 0;
      const samples = models.map((m) => {
        const seq = [];
        if (!m.run || (mag && m.options.execution === "ideal")) return seq;
        for (let i = 0; i < m.run.rows.length; i += stride) {
          let min = Infinity,
            max = -Infinity,
            l = i,
            h = i;
          for (let k = i; k < Math.min(i + stride, m.run.rows.length); k++) {
            const v = get(m.run.rows[k]);
            if (v == null) continue;
            if (v < min) {
              min = v;
              l = k;
            }
            if (v > max) {
              max = v;
              h = k;
            }
          }
          if (!Number.isFinite(min)) continue;
          hi = Math.max(hi, max);
          lo = Math.min(lo, min);
          seq.push(
            ...(l < h
              ? [
                  [l, min],
                  [h, max],
                ]
              : [
                  [h, max],
                  [l, min],
                ]),
          );
        }
        return seq;
      });
      const y = (v) => 166 - ((v - lo) * 142) / (hi - lo);
      for (const v of [hi, lo]) {
        label(c, v.toFixed(2), 68, y(v), 21, "#486171", "right");
        path(
          c,
          [
            [78, y(v)],
            [692, y(v)],
          ],
          "#c6d2d8",
          2,
        );
      }
      label(c, "0 s", 78, 194, 22, "#486171");
      label(
        c,
        (current() * N.dt).toFixed(2) + " s",
        692,
        194,
        22,
        "#486171",
        "right",
      );
      samples.forEach((seq, i) => {
        if (!seq.length) return;
        c.setLineDash(i === 1 ? [10, 4] : []);
        path(
          c,
          seq.map(([k, v]) => [x(k), y(v)]),
          colors[i],
          i === 1 ? 4 : 3,
        );
        c.setLineDash([]);
        const v = get(at(models[i]));
        if (v != null)
          dot(
            c,
            x(Math.min(step, models[i].run.rows.length - 1)),
            y(v),
            5,
            colors[i],
          );
      });
      path(
        c,
        [
          [x(step), 10],
          [x(step), 167],
        ],
        "#284359a0",
        2,
      );
    });
  }
  function draw() {
    const searching = phase === "search" && progress < 1;
    const count = current();
    $("raceSeek").max = count;
    $("raceSeek").value = step;
    $("raceRun").textContent = playing
      ? "Pause"
      : phase === "motion" && finished() && step === count
        ? "Replay"
        : "Run";
    $("raceClock").textContent = searching
      ? "Search · " + Math.floor(progress * 100) + "%"
      : phase === "search"
        ? "Route"
        : (N.dt * step).toFixed(3) + " s";
    const ghost =
      !byPlanner && $("ghost").checked
        ? models[0].run?.rows.map((r) => r.p)
        : null;
    for (let i = 0; i < 3; i++) {
      const m = models[i],
        card = cards[i],
        r = at(m),
        data = m.run?.rows;
      const n = Math.floor(Math.min(1, progress) * m.plan.events.length);
      if (n !== m.edges) {
        m.tree = P.treeAt(m.plan.events, n);
        m.edges = n;
      }
      card.arena.draw({
        map,
        route: m.plan,
        edges: n,
        tree: m.tree,
        highlight: [],
        preview: searching,
        ready: false,
        options: m.options,
        row: searching ? null : r,
        rows: data,
        index: data ? Math.min(step, data.length - 1) : 0,
        ranges:
          r && !searching && $("raceRays").checked
            ? P.scan(map, r.p, r.s.yaw, r.t, settings.beams, settings.range)
            : [],
        ghost:
          i && !searching && ghost
            ? ghost.slice(0, Math.min(step, data?.length - 1) + 1)
            : null,
        nominalTrace:
          i === 2 &&
          !byPlanner &&
          !searching &&
          $("nominalTrace").checked &&
          data
            ? models[1].run?.rows
                .slice(0, Math.min(step + 1, data.length))
                .map((row) => row.p)
            : null,
        trailColor: colors[i],
      });
      card.el.querySelector(".laneStatus").textContent =
        m.error ||
        (searching
          ? n + " / " + m.plan.events.length + " events"
          : stopped(m) || (playing ? "Moving" : step ? "Paused" : "Ready"));
      const actual = r && Math.hypot(...r.B) * 1000;
      const azimuth =
        actual > 1e-9 && Math.hypot(r.B[0], r.B[1]) > 1e-12
          ? ((Math.atan2(r.B[1], r.B[0]) * 180) / Math.PI).toFixed(1) + "°"
          : "—";
      const extra =
        r?.disturbance && actual > 1e-9
          ? " · Δθ " +
            ((r.disturbance.angle * 180) / Math.PI).toFixed(1) +
            "° · " +
            r.disturbance.gain.toFixed(2) +
            "×"
          : "";
      card.el.querySelector(".laneDial").textContent =
        !r || searching
          ? ""
          : m.options.execution === "ideal"
            ? "Speed " + Math.hypot(...r.vel).toFixed(2) + " mm/s"
            : byDrag
              ? "Drag " +
                (r.dragMagnitude * 1e6).toFixed(2) +
                " µN · transverse " +
                (r.transverse * 1e6).toFixed(2) +
                " µN"
              : "B azimuth " + azimuth + extra;
      if (r && !searching) {
        const offset = document.createElement("div");
        offset.textContent =
          "Off path " +
          r.error.toFixed(2) +
          " mm · peak " +
          r.maxError.toFixed(2) +
          " mm";
        card.el.querySelector(".laneDial").append(offset);
      }
      card.el.querySelector("small").textContent = searching
        ? P.methods[m.options.method] +
          " · " +
          (m.tree.parents.size + 1) +
          " nodes"
        : !r
          ? ""
          : r.t.toFixed(3) +
            " s · " +
            r.clearance.toFixed(2) +
            " mm gap" +
            (m.options.execution !== "ideal"
              ? " · " + actual.toFixed(3) + " mT"
              : "");
    }
    table();
    charts();
  }
  function frame(ms) {
    if (!ready) return;
    tick(ms);
    if (dirty) {
      draw();
      dirty = false;
    }
  }
  $("raceCSV").onclick = () => {
    const rows = [
      [
        "planner",
        "execution",
        "status",
        "sample_s",
        "noise_model",
        "noise_seed",
        "swing_deg",
        "ripple_pct",
        "gradient_mT_per_m",
        "rate_per_s",
        "drag_multiplier",
        "side_over_forward",
        "normal_over_forward",
        ...metrics.map(([label, unit]) => label + " " + unit),
      ],
    ];
    for (const m of models) {
      const r = at(m);
      rows.push([
        P.methods[m.options.method],
        m.options.execution,
        outcome(m),
        r?.t,
        ...(m.options.execution === "flutter"
          ? [
              settings.noiseModel,
              settings.noiseModel === "periodic" ? "" : settings.noiseSeed,
              settings.swing,
              settings.ripple,
              settings.gradientNoise,
              settings.noiseModel === "white" ? "" : settings.hz,
            ]
          : ["", "", "", "", "", ""]),
        ...(m.options.execution === "ideal"
          ? ["", "", ""]
          : [
              settings.drag,
              m.options.dragRatios[0],
              map.volume ? m.options.dragRatios[1] : "",
            ]),
        ...metrics.map(([, , get]) => get(m, r)),
      ]);
    }
    download("comparison.csv", rows.map((r) => r.join(",")).join("\n"));
  };
  $("raceJSON").onclick = () => {
    const data = {
      map,
      dt_s: N.dt,
      cursor_s: step * N.dt,
      device: models[0].device,
      comparison: byDrag ? "drag" : byPlanner ? "planners" : "execution",
      units:
        "Map mm, time s, velocity mm/s, B tesla, force N, winding currents A, squared current integral A² s, phase radians, swing degrees, ripple percent, gradientNoise mT/m, hz per second, disturbance angle radians, gradient T/m (row-major), origin m, bias tesla, viscous vector and transverse magnitude N, dragPower W, dragWork J, dragRatios side/forward and normal/forward",
      trials: models.map((m) => ({
        options: m.options,
        device: m.device,
        plan: m.plan,
        status: m.error || m.run?.status || "Incomplete",
        records: m.run?.rows.map(({ candidates, prediction, ...r }, i) => ({
          ...r,
          prediction: i % 20 === 0 ? prediction : undefined,
        })),
      })),
    };
    download("experiments.json", JSON.stringify(data));
  };
  return { open, pause, frame };
}

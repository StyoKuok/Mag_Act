"use strict";
window.navigationLab = (() => {
  const P = Planning,
    N = NavigationMotion,
    V = Tank,
    arena = createArena($("arena"));
  const names = ["X+", "X−", "Y+", "Y−", "Z+", "Z−"];
  const tabs = ["actTab", "navTab", "raceTab"];
  let racing = false;
  const experiments = createExperiments({
    getMap: () => map,
    settings,
    layout: (env) => {
      $("layout").value = env;
      preset();
    },
    resize: (gap) => {
      for (const [k, o] of map.obs.entries())
        if (k < 2)
          map.obs[k] = P.obstacle(
            "Box",
            0,
            (k ? 1 : -1) * (10 + gap / 4),
            4,
            20 - gap / 2,
          );
      select(null);
      plan();
    },
  });
  const exports = ["ampCSV", "navCSV", "scanCSV", "sessionJSON"];
  const zeros = [0, 0, 0, 0, 0, 0];
  let enabled = false,
    saved,
    map,
    route,
    options,
    run,
    index = 0,
    edges = 0,
    selected,
    tool = "move",
    drag;
  let phase = "idle",
    playing = false,
    last = 0,
    credit = 0,
    hold = 0,
    error = "",
    notice = "",
    loaded = "";
  const row = () => run?.rows[index];
  const number = (id, lo = -24, hi = 24) => {
    const el = $(id),
      v = el.valueAsNumber;
    const bounded = clamp(
      Number.isFinite(v) ? v : 0,
      el.min === "" ? lo : +el.min,
      el.max === "" ? hi : +el.max,
    );
    el.value = bounded;
    return bounded;
  };
  const radius = () =>
    Math.hypot(
      cfg.robot.length,
      cfg.robot.width,
      cfg.xyz ? cfg.robot.height : 0,
    ) / 2;
  const coord = (x) => x.map((u) => u.toFixed(2)).join(" · ");
  const mm = (x) => x.toFixed(2) + " mm";
  const pad = () => radius() + number("margin");
  function settings() {
    return {
      method: $("method").value,
      speed: number("speed"),
      radius: radius(),
      beams: +$("beams").value,
      range: number("range"),
      margin: number("margin"),
    };
  }
  for (const [key, name] of Object.entries(P.methods))
    $("method").add(new Option(name, key));
  function mode() {
    const [view, example] = location.hash.split("/");
    const stage = view === "#experiments";
    const active = stage || location.hash === "#navigation";
    for (const id of tabs) $(id).removeAttribute("aria-current");
    $(tabs[stage ? 2 : +active]).setAttribute("aria-current", "page");
    if (enabled === active && stage === racing && !stage) return;
    const switched = enabled !== active;
    racing = stage;
    playing = false;
    experiments.pause();
    $("navigation").classList.toggle("experiment", stage);
    $("race").hidden = !stage;
    $("fieldVolume").hidden = stage;
    enabled = active;
    document.body.classList.toggle("navigating", active);
    $("navigation").hidden = !active;
    if (switched && active) {
      saved = {
        cfg,
        sim,
        state,
        following: spatial.isFollowing(),
        layer: $("layer").value,
      };
      cfg = { ...structuredClone(cfg), six: true, xyz: !!map?.volume };
      sim = Lab.create(cfg, true);
      $("layer").value = "all";
      spatial.follow(true);
      geometry();
      if (!map) preset();
      else if (loaded !== JSON.stringify(cfg)) plan();
      else sync();
    } else if (!active) {
      playing = false;
      ({ cfg, sim, state } = saved);
      $("layer").value = saved.layer;
      spatial.follow(saved.following);
      geometry();
    }
    if (stage) experiments.open(example);
    last = 0;
    requestAnimationFrame(() => window.scrollTo(0, 0));
  }
  function endpoints() {
    for (const [id, key] of [
      ["s", "start"],
      ["g", "goal"],
    ])
      map[key].forEach((x, k) => ($(id + "xyz"[k]).value = +x.toFixed(2)));
  }
  function preset() {
    const env = $("layout").value;
    const vol = env.startsWith("3D");
    cfg.xyz = vol;
    $("navigation").classList.toggle("tank", vol);
    $("seed").value = env === "Square" ? 2 : 17;
    $("count").value =
      {
        Dish: 9,
        Square: 4,
        Maze: 2,
        Vessel: 5,
        Crossing: 1,
        Empty: 0,
        Passage: 2,
        "3D Rocks": 3,
      }[env] ?? 2;
    $("diameter").value = 4;
    $("shape").value = "Mixed";
    for (const id of ["shape", "objectType"]) {
      const opt = $(id).options[id === "shape" ? 1 : 0];
      opt.text = opt.value = vol ? "Sphere" : "Disk";
    }
    const start = vol
      ? [-16, 0, -4]
      : env === "Square"
        ? [-12, -6]
        : ["Dish", "Empty"].includes(env)
          ? [-16, -6]
          : [-16, 0];
    map = { start, goal: start.map((x) => -x) };
    arena.view(vol);
    $("scanLegend").textContent = vol
      ? "Fibonacci sphere · north to south · azimuth follows yaw"
      : "0° at the head · counterclockwise · 360°";
    setTool("move", false);
    generate();
  }
  function generate() {
    const n = Math.round(number("count"));
    $("seed").value = Math.round(number("seed"));
    map = P.scene(
      $("layout").value,
      n,
      number("diameter"),
      $("shape").value,
      +$("seed").value,
      map.start,
      map.goal,
      pad(),
    );
    select(null);
    plan(
      n === map.obs.length
        ? ""
        : "Placed " + map.obs.length + " of " + n + ". ",
    );
  }
  function select(o) {
    selected = o;
    $("objectEdit").hidden = !o;
    if (!o) return;
    $("objectType").value = o.type;
    for (const k of ["w", "h", "z", "d"])
      if (k in o) $("o" + k).value = +o[k].toFixed(3);
    $("travel").value = o.travel;
    $("oh").disabled = ["Disk", "Sphere"].includes(o.type);
    $("od").disabled = o.type !== "Box";
  }
  function remove() {
    map.obs = map.obs.filter((o) => o !== selected);
    select(null);
    plan();
  }
  function replace() {
    const type = $("objectType").value,
      { x, y } = selected;
    const w = number("ow"),
      h = number("oh"),
      travel = number("travel");
    const o = map.volume
      ? V.solid(type, x, y, number("oz"), w, h, number("od"), travel)
      : P.obstacle(type, x, y, w, h, travel);
    map.obs[map.obs.indexOf(selected)] = o;
    select(o);
    plan();
  }
  let tree,
    treeSource,
    treeStep,
    highlight = [],
    tracing = false;
  function traceMode(on) {
    tracing = on;
    highlight = [];
    $("branch").classList.toggle("on", on);
    $("arena").style.cursor = on ? "crosshair" : "grab";
  }
  function treeState() {
    if (treeSource !== route || treeStep !== edges) {
      tree = P.treeAt(route.events, edges);
      treeSource = route;
      treeStep = edges;
      highlight = [];
    }
    return tree;
  }
  function showTree() {
    preview(route.events.length);
    $("search").checked = true;
    traceMode(false);
  }
  $("fullTree").onclick = showTree;
  $("branch").onclick = () => {
    if (tracing) return traceMode(false);
    if (!edges) showTree();
    playing = false;
    $("search").checked = true;
    traceMode(true);
  };
  $("treeFile").onclick = () => {
    const current = treeState();
    download(
      "search-tree.json",
      JSON.stringify({
        units: "mm",
        map,
        options,
        root: map.start,
        eventFormat:
          options.method === "timed"
            ? ["parent", "child", "operation", "fromTick", "toTick"]
            : ["parent", "child", "operation"],
        interval: route.interval,
        events: route.events.slice(0, edges),
        parents: [...current.parents.values()],
        roadmap: current.roadmap,
        branchToStart: highlight,
        solution: edges === route.events.length ? route.path : [],
      }),
    );
  };
  function plan(message = "") {
    traceMode(false);
    notice = message;
    error = "";
    run = null;
    playing = false;
    index = credit = 0;
    phase = "idle";
    loaded = JSON.stringify(cfg);
    options = settings();
    $("roadToggle").hidden = options.method !== "prm";
    endpoints();
    $("count").value = map.obs.length;
    $("comparison").hidden = true;
    $("mapTitle").textContent = map.env;
    $("geometryNote").textContent =
      (map.volume
        ? "Tank · 44 × 36 × 32 mm"
        : map.square
          ? "Square · 33.6 × 33.6 mm"
          : "Dish · radius 23.91 mm") +
      " · " +
      map.obs.length +
      " objects. The bounding " +
      (map.volume ? "sphere" : "circle") +
      " has radius " +
      mm(options.radius) +
      ". Planning adds " +
      mm(options.margin) +
      " clearance.";
    route = P.plan(map, options.method, pad(), options.speed);
    edges = 0;
    $("edges").max = route.events.length;
    if (route.path.length) {
      try {
        run = N.begin(sim, cfg, map, route.path, options);
      } catch (e) {
        error = e.message;
      }
    } else error = route.reason;
    sync();
  }
  function sync() {
    state = row()?.s ?? {
      x: map.start[0] / 1000,
      y: map.start[1] / 1000,
      z: (map.start[2] || 0) / 1000,
      yaw: 0,
      vx: 0,
      vy: 0,
      vz: 0,
      w: 0,
    };
    $("seek").max = (run?.rows.length || 1) - 1;
    $("seek").value = index;
    $("edges").value = edges;
    $("edgeCount").textContent = edges + " / " + route.events.length;
    const snapshot = treeState();
    const extra = highlight.length
      ? " · " +
        (highlight.length - 1) +
        " hops · " +
        mm(P.length(highlight)) +
        " to start"
      : tracing
        ? " · Select a node on the map"
        : "";
    $("treeInfo").textContent =
      snapshot.parents.size +
      1 +
      " nodes · " +
      snapshot.replaced.length +
      " replaced" +
      (snapshot.roadmap.length
        ? " · " + snapshot.roadmap.length + " roadmap links"
        : "") +
      extra;
    for (const id of ["fullTree", "treeFile", "branch"])
      $(id).disabled = !route.events.length;
    $("runNav").textContent = playing
      ? "Pause"
      : phase === "search"
        ? "Resume"
        : phase === "idle"
          ? "Run"
          : ended()
            ? "Replay"
            : "Run";
    $("runNav").disabled = (!run && !route.events.length) || !!(run && error);
    for (const id of [
      ...exports,
      "stepNav",
      "backNav",
      "finish",
      "rewind",
      "seek",
    ])
      $(id).disabled = !run || !!error;
    for (const id of ["animate", "oneEdge", "edges"])
      $(id).disabled = !route.events.length;
    const status =
      phase === "search"
        ? (edges === route.events.length ? "Full tree · " : "Exploring · ") +
          P.methods[options.method]
        : error ||
          (ended()
            ? run.status
            : phase === "route"
              ? "Selected route"
              : phase === "fast"
                ? "Computing"
                : playing
                  ? "Moving"
                  : index
                    ? "Paused"
                    : phase === "idle"
                      ? "Ready · Run to explore"
                      : "Route ready");
    $("navStatus").textContent =
      notice +
      status +
      (phase === "search" || phase === "idle" || !run
        ? ""
        : " · " +
          P.methods[options.method] +
          " · " +
          mm(route.length) +
          " planned");
    $("navStatus").classList.toggle(
      "warn",
      !!error || !!(ended() && run.status !== "Goal reached"),
    );
  }
  function ended() {
    return !!run?.status && index === run.rows.length - 1;
  }
  function seek(i) {
    playing = false;
    phase = "motion";
    traceMode(false);
    edges = route.events.length;
    index = clamp(i, 0, (run?.rows.length || 1) - 1);
    sync();
  }
  function preview(i, auto = false) {
    phase = "search";
    traceMode(false);
    playing = auto;
    credit = 0;
    index = 0;
    edges = clamp(i, 0, route.events.length);
    sync();
  }
  function step(n) {
    if (!run) return;
    try {
      const stop = index + n,
        until = performance.now() + 22;
      while (run.rows.length <= stop && !run.status) {
        run.advance();
        if (performance.now() >= until) break;
      }
      index = Math.min(stop, run.rows.length - 1);
      if (ended()) {
        playing = false;
        phase = "motion";
      }
    } catch (e) {
      error = e.message;
      playing = false;
      phase = "motion";
    }
  }
  function tick(ms) {
    if (!playing) return;
    const dt = ms * +$("rate").value;
    if (phase === "search") {
      credit += dt * Math.max(0.02, route.events.length / 3600);
      edges = Math.min(route.events.length, edges + Math.floor(credit));
      credit %= 1;
      if (edges >= route.events.length) {
        phase = "route";
        hold = 1250;
        credit = 0;
        if (!run) playing = false;
      }
    } else if (phase === "route") {
      hold -= dt;
      if (hold <= 0) phase = "motion";
    } else if (phase === "fast") step(12001);
    else {
      credit += dt / (1000 * N.dt);
      step(Math.floor(credit));
      credit %= 1;
    }
  }
  $("layout").onchange = preset;
  $("generate").onclick = generate;
  $("plan").onclick = () => {
    plan();
    if (route.events.length) preview(0, true);
  };
  $("runNav").onclick = () => {
    traceMode(false);
    if (playing) {
      playing = false;
      if (phase === "fast") phase = "motion";
    } else if (phase === "idle" || ended() || (!run && phase !== "search"))
      preview(0, true);
    else playing = true;
    sync();
  };
  $("animate").onclick = () => preview(0, true);
  $("oneEdge").onclick = () =>
    preview(edges === route.events.length ? 1 : edges + 1);
  $("skip").onclick = () => {
    seek(0);
    $("showPlan").checked = true;
  };
  $("edges").oninput = (e) => preview(+e.target.value);
  $("rewind").onclick = () => {
    seek(0);
    phase = "idle";
    edges = 0;
    sync();
  };
  $("finish").onclick = () => {
    traceMode(false);
    phase = "fast";
    playing = true;
    edges = route.events.length;
    sync();
  };
  $("seek").oninput = (e) => seek(+e.target.value);
  $("backNav").onclick = () => seek(index - 1);
  $("stepNav").onclick = () => {
    seek(index);
    step(1);
    sync();
  };
  $("clearMap").onclick = () => {
    map.obs = [];
    select(null);
    plan();
  };
  $("removeObject").onclick = remove;
  for (const id of ["ow", "oh", "oz", "od", "travel", "objectType"])
    $(id).onchange = replace;
  for (const id of ["method", "speed", "margin", "beams", "range"])
    $(id).onchange = () => plan();
  for (const id of ["sx", "sy", "sz", "gx", "gy", "gz"])
    $(id).onchange = () => {
      map[id[0] === "s" ? "start" : "goal"]["xyz".indexOf(id[1])] = number(id);
      plan();
    };
  function setTool(value, xy = true) {
    traceMode(false);
    tool = value;
    if (xy) arena.view(false);
    for (const k of ["move", "start", "goal", "add", "erase"])
      $(k + "Tool").classList.toggle("on", k === tool);
  }
  for (const k of ["move", "start", "goal", "add", "erase"])
    $(k + "Tool").onclick = () => setTool(k);
  $("overhead").onclick = () => arena.view(false);
  $("oblique").onclick = () => arena.view(true);
  function place(key, p) {
    map[key].splice(0, 2, ...p.map((x) => +x.toFixed(1)));
    endpoints();
  }
  function nearest(p) {
    const t = row()?.t || 0;
    return map.obs
      .slice()
      .reverse()
      .find(
        (o) =>
          P.gap(
            map.volume ? { ...o, a: o.w / 2 - o.r, b: o.h / 2 - o.r } : o,
            p,
            t,
          ) < 0.5,
      );
  }
  $("arena").onpointerdown = (e) => {
    if (tracing) {
      const s = treeState();
      let node = arena.pick(e, s);
      highlight = [];
      while (node && highlight.length <= s.parents.size) {
        highlight.push(node);
        if (options.method === "timed") {
          // Each sampled position may occur in several time layers.
          const edge = Array.from(s.parents.values()).find(
            (link) => link[1] === node,
          );
          node = edge?.[0];
        } else node = s.parents.get(node.join())?.[0];
      }
      return;
    }
    e.currentTarget.setPointerCapture(e.pointerId);
    if (arena.orbit) {
      drag = { orbit: true, x: e.clientX, y: e.clientY };
      return;
    }
    playing = false;
    const p = arena.point(e),
      o = nearest(p);
    if (tool === "start" || tool === "goal") {
      place(tool, p);
      setTool("move");
      plan();
      return;
    }
    if (tool === "erase") {
      if (o) {
        select(o);
        remove();
      }
      return;
    }
    if (tool === "add") {
      if (map.obs.length >= 40) {
        notice = "Maximum 40 objects. ";
        sync();
        return;
      }
      const shape = $("shape").value,
        w = number("diameter");
      const type = shape === "Mixed" ? (map.volume ? "Sphere" : "Disk") : shape;
      const h = type === "Capsule" ? 0.53 * w : type === "Box" ? 0.8 * w : w;
      const item = map.volume
        ? V.solid(type, ...p, 0, w, h, w)
        : P.obstacle(type, ...p, w, h);
      map.obs.push(item);
      select(item);
      plan();
      return;
    }
    const key = ["start", "goal"].find(
      (k) => P.dist(p, map[k].slice(0, 2)) < 1.75,
    );
    select(key ? null : o);
    if (key || o)
      drag = { key, o, p, from: key ? map[key].slice() : [o.x, o.y] };
  };
  $("arena").onpointermove = (e) => {
    if (!drag) return;
    if (drag.orbit) {
      arena.rotate(e.clientX - drag.x, e.clientY - drag.y);
      drag.x = e.clientX;
      drag.y = e.clientY;
      return;
    }
    const p = arena.point(e).map((x, k) => drag.from[k] + x - drag.p[k]);
    if (!drag.moved) {
      drag.moved = true;
      run = null;
      route = { events: [], path: [] };
      index = edges = 0;
      phase = "idle";
      error = "Release to replan.";
    }
    if (drag.key) place(drag.key, p);
    else [drag.o.x, drag.o.y] = p;
  };
  $("seed").onchange = () => {
    map.seed = Math.round(number("seed"));
    $("seed").value = map.seed;
    plan();
  };
  $("arena").onlostpointercapture = () => {
    if (drag?.moved) plan();
    drag = null;
  };
  $("compare").onclick = () => {
    playing = false;
    const panel = $("comparison");
    panel.hidden = false;
    panel.innerHTML =
      "<h2>Initial route comparison</h2><p>Same geometry and clearance. Times measure a single search in this browser. DWA and MPC share the A* global route. Event counts include roadmap construction and rewiring where applicable.</p>";
    const table = document.createElement("table");
    table.innerHTML =
      "<thead><tr><th>Method</th><th>Length</th><th>Events</th><th>Time</th></tr></thead>";
    for (const [key, name] of Object.entries(P.methods)) {
      const r = P.plan(map, key, pad(), options.speed);
      const tr = table.insertRow();
      const btn = document.createElement("button");
      btn.textContent = name;
      btn.onclick = () => {
        $("method").value = key;
        plan();
        if (route.events.length) preview(0, true);
        $("arena").scrollIntoView({ block: "center" });
      };
      tr.insertCell().append(btn);
      for (const text of [
        r.path.length ? mm(r.length) : "No route",
        r.events.length,
        r.ms == null ? "—" : r.ms.toFixed(2) + " ms",
      ])
        tr.insertCell().textContent = text;
    }
    panel.append(table);
    panel.scrollIntoView({ block: "nearest" });
  };

  const charts = [
    ["Winding current · A", (r) => r.amps, 6],
    ["Magnetic field · mT", (r) => r.B.map((x) => 1000 * x), 3],
    ["Magnetic force · µN", (r) => r.F.map((x) => 1e6 * x), 3],
  ];
  for (const [name, get, n] of charts) {
    const el = document.createElement("div");
    el.innerHTML =
      "<h3>" +
      name +
      "</h3>" +
      colors
        .map(
          (c, k) =>
            '<span style="color:' +
            c +
            '">' +
            (n === 6 ? names[2 * k] + " / " + names[2 * k + 1] : "XYZ"[k]) +
            "</span>",
        )
        .join(" &nbsp; ");
    const canvas = document.createElement("canvas");
    canvas.width = 760;
    canvas.height = 305;
    canvas.ariaLabel = name;
    el.append(canvas);
    $("charts").append(el);
    const scrub = (e) => {
      if (!run) return;
      const b = canvas.getBoundingClientRect();
      seek(
        Math.round(
          ((((e.clientX - b.left) * 760) / b.width - 94) / 644) *
            (run.rows.length - 1),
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
  function historyPlots() {
    const data = run?.rows || [],
      end = Math.max(1, data.length - 1);
    charts.forEach(([, get, n], j) => {
      const c = $("charts").querySelectorAll("canvas")[j].getContext("2d");
      c.clearRect(0, 0, 760, 305);
      const values = data.map(get);
      let max = 1e-5;
      for (const series of values)
        for (const v of series) max = Math.max(max, Math.abs(v));
      const x = (i) => 94 + (644 * i) / end,
        y = (v) => 132 - (v / max) * 108;
      for (const v of [max, 0, -max]) {
        path(
          c,
          [
            [94, y(v)],
            [738, y(v)],
          ],
          "#c8d6dd",
          2,
        );
        label(c, v ? +v.toPrecision(3) : 0, 85, y(v), 22, "#425e70", "right");
      }
      label(c, "0 s", 94, 272, 23, "#425e70");
      label(
        c,
        (data.at(-1)?.t || 0).toFixed(3) + " s",
        738,
        272,
        23,
        "#425e70",
        "right",
      );
      for (let k = 0; k < (values[0]?.length || 0); k++) {
        const color = colors[n === 6 ? k >> 1 : k];
        c.setLineDash(n === 6 && k % 2 ? [8, 6] : []);
        c.strokeStyle = color;
        c.lineWidth = 2.6;
        c.beginPath();
        // Keep both extrema in each pixel column, even for short current pulses.
        const stride = Math.max(1, Math.ceil(data.length / 644));
        for (let i = 0; i < data.length; i += stride) {
          let lo = i,
            hi = i;
          for (let a = i + 1; a < Math.min(data.length, i + stride); a++) {
            if (values[a][k] < values[lo][k]) lo = a;
            if (values[a][k] > values[hi][k]) hi = a;
          }
          for (const a of lo < hi ? [lo, hi] : [hi, lo])
            c.lineTo(x(a), y(values[a][k]));
        }
        c.stroke();
        c.setLineDash([]);
        dot(c, x(index), y(values[index][k]), 5, color);
      }
      path(
        c,
        [
          [x(index), 10],
          [x(index), 250],
        ],
        "#223545aa",
        2,
      );
    });
  }
  function instruments(r, ranges) {
    $("stamp").textContent = r ? r.t.toFixed(3) + " s" : "—";
    const steps = r ? run.rows.length : 0;
    $("metrics").innerHTML = [
      [(map.volume ? "XYZ" : "XY") + " · mm", r ? coord(r.p) : "—"],
      ["Travel", r ? mm(r.travelled) : "—"],
      ["To goal", r ? mm(P.dist(r.p, map.goal)) : "—"],
      ["Gap", r ? mm(r.clearance) : "—"],
      ["Min. gap", r ? mm(r.minGap) : "—"],
      ["Speed · mm/s", r ? Math.hypot(...r.vel).toFixed(2) : "—"],
      ["Sample", r ? index + 1 + " / " + steps : "—"],
      ["Force · µN", r ? coord(r.F.map((x) => x * 1e6)) : "—"],
    ]
      .map(
        ([key, v], i) =>
          '<div class="' +
          (i === 0 || i === 7 ? "wide" : "") +
          '"><small>' +
          key +
          "</small><b>" +
          v +
          "</b></div>",
      )
      .join("");
    $("amperes").innerHTML = names
      .map((name, i) => {
        const a = r?.amps[i] || 0,
          col = colors[i >> 1];
        return (
          '<div style="color:' +
          col +
          '"><b>' +
          name +
          '</b><i><b style="background:' +
          col +
          ";left:" +
          Math.min(50, 50 + 25 * a) +
          "%;width:" +
          Math.abs(25 * a) +
          '%"></b></i><span>' +
          (r ? a.toFixed(4) : "—") +
          "</span></div>"
        );
      })
      .join("");
    const B = r ? [...N.inspect(sim, r.s, r.amps).parts, r.B] : [];
    $("navB").innerHTML = B.map(
      (v, j) =>
        '<tr style="color:' +
        (colors[j] || mint) +
        '"><th>' +
        ("XYZ"[j] || "Net") +
        "</th>" +
        v.map((x) => "<td>" + (1000 * x).toFixed(4) + "</td>").join("") +
        "</tr>",
    ).join("");
    $("nearest").textContent = r ? mm(Math.min(...ranges)) + " min" : "—";
    const c = $("scanPlot").getContext("2d");
    c.clearRect(0, 0, 600, 152);
    ranges.forEach((d, i) => {
      const w = 600 / ranges.length,
        h = (144 * d) / options.range;
      c.fillStyle = d < options.range ? "#138276" : "#b9cfd6";
      c.fillRect(i * w, 152 - h, Math.max(1, w - 0.9), h);
    });
    historyPlots();
  }
  const scan = (r) =>
    P.scan(map, r.p, r.s.yaw, r.t, options.beams, options.range);
  const stamp = (r) => r.t.toFixed(3);
  const axesFor = (prefix) => ["x", "y", "z"].map((k) => prefix + k);
  $("ampCSV").onclick = () =>
    download(
      "currents.csv",
      run.rows.map((r) => [stamp(r), ...r.amps].join(",")).join("\n"),
    );
  $("scanCSV").onclick = () => {
    const header = [
      "time_s",
      "yaw_rad",
      ...Array.from({ length: options.beams }, (_, i) => "beam_" + i + "_mm"),
    ];
    download(
      "ranges.csv",
      [
        header.join(","),
        ...run.rows.map((r) =>
          [stamp(r), r.s.yaw, ...scan(r).map((v) => v.toFixed(6))].join(","),
        ),
      ].join("\n"),
    );
  };
  $("navCSV").onclick = () => {
    const header = [
      "time_s",
      "x_mm",
      "y_mm",
      "z_mm",
      "yaw_rad",
      "vx_mm_s",
      "vy_mm_s",
      "vz_mm_s",
      "cmd_x_mm_s",
      "cmd_y_mm_s",
      "cmd_z_mm_s",
      "gap_mm",
      "travel_mm",
      ...names.map((s) => s[0] + (s[1] === "+" ? "plus" : "minus") + "_A"),
      ...axesFor("B").map((k) => k + "_T"),
      ...["X", "Y", "Z"].flatMap((a) => axesFor(a + "_B").map((k) => k + "_T")),
      ...axesFor("B").flatMap((a) =>
        axesFor("d" + a + "_d").map((k) => k + "_T_m"),
      ),
      ...axesFor("m").map((k) => k + "_Am2"),
      "Fx_N",
      "Fy_N",
      "Fz_N",
      "Tx_Nm",
      "Ty_Nm",
      "Tz_Nm",
    ];
    const xyz = (p) => [p[0], p[1], p[2] ?? 0];
    const lines = run.rows.map((r) => {
      const a = N.inspect(sim, r.s, r.amps);
      return [
        stamp(r),
        ...xyz(r.p),
        r.s.yaw,
        ...xyz(r.vel),
        ...xyz(r.cmd),
        r.clearance,
        r.travelled,
        ...r.amps,
        ...r.B,
        ...a.parts.flat(),
        ...a.G,
        ...a.m,
        ...xyz(r.F),
        ...(a.T || [0, 0, r.tau]),
      ].join(",");
    });
    download("telemetry.csv", [header.join(","), ...lines].join("\n"));
  };
  $("sessionJSON").onclick = () =>
    download(
      "navigation.json",
      JSON.stringify({
        units:
          "Map and travel in mm, velocity in mm/s, state in SI, B in T, F in N, time in s, angles in radians, winding currents in A",
        dt: N.dt,
        windings: names,
        map,
        options,
        configuration: cfg,
        path: route.path,
        waypoints: run.route,
        search: route.events,
        interval: route.interval,
        rays: map.volume
          ? "z = 1 - (2i+1)/n, azimuth = yaw + i*pi*(3-sqrt(5))"
          : "azimuth = yaw + 2*pi*i/n",
        outcome: run.status || "Incomplete",
        samples: run.rows.map(({ candidates, ...rest }) => rest),
      }),
    );
  let shown = null,
    shownLength;
  function frame(now) {
    const ms = now - last;
    if (ms < 30) return;
    last = now;
    if (racing) {
      experiments.frame(Math.min(ms, 90));
      return;
    }
    tick(Math.min(90, ms));
    sync();
    const r = phase === "search" ? null : row(),
      ranges = r ? scan(r) : [];
    arena.draw({
      map,
      route,
      edges,
      tree,
      highlight,
      preview: phase === "search",
      ready: phase === "idle",
      selected,
      options,
      row: r,
      rows: run?.rows,
      index,
      ranges,
    });
    if (shown !== r || shownLength !== run?.rows.length) {
      instruments(r, ranges);
      shown = r;
      shownLength = run?.rows.length;
    }
    spatial.draw(now);
  }
  window.addEventListener("hashchange", mode);
  mode();
  return {
    get enabled() {
      return enabled;
    },
    frame,
    get time() {
      return row()?.t ?? 0;
    },
    get currents() {
      return phase === "search" ? zeros : row()?.amps || zeros;
    },
  };
})();

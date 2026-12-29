"use strict";
const referenceRobot = {
  material: "reference",
  model: "direct",
  length: 6,
  width: 3,
  height: 3,
  azimuth: 0,
  elevation: 0,
  fill: 0.2,
  remanence: 900,
  chi: 1,
};
const insertPresets = {
  reference: { model: "direct", azimuth: 0, elevation: 0 },
  nd: { model: "permanent", remanence: 900, fill: 0.2 },
  ferrite: { model: "permanent", remanence: 300, fill: 0.5 },
  soft: { model: "induced", chi: 2, fill: 20 },
};
const robotFields = [
  ["length", "Length · mm", 1, 12],
  ["width", "Width · mm", 0.5, 7],
  ["height", "Height · mm", 0.5, 3.9],
  ["azimuth", "Azimuth · °", -180, 180],
  ["elevation", "Elevation · °", -90, 90],
  ["fill", "Active volume · %", 0.001, 100],
  ["remanence", "Mᵣ · kA/m", 0, 1500],
  ["chi", "Effective χ", 0, 10],
];
function validateBody(input) {
  const r = { ...referenceRobot };
  for (const [k, , lo, hi] of robotFields) {
    if (!Number.isFinite(input[k]) || input[k] < lo || input[k] > hi)
      throw Error(k);
    r[k] = input[k];
  }
  if (
    !["reference", "nd", "ferrite", "soft", "custom"].includes(
      input.material,
    ) ||
    !["direct", "induced", "permanent"].includes(input.model)
  )
    throw Error("insert");
  return { ...r, material: input.material, model: input.model };
}
function createBody() {
  let az = -0.48,
    el = 0.48;
  const c = $("body3d").getContext("2d");
  grab(c.canvas, (_, dx, dy) => {
    az += dx * 0.012;
    el = clamp(el + dy * 0.012, -1.57, 1.57);
  });
  $("bodyHome").onclick = () => {
    az = -0.48;
    el = 0.48;
  };
  function change(patch) {
    Object.assign(cfg.robot, patch);
    const resume = running;
    configure(cfg, true, I);
    play(resume);
  }
  $("factory").onclick = () => change(referenceRobot);
  $("material").onchange = (e) =>
    change({ material: e.target.value, ...insertPresets[e.target.value] });
  $("modelType").onchange = (e) =>
    change({ material: "custom", model: e.target.value });
  for (const [key, name, min, max] of robotFields) {
    const l = document.createElement("label"),
      input = document.createElement("input");
    l.textContent = name;
    Object.assign(input, {
      type: "number",
      id: key,
      required: true,
      min,
      max,
      step: "any",
    });
    l.append(input);
    $("robotInputs").append(l);
    input.onchange = () => {
      if (!input.reportValidity()) {
        input.value = cfg.robot[key];
        return;
      }
      change({
        [key]: input.valueAsNumber,
        ...(["chi", "remanence"].includes(key) ? { material: "custom" } : {}),
      });
    };
  }
  function sync() {
    const r = cfg.robot;
    $("material").value = r.material;
    $("modelType").value = r.model;
    for (const [key] of robotFields) {
      $(key).value = r[key];
      $(key).parentElement.hidden =
        key === "chi"
          ? r.model !== "induced"
          : key === "remanence"
            ? r.model !== "permanent"
            : key === "fill"
              ? r.model === "direct"
              : ["azimuth", "elevation"].includes(key) && r.model === "induced";
    }
    $("response").textContent = {
      direct:
        "The specified moment scales with envelope volume at fixed magnetization.",
      permanent: "m = Mᵣ Vₘ n. The unit vector n is fixed in the body.",
      induced:
        "m = χ Vₘ B / μ₀. The moment follows B, so m × B vanishes. This linear model omits saturation.",
    }[r.model];
  }
  function draw(a) {
    c.clearRect(0, 0, 920, 640);
    const camera = camera3D(
      az,
      el,
      265 /
        Math.hypot(
          ...[cfg.robot.length, cfg.robot.width, cfg.robot.height].map(
            (v) => v / 2,
          ),
        ),
      460,
      320,
    );
    modelMesh.render(c, camera, false);
    const n = Math.hypot(...a.m);
    if (n > 1e-16) {
      const end = camera.project(a.m.map((v) => ((v / n) * 245) / camera.zoom));
      arrow(c, 460, 320, end[0] - 460, end[1] - 320, "#fff", 12);
      arrow(c, 460, 320, end[0] - 460, end[1] - 320, gold, 8);
      dot(c, 460, 320, 7, gold);
    }
    $("moment").textContent =
      "|m|  " +
      (n * 1e6).toFixed(3) +
      " µA m²   ·   " +
      (sim.mass * 1e6).toFixed(2) +
      " mg";
    label(
      c,
      "Body   /   " +
        cfg.robot.length +
        " × " +
        cfg.robot.width +
        " × " +
        cfg.robot.height +
        " mm",
      22,
      36,
      27,
      "#284053",
      "left",
    );
  }
  return { draw, sync };
}
function camera3D(az, el, zoom, cx, cy) {
  const ca = Math.cos(az),
    sa = Math.sin(az),
    ce = Math.cos(el),
    se = Math.sin(el);
  const u = [-sa, ca, 0],
    v = [se * ca, se * sa, -ce],
    w = [ce * ca, ce * sa, se];
  function project(p) {
    const inner = (q) => p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
    return [cx + zoom * inner(u), cy + zoom * inner(v), inner(w)];
  }
  return { project, zoom, az, el, cx, cy };
}
// The indexed Blender surfaces are decoded once. A depth buffer resolves
// occlusion in both orthographic views, including browsers without WebGL.
function createMesh() {
  const palette = {
    "Turned steel": [125, 149, 164],
    Alumina: [234, 233, 223],
    Oxide: [36, 48, 58],
    TiN: [210, 156, 64],
    Lacquer: [222, 69, 34],
    "Anodized aluminium": [50, 67, 82],
    Water: [112, 180, 205],
    Borosilicate: [104, 151, 172],
  };
  let meshes = [];
  const bytes = Uint8Array.from(atob(PACKED_MESH), (s) => s.charCodeAt(0));
  new Response(
    new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip")),
  )
    .json()
    .then((parts) => {
      meshes = parts.map(([mat, verts, tris]) => ({ mat, verts, tris }));
    })
    .catch(() => {
      $("error").textContent =
        "Unable to decode Blender meshes. Use a current browser with gzip streams.";
    });
  const currentPose = () => state;
  function surface(w, h) {
    const canvas = document.createElement("canvas");
    canvas.width = w;
    canvas.height = h;
    const ctx = canvas.getContext("2d");
    const image = ctx.createImageData(w, h),
      depth = new Float32Array(w * h);
    let previous = "";
    return (target, camera, bath, dish, types, poseOverride) => {
      const state = poseOverride ?? currentPose();
      const yaw = state.yaw,
        ca = Math.cos(yaw),
        sa = Math.sin(yaw);
      const key = [
        camera.az,
        camera.el,
        camera.zoom,
        ...(bath
          ? []
          : [
              yaw,
              ...(state.R?.flat() ?? []),
              ...sim.scale,
              ...(dish ? [state.x, state.y, state.z] : []),
            ]),
      ].join();
      if (previous !== key) {
        previous = key;
        const rgba = image.data;
        depth.fill(-Infinity);
        rgba.fill(0);
        for (const { mat, verts, tris } of meshes) {
          if (
            types
              ? !types.includes(mat)
              : ["Water", "Borosilicate"].includes(mat)
          )
            continue;
          const color = palette[mat];
          const pts = verts.map((p) => {
            if (bath) return camera.project(p);
            if (state.R)
              return camera.project(
                [0, 1, 2].map(
                  (k) =>
                    state.R.reduce(
                      (s, v, i) => s + v[k] * p[i] * sim.scale[i],
                      0,
                    ) + (dish ? [state.x, state.y, state.z][k] * 1000 : 0),
                ),
              );
            const x = p[0] * sim.scale[0],
              y = p[1] * sim.scale[1];
            return camera.project([
              ca * x - sa * y + (dish ? state.x * 1000 : 0),
              sa * x + ca * y + (dish ? state.y * 1000 : 0),
              p[2] * sim.scale[2],
            ]);
          });
          for (const [i, j, k] of tris) {
            const [x, y, z] = pts[i],
              [a, b, d] = pts[j],
              [e, f, g] = pts[k];
            const ax = a - x,
              ay = b - y,
              az = (d - z) * camera.zoom,
              bx = e - x,
              by = f - y,
              bz = (g - z) * camera.zoom;
            const det = ax * by - ay * bx;
            if (Math.abs(det) < 0.00001) continue;
            const nx = ay * bz - az * by,
              ny = az * bx - ax * bz;
            const length = Math.hypot(nx, ny, det);
            const light = Math.max(
              0,
              ((-nx * 0.39 - ny * 0.65 + det * 0.65) * Math.sign(det)) / length,
            );
            const rim = 1 - Math.abs(det) / length;
            const gain = 0.57 + 0.61 * light;
            const spec = 44 * Math.pow(light, 14) + 18 * rim;
            const left = Math.max(0, Math.ceil(Math.min(x, a, e))),
              right = Math.min(w - 1, Math.floor(Math.max(x, a, e)));
            const top = Math.max(0, Math.ceil(Math.min(y, b, f))),
              bottom = Math.min(h - 1, Math.floor(Math.max(y, b, f)));
            for (let py = top; py <= bottom; py++)
              for (let px = left; px <= right; px++) {
                const u = ((px - x) * by - (py - y) * bx) / det,
                  v = (ax * (py - y) - ay * (px - x)) / det;
                if (u < 0 || v < 0 || u + v > 1) continue;
                const t = z + u * (d - z) + v * (g - z),
                  index = py * w + px;
                if (t < depth[index]) continue;
                depth[index] = t;
                for (let l = 0; l < 3; l++)
                  rgba[index * 4 + l] = color[l] * gain + spec;
                rgba[index * 4 + 3] = bath
                  ? (mat === "Water" ? 74 : 65) + 155 * rim
                  : 255;
              }
          }
        }
        ctx.putImageData(image, 0, 0);
      }
      target.drawImage(canvas, 0, 0);
    };
  }
  const glass = surface(960, 960),
    water = surface(960, 960),
    bot = surface(960, 960),
    close = surface(920, 640);
  function render(target, camera, dish, bathOnly = false) {
    if (!meshes.length) return;
    if (dish) {
      glass(target, camera, true, true, ["Borosilicate"]);
      water(target, camera, true, true, ["Water"]);
      if (!bathOnly) bot(target, camera, false, true);
    } else close(target, camera, false, false);
  }
  return { render, bath: (target, camera) => render(target, camera, true, true), robot: (target, camera, pose) => bot(target, camera, false, true, undefined, pose) };
}

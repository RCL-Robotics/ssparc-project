/* Live MuJoCo demo of the project page: the 116k tracker on the four generated 20-second timelines, simulated in
   the visitor's browser (MuJoCo 3.11 WebAssembly, 5 ms physics; the policy through onnxruntime-web, 50 Hz), rendered
   with three.js. Push buttons apply a 0.2 s torso force; dragging the robot with the mouse pulls it with a spring.
   Nothing heavy is fetched until the visitor presses Start. Physics and observation code: sim_core.js.
   The MuJoCo runtime ships in media/live/ (its WebAssembly binary, and its JS glue patched to run without
   'unsafe-eval'), and onnxruntime-web gets its binary from there as wasmBinary: the page fetches nothing from other
   origins, as the Claude Artifact preview's Content-Security-Policy requires. Only JS modules come from jsDelivr. */
import { buildReference, loadModel, Robot, Tracker, CONTROL_DT, HIST, OBS_DIM } from "./sim_core.js";

// keep the version in step with RUNTIMES in runs/2026-12-02-project-page/live_sim/make_web_assets.py
const ORT_URL = "https://cdn.jsdelivr.net/npm/onnxruntime-web@1.31.1/dist/ort.wasm.bundle.min.mjs";
const BASE = "media/live/";
const PUSH_STEPS = 10;            // 0.2 s at 50 Hz, as in the paper's push tests
const HOLD_END_STEPS = 50;        // hold the last frame 1 s before the timeline restarts
const DRAG_K = 900, DRAG_C = 90, DRAG_MAX = 1200;  // mouse spring (N/m, N s/m, N)

const root = document.getElementById("live");
if (root) { init().catch(function (err) { console.error(err); }); }

async function init() {
  const $ = function (id) { return document.getElementById(id); };
  const stage = $("live-stage"), canvas = $("live-canvas"), cover = $("live-cover"), startBtn = $("live-start");
  const statusEl = $("live-status"), clockEl = $("live-clock"), speedEl = $("live-speed"), progress = $("live-progress");
  const tabs = $("live-tabs"), titleEl = $("live-title"), restartBtn = $("live-restart");
  const pushButtons = Array.prototype.slice.call(root.querySelectorAll("button[data-force]"));
  const clips = await (await fetch(BASE + "clips.json")).json();
  let current = 0;

  // ---------------------------------------------------------------- timeline chips (shared with main.js)
  const clock = { frame: 0, duration: clips[0].duration };
  const fakeVideo = {
    get currentTime() { return clock.frame * CONTROL_DT; },
    set currentTime(t) { if (sim) { sim.seek(t); } },
    get duration() { return clock.duration; },
  };
  const timeline = window.SSPARCTimeline ? window.SSPARCTimeline(fakeVideo, $("live-active"), $("live-strip")) : null;

  function showClip(i) {
    current = i;
    tabs.querySelectorAll("button").forEach(function (b, j) {
      b.classList.toggle("on", i === j);
      b.setAttribute("aria-selected", i === j ? "true" : "false");
    });
    titleEl.textContent = clips[i].title;
    clock.duration = clips[i].duration;
    clock.frame = 0;
    if (timeline) { timeline.set(clips[i]); }
    if (sim) { sim.setClip(i); }
  }
  clips.forEach(function (c, i) {
    const b = document.createElement("button");
    b.type = "button";
    b.setAttribute("role", "tab");
    b.textContent = c.title;
    b.addEventListener("click", function () { showClip(i); });
    tabs.appendChild(b);
  });

  let sim = null;
  showClip(0);
  pushButtons.forEach(function (b) { b.disabled = true; });
  restartBtn.disabled = true;

  // ---------------------------------------------------------------- loading
  startBtn.addEventListener("click", async function () {
    startBtn.disabled = true;
    cover.classList.add("loading");
    try {
      sim = await start({ canvas, stage, clips, clock, progress, statusEl, clockEl, speedEl });
      sim.setClip(current);
      cover.classList.add("gone");
      pushButtons.forEach(function (b) { b.disabled = false; });
      restartBtn.disabled = false;
    } catch (err) {
      console.error(err);
      cover.classList.remove("loading");
      cover.classList.add("failed");
      $("live-note").textContent = "The simulation could not start in this browser (" + (err && err.message ? err.message : err) +
        "). It needs WebAssembly and WebGL; a recent desktop Chrome, Edge, Firefox or Safari works best.";
    }
  });
  pushButtons.forEach(function (b) {
    b.addEventListener("click", function () { if (sim) { sim.push(Number(b.dataset.force)); } });
  });
  restartBtn.addEventListener("click", function () { if (sim) { sim.seek(0); } });
}

// Bytes of a file of media/live/; the artifact preview's copy stores binaries as base64 text
async function fetchData(name, encoding, onBytes) {
  const raw = await fetchBytes(BASE + name, onBytes);
  if (encoding !== "base64") { return raw; }
  const text = new TextDecoder().decode(raw), bin = atob(text), out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) { out[i] = bin.charCodeAt(i); }
  return out;
}

async function fetchBytes(url, onBytes) {
  const res = await fetch(url);
  if (!res.ok) { throw new Error(url + ": HTTP " + res.status); }
  if (!res.body || !res.body.getReader) { const b = new Uint8Array(await res.arrayBuffer()); onBytes(b.length); return b; }
  const reader = res.body.getReader(), chunks = [];
  let n = 0;
  for (;;) {
    const r = await reader.read();
    if (r.done) { break; }
    chunks.push(r.value);
    n += r.value.length;
    onBytes(r.value.length);
  }
  const out = new Uint8Array(n);
  let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return out;
}

// Name the loading step in the error, so a failure in a visitor's browser says what broke
function step(name, promise) {
  return Promise.resolve(promise).catch(function (err) {
    throw new Error(name + ": " + (err && err.message ? err.message : err));
  });
}

async function start(ui) {
  const label = ui.progress.querySelector("span"), bar = ui.progress.querySelector("i");
  const text = function (name) { return fetchBytes(BASE + name, function () {}).then(function (b) { return new TextDecoder().decode(b); }); };
  const live = JSON.parse(await step("live.json", text("live.json")));
  const manifest = JSON.parse(await step("g1_meshes.json", text("g1_meshes.json")));
  let total = live.meshes.size + live.clips.size + live.runtime.mujoco.size + live.runtime.ort.size;
  for (const p of live.policy) { total += p.size; }
  let got = 0;
  const tick = function (n) {
    got += n;
    bar.style.width = Math.min(100, (100 * got) / total).toFixed(1) + "%";
    label.textContent = "Downloading MuJoCo, the policy and the robot · " + (got / 1e6).toFixed(1) + " / " + (total / 1e6).toFixed(1) + " MB";
  };
  const mujocoJs = new URL(BASE + live.runtime.mujoco.js, document.baseURI).href;
  const libs = step("loading the libraries", Promise.all([import(mujocoJs), import(ORT_URL), import("three"),
    import("three/addons/controls/OrbitControls.js"), import("three/addons/utils/BufferGeometryUtils.js")]));
  const files = step("downloading", Promise.all([
    Promise.all(live.policy.map(function (p) { return fetchData(p.name, live.encoding, tick); })),
    fetchData(live.meshes.name, live.encoding, tick),
    fetchData(live.clips.name, live.encoding, tick),
    text("scene.xml"),
    text("g1.xml"),
    fetchBytes(BASE + live.runtime.mujoco.name, tick),
    fetchBytes(BASE + live.runtime.ort.name, tick),
  ]));
  const [mods, fl] = await Promise.all([libs, files]);
  const [mjMod, ort, THREE, orbit, bgu] = mods;
  const [parts, meshes, clipBytes, sceneXml, robotXml, mujocoWasm, ortWasm] = fl;
  label.textContent = "Starting MuJoCo and the policy…";
  const mujoco = await step("starting MuJoCo", mjMod.default({ wasmBinary: mujocoWasm }));
  const model = await step("loading the robot", (async function () {
    return loadModel(mujoco, { scene: sceneXml, robot: robotXml, meshes: meshes.buffer, manifest });
  })());
  const policy = new Uint8Array(live.policy_bytes);
  let o = 0;
  for (const p of parts) { policy.set(p, o); o += p.length; }
  ort.env.wasm.numThreads = 1;
  ort.env.wasm.proxy = false;
  ort.env.wasm.wasmBinary = ortWasm;
  const session = await step("starting the policy", ort.InferenceSession.create(policy, { executionProviders: ["wasm"], graphOptimizationLevel: "all" }));
  const run = async function (hist, goal) {
    const out = await session.run({
      obs_hist: new ort.Tensor("float32", hist, [1, HIST, OBS_DIM]),
      goal: new ort.Tensor("float32", goal, [1, 730]),
    });
    return out.action.data;
  };
  const robot = new Robot(mujoco, model, live);
  const tracker = new Tracker(robot, run);
  const refs = ui.clips.map(function (c) {
    const src = new Float32Array(clipBytes.buffer, c.offset, c.frames * 36);
    return buildReference(src, c.frames, c.fps);
  });
  if (/[?&]debug\b/.test(window.location.search)) { window.__live = { mujoco, model, robot, tracker, session, run, refs, ort }; }
  return makeView({ THREE, OrbitControls: orbit.OrbitControls, toCreasedNormals: bgu.toCreasedNormals, mujoco, model, robot, tracker, refs, ui });
}

// ---------------------------------------------------------------- rendering and the control loop
function makeView(ctx) {
  const { THREE, OrbitControls, toCreasedNormals, mujoco, model, robot, tracker, refs, ui } = ctx;
  const data = robot.data;
  THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
  const renderer = new THREE.WebGLRenderer({ canvas: ui.canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  const scene = new THREE.Scene();
  const sky = new THREE.Color(0xf2f2f5);
  scene.background = sky;
  scene.fog = new THREE.Fog(sky, 9, 26);
  const camera = new THREE.PerspectiveCamera(32, 16 / 9, 0.05, 80);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, ui.canvas);
  controls.enableDamping = true;
  controls.dampingFactor = 0.12;
  controls.minDistance = 1.2;
  controls.maxDistance = 9;
  controls.maxPolarAngle = Math.PI * 0.49;
  controls.enablePan = false;

  scene.add(new THREE.HemisphereLight(0xffffff, 0xc9ccd3, 1.5));
  const sun = new THREE.DirectionalLight(0xffffff, 2.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  const sc = sun.shadow.camera;
  sc.left = -2.2; sc.right = 2.2; sc.top = 2.2; sc.bottom = -2.2; sc.near = 0.5; sc.far = 14;
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.02;
  scene.add(sun, sun.target);

  // floor: light checker, 0.5 m tiles
  const tile = document.createElement("canvas");
  tile.width = tile.height = 128;
  const g2 = tile.getContext("2d");
  g2.fillStyle = "#e7e8eb"; g2.fillRect(0, 0, 128, 128);
  g2.fillStyle = "#dadbe0"; g2.fillRect(0, 0, 64, 64); g2.fillRect(64, 64, 64, 64);
  const tex = new THREE.CanvasTexture(tile);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(60, 60);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.95 }));
  floor.receiveShadow = true;
  scene.add(floor);

  // robot: the visual mesh geoms (group 1) of the compiled model
  const dark = new THREE.MeshStandardMaterial({ color: 0x2a2c31, roughness: 0.5, metalness: 0.35 });
  const light = new THREE.MeshStandardMaterial({ color: 0xd3d5da, roughness: 0.36, metalness: 0.25 });
  const MESH = mujoco.mjtGeom.mjGEOM_MESH.value;
  const gtype = model.geom_type, gdata = model.geom_dataid, ggroup = model.geom_group, grgba = model.geom_rgba, gbody = model.geom_bodyid;
  const mvert = model.mesh_vert, mface = model.mesh_face, mvadr = model.mesh_vertadr, mvnum = model.mesh_vertnum;
  const mfadr = model.mesh_faceadr, mfnum = model.mesh_facenum;
  const visuals = [], pickables = [], cache = new Map();
  for (let g = 0; g < model.ngeom; g++) {
    if (gtype[g] !== MESH || ggroup[g] !== 1) { continue; }
    const id = gdata[g];
    let geom = cache.get(id);
    if (!geom) {
      geom = new THREE.BufferGeometry();
      geom.setAttribute("position", new THREE.BufferAttribute(Float32Array.from(mvert.subarray(3 * mvadr[id], 3 * (mvadr[id] + mvnum[id]))), 3));
      geom.setIndex(new THREE.BufferAttribute(Uint32Array.from(mface.subarray(3 * mfadr[id], 3 * (mfadr[id] + mfnum[id]))), 1));
      geom = toCreasedNormals(geom, Math.PI / 6);
      cache.set(id, geom);
    }
    const mesh = new THREE.Mesh(geom, grgba[4 * g] < 0.5 ? dark : light);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = false;
    mesh.userData.geom = g;
    mesh.userData.body = gbody[g];
    scene.add(mesh);
    visuals.push(mesh);
    pickables.push(mesh);
  }

  // push arrow and drag line
  const rose = 0xb03f6e;
  const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.6, rose, 0.16, 0.1);
  arrow.visible = false;
  scene.add(arrow);
  const dragLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
    new THREE.LineBasicMaterial({ color: rose }));
  const dragDot = new THREE.Mesh(new THREE.SphereGeometry(0.025, 16, 12), new THREE.MeshBasicMaterial({ color: rose }));
  dragLine.visible = dragDot.visible = false;
  dragLine.frustumCulled = false;
  scene.add(dragLine, dragDot);

  // ------------------------------------------------------------ state
  let ref = refs[0], frame = 0, holdSteps = 0;
  let pushLeft = 0, pushShownUntil = 0;
  const pushForce = new THREE.Vector3();
  let down = false, upSteps = 0, downAt = 0, banner = "", bannerUntil = 0;
  let drag = null;
  const target = new THREE.Vector3(0, 0, 0.75), m4 = new THREE.Matrix4();

  function placeCamera() {
    const p = data.qpos, xm = data.xmat, b = 9 * robot.pelvis;
    const yaw = Math.atan2(xm[b + 3], xm[b]);
    target.set(p[0], p[1], 0.72);
    const ang = yaw + 0.62, dist = 3.6;
    camera.position.set(p[0] + dist * Math.cos(ang), p[1] + dist * Math.sin(ang), 1.45);
    controls.target.copy(target);
    controls.update();
  }

  function setClip(i) {
    ref = refs[i];
    ui.clock.duration = ref.duration;
    seek(0);
    placeCamera();
  }

  function seek(t) {
    frame = Math.max(0, Math.min(ref.N - 1, Math.round(t / CONTROL_DT)));
    robot.reset(ref, frame);
    tracker.restart();
    holdSteps = 0;
    pushLeft = 0;
    down = false;
    upSteps = 0;
    banner = "";
    ui.clock.frame = frame;
    flash();
  }

  function flash() {
    ui.stage.classList.remove("flash");
    void ui.stage.offsetWidth;
    ui.stage.classList.add("flash");
  }

  function push(force) {
    const a = Math.random() * 2 * Math.PI;
    pushForce.set(Math.cos(a), Math.sin(a), 0).multiplyScalar(force);
    pushLeft = PUSH_STEPS;
    pushShownUntil = performance.now() + 700;
    banner = "Pushed · " + force + " N";
    bannerUntil = performance.now() + 1500;
  }

  // ------------------------------------------------------------ one 20 ms control step
  async function stepOnce() {
    robot.force[0] = robot.force[1] = robot.force[2] = 0;
    if (pushLeft > 0) {
      robot.force[0] = pushForce.x; robot.force[1] = pushForce.y;
      pushLeft--;
    }
    if (drag) {
      const b = drag.body, xp = data.xpos, xm = data.xmat, l = drag.local;
      const px = xp[3 * b] + xm[9 * b] * l.x + xm[9 * b + 1] * l.y + xm[9 * b + 2] * l.z;
      const py = xp[3 * b + 1] + xm[9 * b + 3] * l.x + xm[9 * b + 4] * l.y + xm[9 * b + 5] * l.z;
      const pz = xp[3 * b + 2] + xm[9 * b + 6] * l.x + xm[9 * b + 7] * l.y + xm[9 * b + 8] * l.z;
      const vx = drag.last ? (px - drag.last[0]) / CONTROL_DT : 0, vy = drag.last ? (py - drag.last[1]) / CONTROL_DT : 0;
      const vz = drag.last ? (pz - drag.last[2]) / CONTROL_DT : 0;
      drag.last = [px, py, pz];
      let fx = DRAG_K * (drag.goal.x - px) - DRAG_C * vx, fy = DRAG_K * (drag.goal.y - py) - DRAG_C * vy;
      let fz = DRAG_K * (drag.goal.z - pz) - DRAG_C * vz;
      const n = Math.hypot(fx, fy, fz);
      if (n > DRAG_MAX) { fx *= DRAG_MAX / n; fy *= DRAG_MAX / n; fz *= DRAG_MAX / n; }
      robot.dragBody = b;
      robot.dragForce[0] = fx; robot.dragForce[1] = fy; robot.dragForce[2] = fz;
      robot.dragPoint[0] = px; robot.dragPoint[1] = py; robot.dragPoint[2] = pz;
    } else {
      robot.dragBody = -1;
    }
    await tracker.step(ref, frame);
    if (frame < ref.N - 1) {
      frame++;
    } else if (++holdSteps >= HOLD_END_STEPS) {
      seek(0);
    }
    ui.clock.frame = frame;
    // fall and recovery (the policy needs no special input: the reference keeps advancing)
    const tilt = robot.tiltDeg(), z = data.qpos[2];
    if (!down && (tilt > 60 || z < 0.35)) { down = true; downAt = performance.now(); upSteps = 0; }
    else if (down) {
      upSteps = tilt < 30 && z > 0.6 ? upSteps + 1 : 0;
      if (upSteps >= 25) {
        down = false;
        banner = "Up again after " + ((performance.now() - downAt) / 1000 - 0.5).toFixed(1) + " s";
        bannerUntil = performance.now() + 2500;
      }
    }
  }

  // ------------------------------------------------------------ drawing
  function draw(dt) {
    const xp = data.geom_xpos, xm = data.geom_xmat;
    for (const mesh of visuals) {
      const g = mesh.userData.geom, a = 9 * g;
      m4.set(xm[a], xm[a + 1], xm[a + 2], xp[3 * g], xm[a + 3], xm[a + 4], xm[a + 5], xp[3 * g + 1],
             xm[a + 6], xm[a + 7], xm[a + 8], xp[3 * g + 2], 0, 0, 0, 1);
      mesh.matrix.copy(m4);
      mesh.matrixWorldNeedsUpdate = true;
    }
    // follow the pelvis in the floor plane
    const p = data.qpos;
    const follow = 1 - Math.exp(-(dt || 0.016) / 0.18);  // time-based, so a slow frame rate does not lag the view
    const nx = target.x + follow * (p[0] - target.x), ny = target.y + follow * (p[1] - target.y);
    camera.position.x += nx - target.x; camera.position.y += ny - target.y;
    target.x = nx; target.y = ny;
    controls.target.copy(target);
    controls.update();
    sun.position.set(target.x + 2.2, target.y - 1.6, 5.5);
    sun.target.position.set(target.x, target.y, 0);
    const now = performance.now();
    if (now < pushShownUntil) {
      const dir = pushForce.clone().normalize(), len = 0.25 + pushForce.length() / 1600;
      const tp = new THREE.Vector3(data.xpos[3 * robot.torso], data.xpos[3 * robot.torso + 1], data.xpos[3 * robot.torso + 2]);
      arrow.position.copy(tp.clone().addScaledVector(dir, -len - 0.12));
      arrow.setDirection(dir);
      arrow.setLength(len, 0.16, 0.1);
      arrow.visible = true;
    } else {
      arrow.visible = false;
    }
    if (drag && drag.last) {
      const pos = dragLine.geometry.attributes.position;
      pos.setXYZ(0, drag.last[0], drag.last[1], drag.last[2]);
      pos.setXYZ(1, drag.goal.x, drag.goal.y, drag.goal.z);
      pos.needsUpdate = true;
      dragDot.position.copy(drag.goal);
      dragLine.visible = dragDot.visible = true;
    } else {
      dragLine.visible = dragDot.visible = false;
    }
    renderer.render(scene, camera);
    // HUD
    ui.clockEl.textContent = (frame * CONTROL_DT).toFixed(1) + " / " + ref.duration.toFixed(0) + " s";
    let status = "Tracking the timeline";
    if (down) { status = "Down · getting up"; }
    else if (now < bannerUntil) { status = banner; }
    else if (drag) { status = "Pulling"; }
    ui.statusEl.textContent = status;
    ui.statusEl.classList.toggle("alert", down || now < bannerUntil || !!drag);
  }

  // ------------------------------------------------------------ mouse / touch drag
  const raycaster = new THREE.Raycaster(), ndc = new THREE.Vector2(), plane = new THREE.Plane();
  function rayFrom(ev) {
    const r = ui.canvas.getBoundingClientRect();
    ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    raycaster.setFromCamera(ndc, camera);
  }
  ui.canvas.addEventListener("pointerdown", function (ev) {
    if (ev.button !== 0) { return; }
    rayFrom(ev);
    const hit = raycaster.intersectObjects(pickables, false)[0];
    if (!hit) { return; }
    ev.stopImmediatePropagation();
    ev.preventDefault();
    const b = hit.object.userData.body, xp = data.xpos, xm = data.xmat;
    const d = new THREE.Vector3(hit.point.x - xp[3 * b], hit.point.y - xp[3 * b + 1], hit.point.z - xp[3 * b + 2]);
    const local = new THREE.Vector3(
      xm[9 * b] * d.x + xm[9 * b + 3] * d.y + xm[9 * b + 6] * d.z,
      xm[9 * b + 1] * d.x + xm[9 * b + 4] * d.y + xm[9 * b + 7] * d.z,
      xm[9 * b + 2] * d.x + xm[9 * b + 5] * d.y + xm[9 * b + 8] * d.z);
    const normal = new THREE.Vector3();
    camera.getWorldDirection(normal);
    plane.setFromNormalAndCoplanarPoint(normal, hit.point);
    drag = { body: b, local, goal: hit.point.clone(), last: null, id: ev.pointerId };
    ui.canvas.setPointerCapture(ev.pointerId);
    controls.enabled = false;
  }, { capture: true });
  ui.canvas.addEventListener("pointermove", function (ev) {
    if (!drag || ev.pointerId !== drag.id) { return; }
    rayFrom(ev);
    const goal = new THREE.Vector3();
    if (raycaster.ray.intersectPlane(plane, goal)) { drag.goal.copy(goal); }
  });
  const release = function (ev) {
    if (!drag || ev.pointerId !== drag.id) { return; }
    drag = null;
    robot.dragBody = -1;
    controls.enabled = true;
  };
  ui.canvas.addEventListener("pointerup", release);
  ui.canvas.addEventListener("pointercancel", release);

  // ------------------------------------------------------------ loop: real time, paused while off screen
  let visible = true, busy = false, last = performance.now(), budget = 0, simSteps = 0, wall = 0;
  const stats = { frames: 0, steps: 0, errors: 0, lastError: "" };
  if (window.__live) { window.__live.stats = stats; window.__live.flags = function () { return { visible, busy, budget, frame }; }; }
  new IntersectionObserver(function (es) { visible = es[0].isIntersecting; }, { threshold: 0.05 }).observe(ui.stage);
  function resize() {
    const w = ui.stage.clientWidth, h = ui.stage.clientHeight;
    if (!w || !h) { return; }
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(ui.stage);
  resize();

  async function loop(now) {
    window.requestAnimationFrame(loop);
    stats.frames++;
    if (busy) { return; }
    const dt = Math.max(0, Math.min((now - last) / 1000, 0.1));
    last = Math.max(now, last);
    if (!visible || document.hidden) { return; }
    busy = true;
    try {
      budget += dt;
      const t0 = performance.now();
      let n = 0;
      while (budget >= CONTROL_DT && n < 4) {
        await stepOnce();
        stats.steps++;
        budget -= CONTROL_DT;
        n++;
        if (performance.now() - t0 > 40) { budget = Math.min(budget, CONTROL_DT); break; }
      }
      simSteps += n;
      wall += dt;
      if (wall > 1.5) {
        const factor = (simSteps * CONTROL_DT) / wall;
        ui.speedEl.textContent = factor > 0.95 ? "real time" : factor.toFixed(2) + "× real time";
        simSteps = 0;
        wall = 0;
      }
      draw(dt);
    } catch (err) {
      stats.errors++;
      stats.lastError = String(err && err.stack || err);
      console.error(err);
    } finally {
      busy = false;
    }
  }
  window.requestAnimationFrame(loop);

  return { setClip, seek, push };
}

// Page: rendering, controls and the readout. All physics and policy code is in sim.js.
import * as THREE from 'three';
import { createSim, CTRL_DT, PUSH_DURATION } from './sim.js';

const $ = (id) => document.getElementById(id);
const WATCH = 4; // s the robot must stay up after a push, as in humanoid-zoo
const stats = (window.__stats = { fps: 0, simRate: 0, loadMs: null }); // read by the checks in tools/capture.mjs

let sim, measured;
try {
  [sim, measured] = await Promise.all([createSim('t1'), fetch('./assets/t1/measured.json').then((r) => r.json())]);
} catch (err) {
  $('loading').textContent = `Could not start the simulator: ${err.message}`;
  throw err;
}
const { model, data } = sim;

// ---- scene (MuJoCo is z-up) ----
const canvas = $('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xeef1f4);
const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 100);
camera.up.set(0, 0, 1);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f98, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.castShadow = true;
sun.shadow.mapSize.set(1024, 1024);
Object.assign(sun.shadow.camera, { left: -2, right: 2, top: 2, bottom: -2, near: 0.5, far: 12 });
scene.add(sun, sun.target);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.MeshStandardMaterial({ color: 0xdfe3e8, roughness: 1 }));
floor.receiveShadow = true;
const grid = new THREE.GridHelper(60, 60, 0x9aa3ad, 0xc3c9d0);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.002;
scene.add(floor, grid);

// One three.js mesh per visual mesh geom, built from the model MuJoCo compiled (no second mesh loader).
const MESH = 7, robot = new THREE.Group(), geoms = [];
for (let g = 0; g < model.ngeom; g++) {
  if (model.geom_type[g] !== MESH || model.geom_group[g] > 2) continue;
  const m = model.geom_dataid[g], va = model.mesh_vertadr[m], fa = model.mesh_faceadr[m];
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(model.mesh_vert.slice(3 * va, 3 * (va + model.mesh_vertnum[m])), 3));
  geo.setIndex(new THREE.BufferAttribute(Uint32Array.from(model.mesh_face.subarray(3 * fa, 3 * (fa + model.mesh_facenum[m]))), 1));
  geo.computeVertexNormals();
  const c = model.geom_matid[g] >= 0 ? model.mat_rgba.subarray(4 * model.geom_matid[g]) : model.geom_rgba.subarray(4 * g);
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: new THREE.Color(c[0], c[1], c[2]), roughness: 0.55, metalness: 0.1 }));
  mesh.castShadow = true;
  mesh.matrixAutoUpdate = false;
  robot.add(mesh);
  geoms.push([g, mesh]);
}
scene.add(robot);
const overlay = (color) => new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true });
const marker = new THREE.Mesh(new THREE.SphereGeometry(0.028, 16, 12), overlay(0xc2410c)); // where the push acts
const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.5, 0xc2410c, 0.14, 0.09);
arrow.line.material.depthTest = arrow.cone.material.depthTest = false;
marker.renderOrder = arrow.line.renderOrder = arrow.cone.renderOrder = 10;
arrow.visible = false;
scene.add(marker, arrow);

// ---- state ----
const ui = { speed: $('speed'), dv: $('dv'), delay: $('delay'), dir: $('dir') };
const mode = () => document.querySelector('input[name=mode]:checked').value;
const tally = { stayed: 0, fell: 0 };
let azimuth = -2.2, steps = 0, lastPush = null, frozenUntil = 0, arrowUntil = 0, busy = false, acc = 0;
const target = new THREE.Vector3(0, 0, 0.6);

function status(text, cls = '') { $('status').textContent = text; $('status').className = cls; }
const idle = () => status(+ui.speed.value > 0 ? 'Walking' : 'Standing');

function reset() {
  sim.reset();
  steps = statSteps = 0; lastPush = null; frozenUntil = 0; acc = 0;
  idle();
}

function push(opts) {
  if (sim.fell || sim.push || sim.pending) return;
  const dv = +ui.dv.value;
  sim.requestPush(dv, { ...opts, mode: mode() });
  lastPush = { dv, step: steps, mode: mode() };
  status(`Pushed ${dv.toFixed(1)} m/s: watching for ${WATCH} s`);
}

async function advance() {
  while (acc >= CTRL_DT) {
    acc -= CTRL_DT;
    await sim.step([+ui.speed.value, 0, 0], +ui.delay.value);
    steps++;
    if (sim.push && !arrowUntil) { // direction is fixed at onset; show it a little longer than the 0.1 s it lasts
      arrow.setDirection(new THREE.Vector3(Math.cos(sim.push.ang), Math.sin(sim.push.ang), 0));
      arrow.setLength(0.25 + 0.3 * sim.push.dv, 0.14, 0.09);
      arrowUntil = performance.now() + 600;
    }
    if (sim.fell) {
      const after = lastPush ? ((steps - lastPush.step) * CTRL_DT).toFixed(1) : null;
      status(after ? `Fell ${after} s after the push` : 'Fell with no push', 'fell');
      if (lastPush) tally.fell++;
      frozenUntil = performance.now() + 2200;
      acc = 0;
    } else if (lastPush && (steps - lastPush.step) * CTRL_DT >= WATCH) {
      status(`Stayed up for ${WATCH} s after the push`, 'ok');
      tally.stayed++;
      lastPush = null;
    }
    showTally();
  }
}

// ---- readout ----
const largest = (t) => { let best = 0; for (let i = 0; i < t.sizes.length && t.survived[i] * 2 >= measured.trials_per_size; i++) best = t.sizes[i]; return best; };
const lookup = (t, dv) => { const i = t.sizes.findIndex((s) => Math.abs(s - dv) < 1e-9); return i < 0 ? null : t.survived[i]; };
function showTally() {
  $('tally').textContent = tally.stayed + tally.fell ? `Your pushes so far: stayed up ${tally.stayed}, fell ${tally.fell}.` : '';
}
function readout() {
  const dv = +ui.dv.value, speed = +ui.speed.value, delay = +ui.delay.value, n = measured.trials_per_size;
  const gait = speed > 0 ? 'walking' : 'standing', impulse = dv * sim.mass;
  $('speedOut').textContent = speed > 0 ? `${speed.toFixed(1)} m/s` : 'stand still';
  $('dvOut').textContent = `${dv.toFixed(1)} m/s`;
  $('delayOut').textContent = `${delay} ms`;
  marker.material.color.set(mode() === 'com' ? 0x1d4ed8 : 0xc2410c);
  arrow.setColor(mode() === 'com' ? 0x1d4ed8 : 0xc2410c);
  $('yours').innerHTML = `Push size <strong>${dv.toFixed(1)} m/s</strong> = impulse ${impulse.toFixed(0)} N s ÷ mass ${sim.mass.toFixed(1)} kg `
    + `(${(impulse / PUSH_DURATION).toFixed(0)} N for ${PUSH_DURATION} s), `
    + (mode() === 'com' ? 'through the centre of mass.' : `on the torso link, ${(sim.pushArm * 100).toFixed(0)} cm above the centre of mass.`);
  const cell = (kind) => { const s = lookup(measured[kind][gait], dv); return s === null ? 'not measured at this size' : `<strong>${s} of ${n}</strong> stayed up`; };
  $('measured').innerHTML = `Measured at ${dv.toFixed(1)} m/s, ${gait === 'walking' ? 'walking at a commanded 0.5 m/s' : 'standing'}: `
    + `on the torso ${cell('torso')}; through the centre of mass ${cell('com')}.`;
  $('largest').innerHTML = `This policy survived torso pushes up to <strong>${largest(measured.torso[gait]).toFixed(1)} m/s</strong> in at least half of trials while ${gait}, `
    + `and pushes through the centre of mass up to <strong>${largest(measured.com[gait]).toFixed(1)} m/s</strong>.`;
  const d = measured.delay, i = d.ms.indexOf(delay);
  $('delayNote').textContent = `Action delay ${delay} ms: ` + (i < 0 ? 'not measured at this value' : `${d.survived[i]} of ${d.trials} ten-second walks at 0.5 m/s finished without a fall`)
    + `. The measured half-way point is about ${Math.round(d.boundary_ms[1])} ms; the policy runs every ${CTRL_DT * 1000} ms.`;
}
for (const el of [...Object.values(ui), ...document.querySelectorAll('input[name=mode]')]) el.addEventListener('input', readout);
ui.speed.addEventListener('input', () => { if (!lastPush && !sim.fell) idle(); });
$('push').addEventListener('click', () => push({ deg: +ui.dir.value }));
$('reset').addEventListener('click', reset);

// ---- pointer: click or drag on the robot pushes it, drag elsewhere turns the camera ----
const ray = new THREE.Raycaster();
let drag = null;
canvas.addEventListener('pointerdown', (e) => {
  const r = canvas.getBoundingClientRect();
  ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), camera);
  drag = { x: e.clientX, y: e.clientY, onRobot: ray.intersectObject(robot).length > 0, azimuth };
  canvas.setPointerCapture(e.pointerId);
});
canvas.addEventListener('pointermove', (e) => { if (drag && !drag.onRobot) azimuth = drag.azimuth - (e.clientX - drag.x) * 0.008; });
canvas.addEventListener('pointerup', (e) => {
  if (!drag) return;
  if (drag.onRobot) {
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    // screen right and screen "into the page", flattened onto the floor
    const away = azimuth + Math.PI, right = away - Math.PI / 2;
    const worldRad = Math.hypot(dx, dy) < 8 ? away : Math.atan2(dx * Math.sin(right) - dy * Math.sin(away), dx * Math.cos(right) - dy * Math.cos(away));
    push({ worldRad });
  }
  drag = null;
});

// ---- frame loop ----
const m4 = new THREE.Matrix4();
let last = performance.now(), frames = 0, statT = last, statSteps = 0;
function frame(now) {
  requestAnimationFrame(frame);
  if (frozenUntil && now >= frozenUntil) reset();
  if (!frozenUntil) acc += Math.min(now - last, 100) / 1000; // a hidden tab does not queue up seconds of sim
  last = now;
  if (!busy && acc >= CTRL_DT) { busy = true; advance().finally(() => { busy = false; }); }

  const xpos = data.geom_xpos, xmat = data.geom_xmat;
  for (const [g, mesh] of geoms) {
    const p = 3 * g, r = 9 * g;
    mesh.matrix.copy(m4.set(xmat[r], xmat[r + 1], xmat[r + 2], xpos[p], xmat[r + 3], xmat[r + 4], xmat[r + 5], xpos[p + 1], xmat[r + 6], xmat[r + 7], xmat[r + 8], xpos[p + 2], 0, 0, 0, 1));
  }
  const at = mode() === 'com' ? data.subtree_com.subarray(3 * sim.baseId) : data.xipos.subarray(3 * sim.torsoId);
  marker.position.set(at[0], at[1], at[2]);
  arrow.position.copy(marker.position);
  arrow.visible = now < arrowUntil;
  if (!arrow.visible && !sim.push) arrowUntil = 0;
  const b = data.xpos.subarray(3 * sim.baseId);
  target.lerp(new THREE.Vector3(b[0], b[1], 0.6), 0.1);
  camera.position.set(target.x + 2.7 * Math.cos(azimuth), target.y + 2.7 * Math.sin(azimuth), 1.15);
  camera.lookAt(target);
  floor.position.set(Math.round(target.x), Math.round(target.y), 0); // the floor follows in 1 m jumps, so the grid looks fixed
  grid.position.set(floor.position.x, floor.position.y, 0.002);
  sun.position.set(target.x + 2, target.y - 3, 6);
  sun.target.position.copy(target);

  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * renderer.getPixelRatio()) || canvas.height !== Math.round(h * renderer.getPixelRatio())) {
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  renderer.render(scene, camera);

  frames++;
  if (now - statT >= 1000) {
    stats.fps = (frames * 1000) / (now - statT);
    stats.simRate = ((steps - statSteps) * CTRL_DT * 1000) / (now - statT); // simulated seconds per second
    $('perf').textContent = `${stats.fps.toFixed(0)} frames/s, sim speed ${stats.simRate.toFixed(2)}x`;
    frames = 0; statT = now; statSteps = steps;
  }
}

readout();
reset();
$('loading').remove();
$('push').disabled = $('reset').disabled = false;
stats.loadMs = performance.now(); // ms since navigation started
window.__sim = sim; // for the browser check in tools/capture.mjs
window.__push = push;
requestAnimationFrame(frame);

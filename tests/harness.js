// Runs in the browser for tests/parity.test.mjs. Uses the same sim.js as the page.
import { createSim } from '../sim.js';

const maxAbs = (a, b) => a.reduce((m, v, i) => Math.max(m, Math.abs(v - b[i])), 0);
const sim = await createSim('t1');
const ref = async (name) => (await fetch(`./reference/${name}.json`)).json();
const upstream = { iterations: sim.model.opt.iterations, ls_iterations: sim.model.opt.ls_iterations };
const solver = (c) => {
  const o = sim.model.opt, want = c.solver ?? upstream;
  o.iterations = want.iterations; o.ls_iterations = want.ls_iterations;
  if (sim.model.opt.iterations !== want.iterations) throw new Error('solver setting did not stick');
};
const pushAt = (c, i) => { if (c.push && i === c.onset_step) sim.requestPush(c.push.dv, c.push); };

// What the compiled model looks like here, for comparison with tests/reference/model.json.
window.fingerprint = () => {
  const m = sim.model, k = sim.model.key_qpos;
  sim.reset();
  return {
    nq: m.nq, nv: m.nv, nu: m.nu, nbody: m.nbody, ngeom: m.ngeom, nsensordata: m.nsensordata,
    timestep: m.opt.timestep, integrator: m.opt.integrator, iterations: m.opt.iterations,
    ls_iterations: m.opt.ls_iterations, disableflags: m.opt.disableflags,
    body_mass: [...m.body_mass], body_inertia: [...m.body_inertia], key_qpos: [...k.subarray(0, m.nq)],
    kp: Array.from({ length: m.nu }, (_, i) => m.actuator_gainprm[i * (m.actuator_gainprm.length / m.nu)]),
    dof_damping: [...m.dof_damping], dof_armature: [...m.dof_armature], geom_friction: [...m.geom_friction],
    nominal_mass: sim.mass, start_height: sim.startHeight, com_height: sim.comHeight, push_arm: sim.pushArm,
    base_body: sim.baseId, torso_body: sim.torsoId, substeps: sim.substeps,
  };
};

// Tier A: every control step starts from Python's exact state, so errors cannot pile up.
window.resync = async (name) => {
  const { case: c, steps } = await ref(name), d = sim.data, e = { ctrl: 0, phase: 0, direct: 0, policy: 0, obs: [], action: [] };
  solver(c);
  sim.reset();
  for (let i = 0; i + 1 < steps.length; i++) {
    const s = steps[i], next = steps[i + 1];
    d.qpos.set(s.qpos); d.qvel.set(s.qvel); d.qacc_warmstart.set(s.warm); d.time = s.time;
    sim.k = i * sim.substeps;
    sim.phase = s.phase;
    if (i) sim.lastAction = Float32Array.from(steps[i - 1].action);
    // the 9 sensor entries need a sim step; everything after them is read straight from the restored state
    e.direct = Math.max(e.direct, maxAbs(sim.observe(c.command).subarray(9), s.obs.slice(9)));
    pushAt(c, i);
    e.ctrl = Math.max(e.ctrl, maxAbs(sim.applyAction(Float32Array.from(s.action), c.delay_ms ?? 0), s.ctrl));
    e.phase = Math.max(e.phase, maxAbs(sim.phase, next.phase));
    sim.advance();
    const obs = sim.observe(c.command);
    e.obs.push(maxAbs(obs, next.obs));
    e.policy = Math.max(e.policy, maxAbs(await sim.infer(Float32Array.from(next.obs)), next.action));
    e.action.push(maxAbs(await sim.infer(obs), next.action));
  }
  return e;
};

// Tier B: the browser runs on its own from the same start; per-step error against the Python trace.
window.freeRun = async (name) => {
  const { case: c, steps, fell } = await ref(name), obsErr = [], actErr = [], x = [];
  solver(c);
  sim.reset();
  for (let i = 0; i < c.steps && !sim.fell; i++) {
    pushAt(c, i);
    x.push(sim.data.qpos[0]);
    const r = await sim.step(c.command, c.delay_ms ?? 0);
    if (i < steps.length) { obsErr.push(maxAbs(r.obs, steps[i].obs)); actErr.push(maxAbs(r.action, steps[i].action)); }
  }
  const vx = (xs) => (xs.at(-1) - xs.at(-101)) / (100 * 0.02); // mean forward speed over the last 2 s
  return { fell: sim.fell, steps: x.length, pyFell: fell, pySteps: steps.length, obsErr, actErr,
    vx: x.length > 100 ? vx(x) : null, pyVx: steps.length > 100 ? vx(steps.map((s) => s.qpos[0])) : null };
};
window.ready = true;

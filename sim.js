// Physics + policy core. No DOM and no rendering in here: the page (main.js) and the parity test
// (tests/parity.test.mjs) drive this same file.
//
// A line-by-line port of humanoid-zoo's Python: adapters/_playground.py + playground_t1.py (observation,
// action scaling, gait clock), sim.py Rig.run (control loop, push, fall rule) and gap.py held() (action delay).
// The policy and robot model are the unmodified upstream files in assets/.
import loadMujoco from './vendor/mujoco/mujoco.js';
import * as ort from './vendor/ort/ort.wasm.min.mjs';

ort.env.wasm.wasmPaths = new URL('./vendor/ort/', import.meta.url).href; // never the CDN default
ort.env.wasm.numThreads = 1; // GitHub Pages cannot send the headers threads need

export const CTRL_DT = 0.02; // s, policy period (50 Hz)
export const PUSH_DURATION = 0.1; // s, constant force
export const MAX_TILT_DEG = 60, MIN_HEIGHT_RATIO = 0.6; // fall rule, same as humanoid-zoo

const T1_MESHES = ['Trunk', 'H1', 'H2', 'AL1', 'AL2', 'AL3', 'left_hand_link', 'AR1', 'AR2', 'AR3', 'right_hand_link',
  'Waist', 'Hip_Pitch_Left', 'Hip_Roll_Left', 'Hip_Yaw_Left', 'Shank_Left', 'Ankle_Cross_Left', 'left_foot_link',
  'Hip_Pitch_Right', 'Hip_Roll_Right', 'Hip_Yaw_Right', 'Shank_Right', 'Ankle_Cross_Right', 'right_foot_link'];

export const ROBOTS = {
  t1: {
    label: 'Booster T1',
    dir: 'assets/t1', // same folder layout as upstream, so the XML's relative mesh paths resolve unchanged
    scene: '/_src/locomotion/t1/xmls/scene_mjx_feetonly_flat_terrain.xml',
    files: ['scene_mjx_feetonly_flat_terrain.xml', 't1_mjx_feetonly.xml', 'sensor.xml'].map((f) => `/_src/locomotion/t1/xmls/${f}`)
      .concat(T1_MESHES.map((m) => `/external_deps/mujoco_menagerie/booster_t1/assets/${m}.stl`)),
    policy: 't1_policy.onnx',
    simDt: 0.002, actionScale: 1.0, gaitFreq: 1.5,
    key: 'home', base: 'Trunk', torso: 'Trunk', linvel: 'local_linvel', gyro: 'gyro', imu: 'imu',
    maskJoints: 2, // the two head joints are hidden from the policy upstream
    freezePhaseAtRest: true, // gait clock shown as (pi, pi) at zero command
  },
};

const yaw = (xmat, body) => Math.atan2(xmat[9 * body + 3], xmat[9 * body]);

// gap.py held(): the value `steps` control steps ago; a fraction blends the two neighbours linearly.
export function held(history, steps) {
  const k = Math.floor(steps), f = steps - k;
  const older = (i) => history[Math.max(history.length - 1 - i, 0)];
  if (f === 0) return older(k);
  const a = older(k), b = older(k + 1);
  return a.map((v, i) => (1 - f) * v + f * b[i]);
}

export async function createSim(robot = 't1') {
  const cfg = ROBOTS[robot];
  const base = new URL(cfg.dir + '/', import.meta.url);
  const get = async (p) => {
    const r = await fetch(new URL(p.replace(/^\//, ''), base));
    if (!r.ok) throw new Error(`${p}: HTTP ${r.status}`);
    return new Uint8Array(await r.arrayBuffer());
  };
  const [mj, files, policy] = await Promise.all([loadMujoco(), Promise.all(cfg.files.map(get)), get(cfg.policy)]);
  cfg.files.forEach((p, i) => {
    mj.FS.mkdirTree(p.slice(0, p.lastIndexOf('/')));
    mj.FS.writeFile(p, files[i]);
  });
  const model = mj.MjModel.from_xml_path(cfg.scene);
  model.opt.timestep = cfg.simDt;
  const data = new mj.MjData(model);
  const session = await ort.InferenceSession.create(policy, { executionProviders: ['wasm'] });

  const id = (type, name) => {
    const i = mj.mj_name2id(model, mj.mjtObj[type].value, name);
    if (i < 0) throw new Error(`no ${type} ${name}`);
    return i;
  };
  const nu = model.nu, nbody = model.nbody;
  const baseId = id('mjOBJ_BODY', cfg.base), torsoId = id('mjOBJ_BODY', cfg.torso);
  const keyId = id('mjOBJ_KEY', cfg.key), imuId = id('mjOBJ_SITE', cfg.imu);
  const linvelAdr = model.sensor_adr[id('mjOBJ_SENSOR', cfg.linvel)], gyroAdr = model.sensor_adr[id('mjOBJ_SENSOR', cfg.gyro)];
  const defaultPose = Float64Array.from(model.key_qpos.subarray(keyId * model.nq + 7, (keyId + 1) * model.nq));
  const mass = model.body_subtreemass[baseId]; // nominal robot mass, kg
  const bodyMass = Float64Array.from(model.body_mass);
  const substeps = Math.round(CTRL_DT / cfg.simDt), pushSteps = Math.round(PUSH_DURATION / cfg.simDt);
  const obsSize = 12 + 3 * nu + 4;

  const sim = {
    mj, model, data, cfg, nu, nbody, baseId, torsoId, mass, substeps, defaultPose, obsSize,
    lastAction: new Float32Array(nu), phase: [0, Math.PI], history: [],
    k: 0, // sim steps since reset
    push: null, // {start, force: Float64Array(3*nbody)} once the direction is fixed; pending: request waiting for the next step
    pending: null, startHeight: 0, fell: false, tilt: 0,

    reset() {
      mj.mj_resetDataKeyframe(model, data, keyId);
      mj.mj_forward(model, data); // the only mj_forward: later observations use what mj_step left behind, as in Python
      sim.lastAction = new Float32Array(nu);
      sim.phase = [0, Math.PI];
      sim.history = [];
      sim.k = 0; sim.push = sim.pending = null; sim.fell = false; sim.tilt = 0;
      sim.startHeight = data.xpos[3 * baseId + 2];
      sim.comHeight = data.subtree_com[3 * baseId + 2];
      sim.pushArm = data.xipos[3 * torsoId + 2] - sim.comHeight; // torso-link centre above whole-body centre of mass
    },

    // command = [vx m/s, vy m/s, yaw rate rad/s] in the heading frame
    observe(command) {
      const o = new Float32Array(obsSize), sd = data.sensordata, up = data.site_xmat, qpos = data.qpos, qvel = data.qvel;
      for (let i = 0; i < 3; i++) {
        o[i] = sd[linvelAdr + i];
        o[3 + i] = sd[gyroAdr + i];
        o[6 + i] = -up[9 * imuId + 6 + i]; // imu frame's view of world "down"
        o[9 + i] = command[i];
      }
      for (let j = cfg.maskJoints; j < nu; j++) {
        o[12 + j] = qpos[7 + j] - defaultPose[j];
        o[12 + nu + j] = qvel[6 + j];
      }
      o.set(sim.lastAction, 12 + 2 * nu);
      const rest = cfg.freezePhaseAtRest && Math.hypot(...command) < 0.01;
      const ph = rest ? [Math.PI, Math.PI] : sim.phase;
      o[12 + 3 * nu] = Math.cos(ph[0]); o[13 + 3 * nu] = Math.cos(ph[1]);
      o[14 + 3 * nu] = Math.sin(ph[0]); o[15 + 3 * nu] = Math.sin(ph[1]);
      return o;
    },

    async infer(obs) {
      const out = await session.run({ obs: new ort.Tensor('float32', obs, [1, obsSize]) });
      return Float32Array.from(out.continuous_actions.data);
    },

    // Raw action -> joint position targets in data.ctrl, optionally delayed. Advances the gait clock.
    applyAction(action, delayMs = 0) {
      sim.lastAction = action; // the policy remembers what it output, undelayed
      const step = 2 * Math.PI * cfg.gaitFreq * CTRL_DT;
      sim.phase = sim.phase.map((p) => ((p + step + Math.PI) % (2 * Math.PI)) - Math.PI);
      let target = Float64Array.from(action, (a, j) => a * cfg.actionScale + defaultPose[j]);
      const steps = delayMs / (CTRL_DT * 1000);
      if (steps) {
        sim.history = sim.history.concat([target]).slice(-Math.floor(steps) - 2);
        target = held(sim.history, steps);
      } else sim.history = []; // so turning the delay back on does not replay stale targets
      data.ctrl.set(target);
      return target;
    },

    // Ask for a push starting at the next sim step. dv = impulse / robot mass (m/s). The direction is `deg`
    // counter-clockwise from the robot's heading at onset (0 pushes it forward, 90 to its left), or the world
    // angle `worldRad` if given. mode 'torso': all on the torso link's centre of mass (humanoid-zoo's push);
    // 'com': shared among all bodies by mass, so it acts through the whole-body centre of mass.
    requestPush(dv, { deg = 0, worldRad = null, mode = 'torso' } = {}) {
      sim.pending = { dv, deg, worldRad, mode };
    },

    // One control period of physics, then the fall check.
    advance() {
      const dt = cfg.simDt;
      for (let s = 0; s < substeps; s++) {
        if (sim.pending && !sim.push) {
          const p = sim.pending, ang = p.worldRad ?? yaw(data.xmat, baseId) + (p.deg * Math.PI) / 180;
          const force = new Float64Array(3 * nbody);
          for (let b = 1; b < nbody; b++) {
            const m = p.mode === 'com' ? bodyMass[b] : b === torsoId ? mass : 0;
            force[3 * b] = (m * p.dv / PUSH_DURATION) * Math.cos(ang);
            force[3 * b + 1] = (m * p.dv / PUSH_DURATION) * Math.sin(ang);
          }
          sim.push = { start: sim.k, force, ang, ...p };
          sim.pending = null;
        }
        if (sim.push) {
          const on = sim.k - sim.push.start < pushSteps, x = data.xfrc_applied;
          for (let b = 1; b < nbody; b++) for (let i = 0; i < 3; i++) x[6 * b + i] = on ? sim.push.force[3 * b + i] : 0;
          if (!on) sim.push = null;
        }
        mj.mj_step(model, data);
        sim.k++;
      }
      sim.tilt = (Math.acos(Math.min(1, Math.max(-1, data.xmat[9 * torsoId + 8]))) * 180) / Math.PI;
      const height = data.xpos[3 * baseId + 2];
      // MuJoCo resets the state by itself when the simulation diverges, which rewinds its clock
      const diverged = !data.qpos.every(Number.isFinite) || Math.abs(data.time - sim.k * dt) > dt / 2;
      if (diverged || !(sim.tilt <= MAX_TILT_DEG && height >= MIN_HEIGHT_RATIO * sim.startHeight)) sim.fell = true;
      return sim.fell;
    },

    async step(command, delayMs = 0) {
      const obs = sim.observe(command);
      const action = await sim.infer(obs);
      const target = sim.applyAction(action, delayMs);
      sim.advance();
      return { obs, action, target };
    },
  };
  sim.reset();
  return sim;
}

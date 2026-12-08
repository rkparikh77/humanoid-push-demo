// Does the browser build (MuJoCo WASM + onnxruntime-web, driven by sim.js) reproduce humanoid-zoo's Python run?
// Reference: tests/reference/*.json from tools/export_reference.py. Run: npm test
//
// Tolerances. The first version of this test asked for 1e-4 on the observation after every single control
// step restarted from Python's state, and failed (up to 0.07). Cause, shown by tools/sensitivity_check.py in
// native MuJoCo alone: the upstream model stops its solver after 3 iterations, and then a 1e-13 change in
// state moves the next control step by more than 1e-6 on half the steps. So a step-by-step bound to rounding
// error is only meaningful with the solver converged, and that is where it is asserted now:
//   model     compiled model identical: integers equal, floats within 1e-9 relative
//   resync    each 20 ms control step restarted from Python's exact state (no error build-up):
//             joint targets 1e-9 rad, gait phase 1e-12, policy alone (Python obs in) 1e-4,
//             observation entries that need no sim step (command, joints, last action, clock) 1e-6;
//             converged-solver cases: next observation 1e-4, action from it 1e-3, on every step;
//             upstream-solver cases: median over steps of the next-observation error 1e-6 (max is reported)
//   free run  converged-solver cases: observation within 1e-3 of Python for the first 25 control steps (0.5 s);
//             all cases: same fall / no fall, and for episodes longer than 2 s that stay up, forward speed
//             over the last 2 s within 0.1 m/s. Where the trajectories part is reported, not asserted.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { after, before, test } from 'node:test';
import { chromium } from 'playwright';
import { serve } from '../tools/serve.mjs';

const REF = new URL('./reference/', import.meta.url);
const read = (name) => JSON.parse(fs.readFileSync(new URL(`${name}.json`, REF)));
const CASES = Object.keys(read('summary'));
const TOL = { ctrl: 1e-9, phase: 1e-12, policy: 1e-4, direct: 1e-6, obs: 1e-4, action: 1e-3, median: 1e-6, early: 1e-3, vx: 0.1 };
const median = (a) => [...a].sort((x, y) => x - y)[a.length >> 1];
const report = { tolerances: TOL, resync: {}, freeRun: {} };
let server, browser, page;

before(async () => {
  server = await serve();
  browser = await chromium.launch();
  page = await browser.newPage();
  const origin = `http://127.0.0.1:${server.address().port}`;
  const foreign = [];
  page.on('request', (r) => { if (!r.url().startsWith(origin)) foreign.push(r.url()); });
  page.on('pageerror', (e) => { throw e; });
  await page.goto(`${origin}/tests/harness.html`);
  await page.waitForFunction('window.ready', null, { timeout: 60000 });
  report.foreignRequests = foreign;
});
after(async () => {
  fs.writeFileSync(new URL('./parity_result.json', import.meta.url), JSON.stringify(report, null, 1));
  await browser?.close();
  server?.close();
});

test('page makes no request to another origin', () => assert.deepEqual(report.foreignRequests, []));

test('compiled model matches Python', async () => {
  const py = read('model'), js = await page.evaluate('fingerprint()');
  for (const [key, want] of Object.entries(py)) {
    if (key === 'mujoco') continue;
    const got = js[key];
    if (Array.isArray(want)) {
      assert.equal(got.length, want.length, key);
      want.forEach((w, i) => assert.ok(Math.abs(got[i] - w) <= 1e-9 * Math.max(1, Math.abs(w)), `${key}[${i}] ${got[i]} vs ${w}`));
    } else if (Number.isInteger(want)) assert.equal(got, want, key);
    else assert.ok(Math.abs(got - want) <= 1e-9 * Math.max(1, Math.abs(want)), `${key} ${got} vs ${want}`);
  }
});

for (const name of CASES) {
  test(`resync ${name}: one control step from Python's state`, async () => {
    const r = await page.evaluate(`resync(${JSON.stringify(name)})`);
    const e = (report.resync[name] = { steps: r.obs.length, ctrl: r.ctrl, phase: r.phase, direct: r.direct, policy: r.policy,
      obsMax: Math.max(...r.obs), obsMedian: median(r.obs), obsStepsAbove1e4: r.obs.filter((v) => v > 1e-4).length,
      actionMax: Math.max(...r.action), actionMedian: median(r.action) });
    for (const k of ['ctrl', 'phase', 'policy', 'direct']) assert.ok(e[k] <= TOL[k], `${k} error ${e[k]} > ${TOL[k]}`);
    assert.ok(e.obsMedian <= TOL.median, `median obs error ${e.obsMedian}`);
    if (name.endsWith('_converged')) {
      assert.ok(e.obsMax <= TOL.obs, `obs error ${e.obsMax} > ${TOL.obs}`);
      assert.ok(e.actionMax <= TOL.action, `action error ${e.actionMax} > ${TOL.action}`);
    }
  });

  test(`free run ${name}: early steps and outcome`, async () => {
    const r = await page.evaluate(`freeRun(${JSON.stringify(name)})`);
    const cross = (tol) => { const i = r.obsErr.findIndex((v) => v > tol); return i < 0 ? null : i; };
    report.freeRun[name] = { fell: r.fell, pyFell: r.pyFell, steps: r.steps, pySteps: r.pySteps, vx: r.vx, pyVx: r.pyVx,
      maxObsErrFirst25: Math.max(...r.obsErr.slice(0, 25)), maxActErrFirst25: Math.max(...r.actErr.slice(0, 25)),
      firstStepObsErrAbove: { '1e-6': cross(1e-6), '1e-3': cross(1e-3), '1e-1': cross(1e-1) } };
    if (name.endsWith('_converged')) assert.ok(report.freeRun[name].maxObsErrFirst25 <= TOL.early, `early obs error ${report.freeRun[name].maxObsErrFirst25}`);
    assert.equal(r.fell, r.pyFell, 'fall / no fall');
    if (!r.fell && r.vx !== null) assert.ok(Math.abs(r.vx - r.pyVx) <= TOL.vx, `forward speed ${r.vx} vs ${r.pyVx}`);
  });
}

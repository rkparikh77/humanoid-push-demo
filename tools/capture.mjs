// End-to-end check of the page in Chromium, plus the screenshots and clip in media/.
//   node tools/capture.mjs            (writes media/*.png, media/demo.webm, media/browser_check.json)
// Fails (non-zero exit) if a control does not do what it says, the console shows an error, or the page
// asks another origin for anything.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import zlib from 'node:zlib';
import { chromium, devices } from 'playwright';
import { serve } from './serve.mjs';

const MEDIA = new URL('../media/', import.meta.url);
const server = await serve();
const origin = `http://127.0.0.1:${server.address().port}`;
const browser = await chromium.launch({ args: ['--enable-gpu', '--use-angle=metal', '--ignore-gpu-blocklist'] });
const context = await browser.newContext({ viewport: { width: 1280, height: 800 }, recordVideo: { dir: MEDIA.pathname, size: { width: 1280, height: 800 } } });
const page = await context.newPage();
const errors = [], foreign = [];
const loaded = new Set();
page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()); });
page.on('pageerror', (e) => errors.push(String(e)));
page.on('request', (r) => { if (!r.url().startsWith(origin)) foreign.push(r.url()); });
page.on('response', (r) => loaded.add(new URL(r.url()).pathname));

const status = () => page.textContent('#status');
const set = (id, v) => page.evaluate(([id, v]) => { const e = document.getElementById(id); e.value = v; e.dispatchEvent(new Event('input', { bubbles: true })); }, [id, v]);
const outcome = async () => { await page.waitForFunction(() => /Fell|Stayed/.test(document.getElementById('status').textContent), null, { timeout: 30000 }); return status(); };
const walking = async (s = 3) => { await page.click('#reset'); await page.waitForTimeout(s * 1000); };
const shot = (name) => page.screenshot({ path: new URL(name, MEDIA).pathname });
const simState = () => page.evaluate(() => ({ x: __sim.data.qpos[0], k: __sim.k, fell: __sim.fell, ...__stats }));

await page.goto(origin + '/');
await page.waitForSelector('#push:not([disabled])', { timeout: 60000 });
const out = { loadMs: (await simState()).loadMs, renderer: await page.evaluate(() => { const gl = document.createElement('canvas').getContext('webgl2'); return gl.getParameter(gl.getExtension('WEBGL_debug_renderer_info').UNMASKED_RENDERER_WEBGL); }) };

// walks
await page.waitForTimeout(4000);
const a = await simState();
await page.waitForTimeout(2000);
const b = await simState();
out.walkSpeed = (b.x - a.x) / ((b.k - a.k) * 0.002);
out.fps = b.fps; out.simRate = b.simRate;
assert.equal(await status(), 'Walking');
assert.ok(Math.abs(out.walkSpeed - 0.46) < 0.1, `walks at ${out.walkSpeed} m/s`);
await shot('1_walking.png');

// centre-of-mass push at 0.8 m/s, then the same push on the torso, three tries each
out.pushes = { com: [], torso: [] };
for (const mode of ['com', 'torso']) {
  await page.check(`input[name=mode][value=${mode}]`);
  for (let i = 0; i < 3; i++) {
    await walking(3 + 0.13 * i);
    await page.click('#push');
    assert.match(await status(), /Pushed 0.8/);
    if (i === 0) { await page.waitForTimeout(450); await shot(mode === 'com' ? '2_push_through_centre_of_mass.png' : '3_push_on_torso.png'); }
    out.pushes[mode].push(await outcome());
  }
}
out.readout = { yours: await page.textContent('#yours'), measured: await page.textContent('#measured'), largest: await page.textContent('#largest') };
assert.match(out.readout.measured, /torso 2 of 40 .* centre of mass 33 of 40/);
assert.ok(out.pushes.com.filter((s) => /Stayed/.test(s)).length > out.pushes.torso.filter((s) => /Stayed/.test(s)).length, 'centre-of-mass pushes should be survived more often');

// click and drag on the robot
await walking(2);
const box = await page.locator('#view').boundingBox();
const cx = box.x + box.width / 2, cy = box.y + box.height * 0.52;
await page.mouse.click(cx, cy);
assert.match(await status(), /Pushed/, 'a click on the robot pushes it');
out.clickPush = await outcome();
await walking(2);
await page.mouse.move(cx, cy); await page.mouse.down(); await page.mouse.move(cx + 120, cy, { steps: 5 }); await page.mouse.up();
assert.match(await status(), /Pushed/, 'a drag on the robot pushes it');
out.dragPush = await outcome();

// push strength and direction
await set('dv', 0.2); await page.selectOption('#dir', '90');
await walking(2); await page.click('#push');
out.smallPush = await outcome();
assert.match(out.smallPush, /Stayed/, 'a 0.2 m/s push is survived');
assert.match(await page.textContent('#yours'), /0\.2 m\/s.*6 N s/);

// commanded speed
await set('speed', 1); await walking(4);
const c = await simState(); await page.waitForTimeout(2000); const d = await simState();
out.fastSpeed = (d.x - c.x) / ((d.k - c.k) * 0.002);
assert.ok(out.fastSpeed > out.walkSpeed + 0.2, `faster command walks faster (${out.fastSpeed})`);
await set('speed', 0); await walking(3);
const e = await simState(); await page.waitForTimeout(2000); const f = await simState();
out.standSpeed = (f.x - e.x) / ((f.k - e.k) * 0.002);
assert.equal(await status(), 'Standing');
assert.ok(Math.abs(out.standSpeed) < 0.05 && !f.fell, 'stands still');

// action delay
await set('speed', 0.5); await set('delay', 100); await page.click('#reset');
out.delay100 = await outcome();
assert.equal(out.delay100, 'Fell with no push');
await set('delay', 40); await page.waitForTimeout(2500); await page.click('#reset'); await page.waitForTimeout(6000);
out.delay40 = await status();
assert.equal(out.delay40, 'Walking', 'walks with 40 ms delay');
await set('delay', 0);

// cost of one control step (policy + ten physics steps), timed outside the frame loop's pacing
out.msPerControlStep = await page.evaluate(async () => {
  document.getElementById('reset').click();
  const t = performance.now();
  for (let i = 0; i < 300; i++) await __sim.step([0.5, 0, 0], 0);
  return (performance.now() - t) / 300;
});

// reset
await page.click('#reset');
assert.ok((await simState()).k < 100, 'reset restarts the episode');

const files = [...loaded].map((p) => fs.readFileSync(new URL('..' + (p === '/' ? '/index.html' : p), import.meta.url)));
out.filesLoaded = files.length;
out.bytesLoaded = files.reduce((n, f) => n + f.length, 0);
out.bytesLoadedGzip = files.reduce((n, f) => n + zlib.gzipSync(f).length, 0); // what a compressing host such as GitHub Pages sends
out.consoleErrors = errors; out.foreignRequests = foreign;
assert.deepEqual(errors, []); assert.deepEqual(foreign, []);
fs.writeFileSync(new URL('browser_check.json', MEDIA), JSON.stringify(out, null, 1));
console.log(out);
await context.close();
fs.rmSync(await page.video().path()); // the full check is too long to share; record a short clip instead

// phone-sized viewport with touch (emulated on this machine, not a physical phone)
const phoneCtx = await browser.newContext({ ...devices['Pixel 7'] });
const phone = await phoneCtx.newPage();
await phone.goto(origin + '/');
await phone.waitForSelector('#push:not([disabled])');
await phone.locator('#stage').scrollIntoViewIfNeeded();
await phone.waitForTimeout(3000);
await phone.tap('#push');
assert.match(await phone.textContent('#status'), /Pushed/);
assert.ok(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth), 'no sideways scrolling on a phone');
await phone.waitForTimeout(400);
await phone.screenshot({ path: new URL('4_phone_layout_emulated.png', MEDIA).pathname });
await phoneCtx.close();

// the clip: a push through the centre of mass that is survived, then the same push on the torso and a fall.
// One take is one sample, so retake until it shows what the captions say (the measured rates are 33 and 2 of 40).
const webm = new URL('demo.webm', MEDIA).pathname;
for (let take = 1; ; take++) {
  const clipCtx = await browser.newContext({ viewport: { width: 900, height: 640 }, recordVideo: { dir: MEDIA.pathname, size: { width: 900, height: 640 } } });
  const clip = await clipCtx.newPage();
  const seen = async (mode) => {
    await clip.check(`input[name=mode][value=${mode}]`); await clip.click('#push');
    await clip.waitForFunction(() => /Fell|Stayed/.test(document.getElementById('status').textContent), null, { timeout: 30000 });
    const s = await clip.textContent('#status');
    await clip.waitForTimeout(1200);
    return s;
  };
  await clip.goto(origin + '/');
  await clip.waitForSelector('#push:not([disabled])');
  await clip.evaluate(() => scrollBy(0, 150));
  await clip.waitForTimeout(2500);
  const shown = [await seen('com'), await seen('torso')];
  await clipCtx.close();
  if (/Stayed/.test(shown[0]) && /Fell/.test(shown[1])) { fs.renameSync(await clip.video().path(), webm); console.log('clip take', take, shown); break; }
  fs.rmSync(await clip.video().path());
  assert.ok(take < 5, `clip never showed survive-then-fall: ${shown}`);
}
execFileSync('ffmpeg', ['-y', '-loglevel', 'error', '-i', webm, '-vf', 'fps=12,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][a2]paletteuse'.replace('[b][a2]', '[b][p]'), new URL('demo.gif', MEDIA).pathname]);
await browser.close();
server.close();

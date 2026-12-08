# humanoid-push-demo: push a simulated humanoid in your browser

One static web page. A simulated Booster T1 humanoid walks under a released neural-network policy, you push it (click or drag on the robot, or use the button), and the page shows your push size in m/s next to what the same test measured over 40 trials in [humanoid-zoo](https://github.com/rkparikh77/humanoid-zoo). The physics (MuJoCo, compiled to WebAssembly) and the policy (ONNX) run in the page; there is no server-side compute, no analytics and no request to any other site.

**Simulation only: this says nothing about the physical robot or any company's controller.**

**Policy and training by the MuJoCo Playground authors; robot model from MuJoCo Menagerie; this page adds the push controls and readout.** The policy is `t1_policy.onnx` from [MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground) (Zakka, Tabanpour, Liao, Haiderbhai, Holt, Luo, Allshire, Frey, Sreenath, Kahrs, Sferrazza, Tassa and Abbeel, [arXiv:2502.08844](https://arxiv.org/abs/2502.08844)), and the robot model is `booster_t1` from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), made from the description published by Booster Robotics. Both are used unmodified. This project is not affiliated with or endorsed by any of them.

![A centre-of-mass push that the policy survives, then the same push on the torso, which it does not](https://raw.githubusercontent.com/rkparikh77/humanoid-push-demo/main/media/demo.gif)

## What the page shows

A push is a constant horizontal force for 0.1 s. Its size is impulse divided by robot mass, in m/s. The page lets you apply the same impulse in two places:

- **on the torso link**, 19 cm above the robot's centre of mass, which tips the robot as well as moving it (this is humanoid-zoo's push);
- **through the centre of mass**, shared among all links by mass, which only moves it.

Measured in desktop MuJoCo for this policy, walking at a commanded 0.5 m/s, 40 trials per size (4 directions x 10 start poses, the robot must stay up 4 s). The torso column is humanoid-zoo's published scorecard; the centre-of-mass column is not in that scorecard (humanoid-zoo reports the comparison on 12 trials at four sizes) and was run for this page with the same seeds, push times and directions ([tools/build_measured.py](https://github.com/rkparikh77/humanoid-push-demo/blob/main/tools/build_measured.py), which first re-runs the torso column and stops if it does not match the scorecard exactly).

| Push, m/s | 0.2 | 0.4 | 0.6 | 0.8 | 1.0 | 1.2 | 1.4 | 1.6 | 1.8 | 2.0 |
|---|---|---|---|---|---|---|---|---|---|---|
| On the torso, survived of 40 | 40 | 38 | 32 | 2 | 0 | 0 | 0 | 0 | not run | not run |
| Through the centre of mass, survived of 40 | 40 | 40 | 36 | 33 | 30 | 29 | 24 | 16 | 6 | 0 |

So the largest push survived in at least half of trials is 0.6 m/s on the torso and 1.4 m/s through the centre of mass (standing still: 0.4 and 0.8). The policy was trained with whole-body velocity kicks, which act like the second kind, so the low torso number is a test outside its training and not a defect in it.

Other controls: commanded walking speed (0 to 1.0 m/s), push direction, action delay (0 to 100 ms; measured 10 of 10 ten-second walks survived at 50 ms, 3 of 10 at 60 ms, 0 of 10 at 80 ms) and reset. Only the Booster T1 is included (see Limits).

## Run it

```bash
node tools/serve.mjs 8000      # then open http://127.0.0.1:8000/
```

Any static file server works; nothing needs building. The repository root is the site, so GitHub Pages can serve it from the `main` branch root (`.nojekyll` is there because one asset folder starts with an underscore). It is not published anywhere yet.

## How it works

- [sim.js](https://github.com/rkparikh77/humanoid-push-demo/blob/main/sim.js) is the whole simulation, with no page code in it: it loads the unmodified Playground scene XML and Menagerie meshes into MuJoCo's WebAssembly build, loads the policy into onnxruntime-web (WASM backend, one thread), and ports humanoid-zoo's Python line by line: the 85-number observation (base velocity, gyro, gravity direction, command, 23 joint angles minus the default pose, 23 joint speeds, last action, gait clock; the two head joints masked; the clock frozen at zero command), action x 1.0 + default pose as joint position targets, PD gains as written in the upstream MJCF, 50 Hz control over ten 2 ms physics steps, the push, the fall rule (torso tilt over 60 degrees or base below 60% of its start height) and the action-delay model (whole steps shift the target sequence, fractions blend two neighbours).
- [main.js](https://github.com/rkparikh77/humanoid-push-demo/blob/main/main.js) draws the robot with three.js from the meshes MuJoCo compiled, and handles the controls and the readout.
- [assets/t1/measured.json](https://github.com/rkparikh77/humanoid-push-demo/blob/main/assets/t1/measured.json) holds the measured numbers the readout shows.

## How it was checked against the Python reference

[tools/export_reference.py](https://github.com/rkparikh77/humanoid-push-demo/blob/main/tools/export_reference.py) runs humanoid-zoo's adapter (Python 3.13, mujoco 4.1.0, onnxruntime 1.32.0, Apple Silicon) from the exact keyframe start and writes, for every control step, the full simulator state, the observation, the action and the joint targets. Thirteen episodes: walking at 0.5 and 1.0 m/s, standing, a small and a large torso push, a large centre-of-mass push, action delays of 30, 40 and 100 ms, and four repeats with the contact solver allowed to converge (explained below). Each outcome is the same over six further seeded starts in Python.

[tests/parity.test.mjs](https://github.com/rkparikh77/humanoid-push-demo/blob/main/tests/parity.test.mjs) loads the same `sim.js` in headless Chromium (Playwright) and compares. Result on this machine (`npm test`): **28 tests, 28 pass**. Numbers from [tests/parity_result.json](https://github.com/rkparikh77/humanoid-push-demo/blob/main/tests/parity_result.json):

| Check | Tolerance asserted | Achieved (worst case) |
|---|---|---|
| Compiled model (sizes, masses, inertias, gains, damping, friction, solver options, start pose) | equal, floats to 1e-9 relative | pass |
| Joint targets, including the delayed ones, given Python's action | 1e-9 rad | 0 |
| Observation entries read from state (command, joints, last action, clock), from Python's state | 1e-6 | 0 |
| Policy alone: Python's observation into onnxruntime-web | 1e-4 | 2.1e-6 |
| One control step from Python's state, solver converged: next observation / action | 1e-4 / 1e-3 | 0 / 2.1e-6 over 1,222 steps |
| One control step from Python's state, upstream solver: median observation error | 1e-6 | 0 (maximum 0.073; 634 of 2,295 steps above 1e-4) |
| Free run, solver converged: observation over the first 0.5 s | 1e-3 | 5.5e-6, and never above 1e-3 in the full 7 s |
| Free run, all 13 episodes: fall or no fall | same as Python | 13 of 13, the three falls at the same control step |
| Free run, episodes that stay up: forward speed over the last 2 s | within 0.1 m/s | within 0.003 m/s |

**Where the trajectories diverge, and why.** With the upstream settings the browser and Python trajectories separate almost at once: the observation differs by more than 1e-6 after 1 or 2 control steps (0.02 to 0.04 s), by more than 1e-3 after 4 to 12 steps (0.08 to 0.24 s), and by more than 0.1 after 34 to 212 steps (0.7 to 4.2 s). Standing still they never pass 1e-3. This is not a porting error and is mostly not WebAssembly either. The upstream model stops MuJoCo's constraint solver after 3 iterations, before it has converged, and then the result of a step jumps when its input changes in the last digit. [tools/sensitivity_check.py](https://github.com/rkparikh77/humanoid-push-demo/blob/main/tools/sensitivity_check.py) shows it in native MuJoCo alone: replaying a recorded control step reproduces it exactly, but nudging one joint speed by 1e-13 rad/s changes the result by more than 1e-6 rad/s on 174 of 349 control steps (up to 1.5 rad/s); with the solver allowed 100 iterations it is 0 of 349. With the solver converged, the WebAssembly and native builds agree on every one of 1,222 single control steps to the last digit of the 32-bit observation, and a free run stays within 1e-3 for the whole episode. So the demo runs the same controller and the same physics as the Python reference, but a single run in the browser is a different sample of a chaotic system, not a replay.

My first version of the test asked for 1e-4 on every single control step with the upstream solver, and failed (up to 0.07). The test header records this; the tolerance was not loosened to pass, it was moved to the converged-solver episodes where a step-by-step bound means something.

[tools/capture.mjs](https://github.com/rkparikh77/humanoid-push-demo/blob/main/tools/capture.mjs) then drives the real page in Chromium and fails if any control does not do what it says: the robot walks at 0.46 m/s for a 0.5 command and 0.87 for 1.0, stands at 0; three 0.8 m/s pushes through the centre of mass were all survived and three on the torso all fell (measured rates 33 and 2 of 40); click and drag on the robot both push; a 0.2 m/s push is survived; 100 ms delay falls with no push and 40 ms walks; reset restarts; no console errors; no request to another origin. Results in [media/browser_check.json](https://github.com/rkparikh77/humanoid-push-demo/blob/main/media/browser_check.json).

```bash
npm install            # Playwright only, for the tests
npm test               # parity test
node tools/capture.mjs # page check, screenshots, clip (needs ffmpeg for the GIF)
# to regenerate the references (needs a checkout of humanoid-zoo next to this folder, with its environment):
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=../humanoid-zoo/src ../humanoid-zoo/.venv/bin/python tools/export_reference.py
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=../humanoid-zoo/src ../humanoid-zoo/.venv/bin/python tools/build_measured.py
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=../humanoid-zoo/src ../humanoid-zoo/.venv/bin/python tools/sensitivity_check.py
```

## Load time and frame rate

Measured on an Apple M5 Pro laptop from a local server, so network time is not included: the page is ready 0.7 to 1.0 s after navigation starts (0.66 to 0.78 s over three loads in a visible desktop browser, 0.82 to 1.03 s over three in headless Chromium). It loads 39 files, 32.5 MB uncompressed (the two WebAssembly files are 20.8 MB, the meshes 8.1 MB). Gzipping every file gives 10.1 MB; whether a given host compresses `.wasm`, `.stl` and `.onnx` files was not checked. The simulation holds 1.00x speed at the display's refresh rate: 120 frames/s in a visible browser window, 60 in headless Chromium with the Metal GPU backend. One control step (policy plus ten physics steps) takes about 0.3 ms of the 20 ms it has.

## Licences

All third-party files are redistributed unmodified under licences that allow it, with their licence texts in [licenses/](https://github.com/rkparikh77/humanoid-push-demo/blob/main/licenses/README.md), which also lists every file's source, version and hash.

| What | Source | Licence |
|---|---|---|
| Policy `t1_policy.onnx`, scene and robot XML | google-deepmind/mujoco_playground @ `380e5bd` | Apache-2.0 |
| Booster T1 meshes | google-deepmind/mujoco_menagerie @ `1b86ece`, `booster_t1` | Apache-2.0 |
| MuJoCo WebAssembly bindings | npm `@mujoco/mujoco` 4.1.0 (official, Google DeepMind) | Apache-2.0 |
| onnxruntime-web | npm `onnxruntime-web` 1.31.1 | MIT |
| three.js | npm `three` 0.187.0 | MIT |
| Page code, tools, tests | this repository | MIT |

Nothing was excluded for licence reasons. The other three robots in humanoid-zoo (Unitree G1 and Berkeley Humanoid, BSD-3-Clause; Apptronik Apollo, Apache-2.0) could also be redistributed; they are left out for effort and repository size, not licence.

## Limits

- Simulation only, one released research checkpoint, flat ground. Nothing here describes the physical robot.
- One robot, and no robot selector. The brief for this page said to start with one and add others if it worked well; it does, and the others were not added. `sim.js` keeps the robot-specific values in one table, but each further robot needs its own reference traces, parity run and measured table, and 26 to 68 MB of meshes in the repository (T1: 8 MB), fetched only when chosen. Apollo also needs a different timestep and a command-dependent gait clock.
- A push in the page is a single try at whatever moment you click, from whatever state the robot is in. The measured numbers are rates over 40 trials with push times of 3 to 4 s. Expect agreement in tendency, not push for push.
- The measured numbers are for a commanded 0.5 m/s or standing. At other commanded speeds the page still shows those rows and says so.
- A drag or click on the robot pushes in a direction of your choosing; the measurements used four directions (front, left, back, right).
- The model only has collision shapes on the feet, as upstream. A robot that falls passes through the floor, so the page stops the run at the fall rule and restarts.
- The delay control is the action-delay model from humanoid-zoo's atlas only. The atlas's other axes (sensor noise, friction, mass and so on) are not in the page.
- Checked in Chromium on macOS (desktop, and an emulated Pixel 7 viewport with touch). Not checked on Firefox, Safari, Windows or a physical phone, and load time over a network was not measured.
- onnxruntime-web is 1.31.1 and the Python reference used onnxruntime 1.32.0; their outputs differ by at most 2.1e-6 on the recorded observations.
- The reference traces in `tests/reference/` are 16 MB of JSON.

## Not done

No `PREDICTIONS.md`: this is a port of an existing result, and the one thing I expected in advance (a 1e-4 per-step tolerance) is recorded with its failure above. No Python package or CI workflow, since there is no Python library here and the tests need a browser.

"""Why do the native and WebAssembly builds differ by ~1e-3 after one control step on some steps?

    PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=../humanoid-zoo/src ../humanoid-zoo/.venv/bin/python tools/sensitivity_check.py

Native MuJoCo only. For every control step of the walk trace: restore the recorded state, step 10 times, and
compare with the next recorded state (a) unchanged, (b) with one joint velocity nudged by 1e-13 rad/s,
(c) as (b) with the model's solver limits raised from iterations=3 / ls_iterations=5 to 100 / 50.
"""
import json
from pathlib import Path

import mujoco
import numpy as np

from humanoid_zoo import GapRig
from humanoid_zoo.adapters import controller_class

steps = json.loads((Path(__file__).resolve().parent.parent / "tests/reference/walk.json").read_text())["steps"]
model = GapRig(controller_class("playground-t1")()).model
data = mujoco.MjData(model)


def one_step_errors(nudge: float):
    errs = []
    for a, b in zip(steps[:-1], steps[1:]):
        out = []
        for eps in (0.0, nudge):
            data.qpos[:], data.qvel[:], data.qacc_warmstart[:] = a["qpos"], a["qvel"], a["warm"]
            data.time, data.ctrl[:] = a["time"], a["ctrl"]
            data.qvel[10] += eps
            for _ in range(10):
                mujoco.mj_step(model, data)
            out.append(data.qvel.copy())
        errs.append((np.abs(out[0] - np.array(b["qvel"])).max(), np.abs(out[1] - out[0]).max()))
    return np.array(errs)


def report(label):
    e = one_step_errors(1e-13)
    big = (e[:, 1] > 1e-6).sum()
    print(f"{label}: replay error max {e[:, 0].max():.1e}; after a 1e-13 nudge, {big}/{len(e)} control steps "
          f"differ by more than 1e-6 rad/s (max {e[:, 1].max():.1e}, median {np.median(e[:, 1]):.1e})")


report(f"iterations={model.opt.iterations}, ls_iterations={model.opt.ls_iterations} (upstream)")
model.opt.iterations, model.opt.ls_iterations = 100, 50
report("iterations=100, ls_iterations=50")

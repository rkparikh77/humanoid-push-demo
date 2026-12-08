"""Export reference traces from humanoid-zoo's verified Python adapter for the browser parity test.

Run with humanoid-zoo's environment (mujoco 4.1.0, onnxruntime 1.32.0), nothing is written there:

    PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=../humanoid-zoo/src ../humanoid-zoo/.venv/bin/python tools/export_reference.py

Writes tests/reference/model.json (compiled-model fingerprint) and one JSON per case with, for every
20 ms control step, everything mj_step depends on (qpos, qvel, qacc_warmstart, time), the observation
fed to the policy, the gait phase, the raw action and the joint targets that reached data.ctrl.
Trace episodes start from the keyframe with no joint noise (the browser cannot reproduce numpy's RNG);
each outcome is also checked over seeds 0-5 with the harness's usual start-pose noise.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

from humanoid_zoo import GapRig, Push
from humanoid_zoo.adapters import controller_class
from humanoid_zoo.sim import PUSH_DURATION

OUT = Path(__file__).resolve().parent.parent / "tests" / "reference"
NAME = "playground-t1"
WALK, ONSET_STEP, WATCH_STEPS = (0.5, 0.0, 0.0), 150, 200  # push at 3.0 s, watch 4 s, as in the scorecard
SEEDS = range(6)

# name -> episode. mode "torso" is the harness push; "com" is the same impulse shared among all bodies by mass.
CASES = {
    "walk": dict(command=WALK, steps=350),
    "stand": dict(command=(0.0, 0.0, 0.0), steps=150),
    "walk_fast": dict(command=(1.0, 0.0, 0.0), steps=150),
    "torso_small": dict(command=WALK, steps=350, push=dict(dv=0.2, deg=0.0, mode="torso")),
    "torso_big": dict(command=WALK, steps=350, push=dict(dv=1.2, deg=0.0, mode="torso")),
    "com_big": dict(command=WALK, steps=350, push=dict(dv=1.2, deg=0.0, mode="com")),
    "delay30": dict(command=WALK, steps=350, delay_ms=30.0),
    "delay40": dict(command=WALK, steps=350, delay_ms=40.0),
    "delay100": dict(command=WALK, steps=350, delay_ms=100.0),
}
# The upstream model stops its contact solver after 3 iterations, which makes one sim step jump by ~1e-3
# when the state changes by 1e-13 (tools/sensitivity_check.py). These repeats let the solver converge, so a
# native and a WebAssembly build can be compared step by step to rounding error.
CONVERGED = dict(iterations=100, ls_iterations=50)
CASES |= {f"{k}_converged": dict(CASES[k], solver=CONVERGED) for k in ("walk", "torso_big", "com_big", "delay30")}


def com_push(rig, onset_s: float, dv: float, deg: float):
    """A pre_step hook: force m_b * dv / 0.1 s on every body b for exactly 0.1 s, direction fixed in the
    heading frame at onset. Same disturbance as examples/kick_vs_push.py "spread push", timed per sim step."""
    model = rig.model
    dt = model.opt.timestep
    first, n, state = round(onset_s / dt), round(PUSH_DURATION / dt), {"k": 0}

    def hook(model, data):
        k = state["k"]
        state["k"] += 1
        if k == first:
            ang = np.arctan2(data.xmat[rig.base][3], data.xmat[rig.base][0]) + np.deg2rad(deg)
            state["f"] = np.outer(model.body_mass[1:], [np.cos(ang), np.sin(ang), 0.0]) * dv / PUSH_DURATION
        if first <= k < first + n:
            data.xfrc_applied[1:, :3] = state["f"]
        elif k == first + n:
            data.xfrc_applied[1:, :3] = 0.0

    return hook


def run(rig: GapRig, case: dict, seed: int | None, record: dict | None = None):
    """One episode. seed None = exact keyframe start. Returns the Episode."""
    opt, upstream = rig._nominal.opt, (rig._nominal.opt.iterations, rig._nominal.opt.ls_iterations)
    opt.iterations, opt.ls_iterations = (case["solver"][k] for k in CONVERGED) if case.get("solver") else upstream
    try:
        return _run(rig, case, seed, record)
    finally:
        opt.iterations, opt.ls_iterations = upstream


def _run(rig: GapRig, case: dict, seed: int | None, record: dict | None):
    rig.set_gap({"action_delay": case["delay_ms"]} if case.get("delay_ms") else {})
    ctrl_dt = rig.inner.spec.ctrl_dt
    push, pushes = case.get("push"), []
    rig.pre_step = None
    if push and push["mode"] == "torso":
        pushes = [Push(ONSET_STEP * ctrl_dt, push["dv"], push["deg"])]
    elif push:
        rig.pre_step = com_push(rig, ONSET_STEP * ctrl_dt, push["dv"], push["deg"])
    on_step = None
    inner = rig.inner
    if record is not None:
        rows = record.setdefault("steps", [])
        observe, session = inner.observe, inner._session

        def rec_observe(model, data):  # called once at the start of every control step
            rows.append(dict(time=data.time, qpos=data.qpos.tolist(), qvel=data.qvel.tolist(),
                             warm=data.qacc_warmstart.tolist(), phase=inner._phase.tolist()))
            return observe(model, data)

        class Session:
            def run(self, names, feed):
                out = session.run(names, feed)
                rows[-1]["obs"] = feed["obs"][0].tolist()
                rows[-1]["action"] = out[0][0].tolist()
                return out

        def on_step(model, data, force):
            rows[-1]["ctrl"] = data.ctrl.tolist()

        inner.observe, inner._session = rec_observe, Session()
    try:
        kw = dict(init_noise=0.0) if seed is None else {}
        return rig.run(case["steps"] * ctrl_dt, case["command"], seed or 0, pushes=pushes, on_step=on_step, **kw)
    finally:
        if record is not None:
            inner.observe, inner._session = observe, session
            del inner.__dict__["observe"]  # back to the class method


def fingerprint(rig: GapRig) -> dict:
    m = rig.model
    key = m.keyframe("home")
    return dict(
        mujoco=mujoco.__version__, nq=m.nq, nv=m.nv, nu=m.nu, nbody=m.nbody, ngeom=m.ngeom, nsensordata=m.nsensordata,
        timestep=m.opt.timestep, integrator=int(m.opt.integrator), iterations=m.opt.iterations,
        ls_iterations=m.opt.ls_iterations, disableflags=int(m.opt.disableflags),
        body_mass=m.body_mass.tolist(), body_inertia=m.body_inertia.ravel().tolist(),
        key_qpos=key.qpos.tolist(), kp=m.actuator_gainprm[:, 0].tolist(), dof_damping=m.dof_damping.tolist(),
        dof_armature=m.dof_armature.tolist(), geom_friction=m.geom_friction.ravel().tolist(),
        nominal_mass=rig.nominal_mass, start_height=rig.start_height, com_height=rig.com_height,
        push_arm=rig.push_arm, base_body=rig.base, torso_body=rig.torso, substeps=rig.substeps,
    )


def main():
    rig = GapRig(controller_class(NAME)())
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "model.json").write_text(json.dumps(fingerprint(rig)))
    summary = {}
    for name, case in CASES.items():
        rec: dict = {}
        ep = run(rig, case, None, rec)
        seeded = [bool(run(rig, case, s).fell) for s in SEEDS]
        robust = all(f == seeded[0] for f in seeded) and seeded[0] == bool(ep.fell)
        rec.update(case=dict(case, onset_step=ONSET_STEP), fell=bool(ep.fell), fall_time=ep.fall_time,
                   seeded_fell=seeded, robust=robust,
                   final_pos=ep.pos[-1].tolist(), mean_vx_last_2s=float(ep.vel[-100:, 0].mean()))
        (OUT / f"{name}.json").write_text(json.dumps(rec))
        summary[name] = dict(fell=rec["fell"], fall_time=round(ep.fall_time, 2), seeded_fell=sum(seeded),
                             seeds=len(seeded), robust=robust, steps=len(rec["steps"]))
        print(name, summary[name], flush=True)
    (OUT / "summary.json").write_text(json.dumps(summary, indent=1))
    if not all(s["robust"] for s in summary.values()):
        sys.exit("an outcome case is not the same across seeds; pick a clearer case")


if __name__ == "__main__":
    main()

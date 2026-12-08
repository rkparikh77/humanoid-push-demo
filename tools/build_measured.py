"""Build assets/t1/measured.json: the humanoid-zoo numbers the page shows next to the visitor's push.

    PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=../humanoid-zoo/src ../humanoid-zoo/.venv/bin/python tools/build_measured.py

- torso push: copied from humanoid-zoo/scorecard.json (40 trials per size: 4 directions x 10 seeds),
  and re-run here first to check this machine reproduces it exactly.
- centre-of-mass push: run here with the same seeds, onsets, sizes and directions, so the two tables pair up.
- action delay: 10 s walk at 0.5 m/s, seeds 0-9, as in humanoid-zoo's atlas (ATLAS.md, "Delay in control steps").
"""
import json
from pathlib import Path

import numpy as np

from export_reference import NAME, com_push
from humanoid_zoo import GapRig, Push
from humanoid_zoo.adapters import controller_class
from humanoid_zoo.protocol import PUSH_DELTA_VS, PUSH_DIRECTIONS, PUSH_MODES, PUSH_ONSET, PUSH_WATCH

ROOT = Path(__file__).resolve().parent.parent
SEEDS = 10
COM_SIZES = PUSH_DELTA_VS + (1.8, 2.0)
DELAYS_MS = (0, 20, 40, 50, 60, 80, 100)

zoo = next(r for r in json.loads((ROOT.parent / "humanoid-zoo" / "scorecard.json").read_text()) if r["controller"] == NAME)
rig = GapRig(controller_class(NAME)())
out = {"robot": zoo["robot"], "controller": NAME, "mass_kg": rig.nominal_mass, "push_arm_m": rig.push_arm,
       "com_height_m": rig.com_height, "trials_per_size": SEEDS * len(PUSH_DIRECTIONS), "torso": {}, "com": {}}

for mode, cmd in PUSH_MODES.items():
    onsets = [np.random.default_rng([s, 1]).uniform(*PUSH_ONSET) for s in range(SEEDS)]
    torso = [sum(not rig.run(onsets[s] + PUSH_WATCH, cmd, s, pushes=[Push(onsets[s], dv, d)]).fell
                 for d in PUSH_DIRECTIONS for s in range(SEEDS)) for dv in PUSH_DELTA_VS]
    published = [lv["survived"] for lv in zoo["push"][mode]["levels"]]
    assert torso == published, (mode, torso, published)  # this machine reproduces the published scorecard
    out["torso"][mode] = {"sizes": list(PUSH_DELTA_VS), "survived": torso, "largest": zoo["push"][mode]["max_delta_v"]}
    com = []
    for dv in COM_SIZES:
        n = 0
        for d in PUSH_DIRECTIONS:
            for s in range(SEEDS):
                rig.pre_step = com_push(rig, onsets[s], dv, d)
                n += not rig.run(onsets[s] + PUSH_WATCH, cmd, s).fell
        com.append(int(n))
    rig.pre_step = None
    out["com"][mode] = {"sizes": list(COM_SIZES), "survived": com}
    print(mode, "torso", torso, "com", com, flush=True)

survived = []
for ms in DELAYS_MS:
    rig.set_gap({"action_delay": ms})
    survived.append(sum(not rig.run(10.0, (0.5, 0.0, 0.0), s).fell for s in range(SEEDS)))
out["delay"] = {"ms": list(DELAYS_MS), "survived": survived, "trials": SEEDS, "boundary_ms": [57.5, 58.1]}  # bisection bracket from ATLAS.md
print("delay", survived)
(ROOT / "assets" / "t1" / "measured.json").write_text(json.dumps(out, indent=1))

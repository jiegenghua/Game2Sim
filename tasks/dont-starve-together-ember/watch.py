import itertools
import json
import math
import random
import sys

import mujoco as mj
import numpy as np

from cast import FIRES
from station import build, reset

DAWN = 212.0
BONUS = 105.0
START = np.array([40.0, 72.0, 98.0])


def scene(seed):
    rng = random.Random(seed)
    rng.randint(-9, 9)  # Keep scenery consistent with the published pilot seeds.
    rocks = [
        (rng.uniform(-2.8, 2.8), rng.uniform(1.32, 2.83), rng.uniform(0.13, 0.25))
        for _ in range(7)
    ]
    rocks.append((rng.uniform(-0.35, 0.35), 2.32, 0.24))
    layout = {"seed": seed, "rocks": rocks}
    r = random.Random(778 + seed)
    layout["wood"] = [
        (x - gap + r.uniform(-0.012, 0.012), r.uniform(-0.572, -0.398))
        for x in FIRES
        for gap in [0.51, 0.71]
    ]
    return layout


def run(seed, policy):
    if policy not in ("guard", "nearest", "no-burn"):
        raise ValueError("Expected guard, nearest or no-burn")
    if not __debug__:
        raise RuntimeError("Simulation checks require assertions")
    layout = scene(seed)
    m = build(layout)
    d = reset(m)
    d.qpos[0] = -0.51
    mj.mj_forward(m, d)
    expiry = START.copy()
    used = set()
    shots = []
    events = []
    delivered = [0] * 3

    class Lost(Exception):
        pass

    def step(n, action):
        for _ in range(n):
            mj.mj_step(m, d)
            if round(d.time * 500) % 25 == 0:
                shots.append((d.time, d.qpos.copy(), expiry.copy(), action, site))
            if policy != "no-burn" and min(expiry) <= d.time:
                raise Lost

    def drive(x, action):
        for k in range(24000):
            e = x - d.qpos[0]
            if abs(e) < 0.0025:
                break
            u = np.clip(110 * e, -min(6, k * 0.018), min(6, k * 0.018))
            turn = np.clip(-35 * d.qpos[6], -1, 1)
            d.ctrl[:2] = [u - turn, u + turn]
            step(1, action)
        else:
            raise RuntimeError("drive timeout")
        d.ctrl[:2] = 0
        step(180, action)

    def lift(v, n, action):
        start = d.ctrl[2]
        for j in range(n):
            d.ctrl[2] = start + (v - start) * (j + 1) / n
            step(1, action)

    site = 1
    try:
        lift(0.54, 500, "SURVEY")
        while min(expiry) <= DAWN:
            # Replan after every delivery. Estimate route times for every pending order.
            pending = [j for j in range(3) if expiry[j] <= DAWN and delivered[j] < 2]

            def score(order):
                t = d.time
                x = d.qpos[0]
                late = -1e9
                first = 0
                for n, j in enumerate(order):
                    px = layout["wood"][2 * j + delivered[j]][0]
                    t += (abs(x - px) + abs(FIRES[j] + 0.021 - px)) / 0.096 + 10
                    late = max(late, t - expiry[j])
                    x = FIRES[j] + 0.021
                    if n == 0:
                        first = t
                return (first, t) if policy != "guard" else (max(0, late), t, late)

            site = min(itertools.permutations(pending), key=score)[0]
            i = 2 * site + delivered[site]
            name = f"item{i}"
            x, y = layout["wood"][i]
            drive(x, "FIND WOOD")
            d.ctrl[3] = np.clip(-y + d.qpos[1] - 0.121, 0.22, 0.51)
            lift(0.155, 870, "REACH")
            step(350, "ALIGN")
            d.ctrl[7] = -0.006
            step(350, "GRASP")
            for pad in ["rubber_tip_left", "rubber_tip_right"]:
                assert any(
                    {m.body(m.geom(g).bodyid[0]).name for g in c.geom} == {pad, name}
                    for c in d.contact
                ), (pad, name)
            lift(0.355, 430, "LIFT")
            d.ctrl[3] = 0.42
            lift(0.54, 430, "LIFT")
            step(310, "LIFT")
            assert d.body(name).xpos[2] > 0.3
            drive(FIRES[site] + 0.021 + [-0.046, 0.046][delivered[site]], "CARRY")
            assert d.body(name).xpos[2] > 0.29
            d.ctrl[7] = 0.021
            step(430, "REFUEL")
            p = d.body(name).xpos
            assert (
                i not in used
                and np.linalg.norm(p[:2] - [FIRES[site], -0.539]) < 0.2
                and p[2] < 0.17
            ), p
            used.add(i)
            delivered[site] += 1
            expiry[site] += BONUS
            events.append((round(d.time, 3), site, i))
            print(events[-1], expiry, flush=True)
        step(math.ceil((DAWN - d.time) * 500), "GUARD")
        assert d.time >= DAWN and min(expiry) > DAWN
        lost = -1
    except Lost:
        lost = int(np.argmin(expiry))
        shots.append((d.time, d.qpos.copy(), expiry.copy(), "EXTINGUISHED", lost))
    print("end", d.time, lost, flush=True)
    root = f"{policy}-{seed}"
    np.savez_compressed(
        root + ".npz",
        q=[s[1] for s in shots],
        t=[s[0] for s in shots],
        deadlines=[s[2] for s in shots],
        action=[s[3] for s in shots],
        target=[s[4] for s in shots],
    )
    with open(root + ".json", "w") as report:
        json.dump(
            {
                "lost": lost,
                "events": events,
                "end": d.time,
                "survivors": 6 if lost < 0 else 4,
            },
            report,
            indent=2,
        )


if __name__ == "__main__":
    run(int(sys.argv[1]), sys.argv[2])

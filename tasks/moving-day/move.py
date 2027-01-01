from house import *
import json, sys

TAU = 2 * math.pi


def ready(i, who):
    return len(set(who)) == len(who) == (2 if i < 2 else 1) and set(who) <= {0, 1}


def ease(t):
    return t * t * (3 - 2 * t)


class Move:
    def __init__(self, parallel=True):
        self.m = assemble()
        self.d = mj.MjData(self.m)
        self.parallel = parallel
        self.xy = np.array([[-4.36, -2.0, 0.0], [-4.36, 1.0, 0.0]])
        self.z = np.ones(2) * 1.036
        self.t = 0
        self.done = set()
        self.frames = []
        self.events = []
        self.phase = np.zeros(2)
        self.robot = np.array(
            [
                [
                    self.m.joint(f"{i}_{s}_{j}").qposadr[0]
                    for s in ("left", "right")
                    for j in [
                        "hip_pitch",
                        "knee",
                        "ankle",
                        "hip_roll",
                        "elbow",
                        "shoulder_pitch",
                    ]
                ]
                for i in range(2)
            ]
        )
        self.grips = np.array(
            [
                [self.m.site(f"grip{i}{s}").id for s in ["left", "right"]]
                for i in range(2)
            ]
        )
        self.attach = {}
        self.bed = False
        self.err = 0

    def pose(self, speed, heading):
        m, d = self.m, self.d
        for i, (x, y, a) in enumerate(self.xy):
            d.mocap_pos[i] = [x, y, self.z[i]]
            d.mocap_quat[i] = [math.cos(a / 2), 0, 0, math.sin(a / 2)]
            self.phase[i] += speed[i] * 0.004 * TAU / 0.94
            for j in range(2):
                swing = math.sin(self.phase[i] + j * math.pi) * min(1, speed[i] / 0.6)
                bent = math.acos(np.clip((self.z[i] - 0.2442) / 0.8, 0, 1))
                pitch = 0.25 * swing * math.cos(heading[i] - a)
                roll = 0.19 * swing * math.sin(heading[i] - a)
                bend = bent + 0.13 * max(0, swing)
                d.qpos[self.robot[i, j * 6 : j * 6 + 6]] = [
                    -bend - pitch,
                    2 * bend,
                    -bend + pitch,
                    roll,
                    0.72,
                    0,
                ]
        d.qvel[:38] = 0
        mj.mj_forward(m, d)

    def tick(self, speed, heading, label):
        m, d = self.m, self.d
        self.pose(speed, heading)
        d.xfrc_applied[:] = 0
        d.qfrc_applied[:] = 0
        for i, who in self.attach.items():
            b = d.body("table" + str(i))
            mass = m.body(b.id).subtreemass[0]
            grips = d.site_xpos[self.grips[list(who)]].mean(axis=1)
            target = grips.mean(axis=0)
            if i >= 2:
                target[0] += 0.389
            e = target - b.xpos
            self.err = max(self.err, np.linalg.norm(e))
            assert np.linalg.norm(e) < 0.085, (i, e)
            v = d.qvel[m.jnt_dofadr[m.body_jntadr[b.id]] :][:6]
            # A compliant lifting fixture supports the load at its centre of mass.
            d.xfrc_applied[b.id, :3] = mass * (1800 * e - 75 * v[:3] + [0, 0, 9.81])
            rot = np.zeros(3)
            mj.mju_quat2Vel(rot, b.xquat, 1.0)
            d.xfrc_applied[b.id, 3:] = -100 * rot - 9 * v[3:]
        if self.bed:
            for i in range(2):
                p = d.site_xpos[self.grips[i, 1 - i]]
                j = d.joint(f"pleat{i}_13")
                dx = d.body(f"quilt{i}_13").xpos[0] - p[0]
                d.qfrc_applied[m.joint(f"pleat{i}_13").dofadr[0]] = np.clip(
                    320 * dx - 8 * j.qvel[0], -28, 28
                )
        if self.t % 10 == 0:
            self.frames.append(
                (
                    d.qpos.copy(),
                    d.mocap_pos.copy(),
                    d.mocap_quat.copy(),
                    label,
                    len(self.done),
                    self.t * 0.004,
                )
            )
        mj.mj_step(m, d)
        self.t += 1

    def go(self, targets, label, sec=None, height=None, rate=1.22):
        start = self.xy.copy()
        end = start.copy()
        z0 = self.z.copy()
        z1 = self.z.copy()
        for i, pos in targets.items():
            end[i] = pos
        if height:
            for i, z in height.items():
                z1[i] = z
        delta = end - start
        delta[:, 2] = (delta[:, 2] + math.pi) % TAU - math.pi
        dist = np.linalg.norm(delta[:, :2], axis=1)
        heading = np.arctan2(delta[:, 1], delta[:, 0])
        n = math.ceil(
            250
            * (sec or max(0.42, max(dist) * 1.5 / rate, max(abs(delta[:, 2])) / 2.6))
        )
        for k in range(n):
            t = (k + 1) / n
            u = ease(t)
            self.xy = start + delta * u
            self.z = z0 + (z1 - z0) * u
            self.tick(dist * 6 * t * (1 - t) / (n * 0.004), heading, label)

    def job(self, jobs):
        assert not self.attach
        pick = {}
        drop = {}
        for i, who in jobs.items():
            assert ready(i, who) and i not in self.done
            for j, h in enumerate(who):
                assert h not in pick
                side = 2 * j - 1
                pt = (
                    (START, ROWS[i] + side * 1.169, -side * math.pi / 2)
                    if i < 2
                    else (START - 0.624, ROWS[i], 0.0)
                )
                pick[h] = pt
                drop[h] = (pt[0] + END - START, *pt[1:])
        label = (
            "TEAM LIFT" if min(jobs) < 2 else "PARALLEL" if len(jobs) > 1 else "SOLO"
        )
        self.go(pick, "APPROACH")
        self.go({}, "COUPLE", 0.8, {h: 0.888 for h in pick})
        for i, who in jobs.items():
            for j, h in enumerate(who):
                g = self.d.site_xpos[self.grips[h]].mean(axis=0)
                expected = (
                    [START, ROWS[i] + (2 * j - 1) * 0.934, 0.779]
                    if i < 2
                    else [START - 0.389, ROWS[i], 0.779]
                )
                assert np.linalg.norm(g - expected) < 0.024, (g, expected)
        self.attach = jobs
        self.go({}, "LIFT", 0.88, {h: 1.036 for h in pick})
        self.go(drop, label, rate=0.94 if min(jobs) < 2 else 1.12)
        self.go({}, "LOWER", 0.86, {h: 0.891 for h in pick})
        self.attach = {}
        self.go({}, "RELEASE", 0.62, {h: 1.036 for h in pick})
        for i in jobs:
            p = self.d.body(f"table{i}").xpos
            assert np.linalg.norm(p - [END, ROWS[i], 0.781]) < 0.04, p
            self.done.add(i)
        self.events.append((list(jobs), self.d.time))
        print(label, self.d.time, flush=True)

    def run(self):
        self.go({}, "READY", 0.45)
        self.job({0: (0, 1)})
        self.go({i: (1.61, self.xy[i, 1], math.pi) for i in (0, 1)}, "CLEAR")
        self.go(
            {i: (1.61, ROWS[1] + (2 * i - 1) * 1.169, math.pi) for i in (0, 1)},
            "RETURN",
        )
        self.go({i: (-1.8, self.xy[i, 1], math.pi) for i in (0, 1)}, "RETURN")
        self.job({1: (0, 1)})
        self.go({i: (1.68, self.xy[i, 1], math.pi) for i in (0, 1)}, "CLEAR")
        self.go({0: (1.68, -1.59, math.pi), 1: (1.68, 1.59, math.pi)}, "RETURN")
        self.go({0: (-3.62, -1.59, math.pi), 1: (-3.62, 1.59, math.pi)}, "RETURN")
        if self.parallel:
            self.job({2: (0,), 3: (1,)})
        else:
            self.job({2: (0,)})
            self.job({3: (1,)})
        self.go({0: (1.7, 0, math.pi), 1: (1.8, 1.55, 0)}, "CLEAR")
        self.go({0: (-2.2, 0, math.pi), 1: (3.62, 1.55, 0)}, "RETURN")
        self.go({0: (-2.2, -0.69, math.pi)}, "APPROACH")
        self.go({0: (-3.62, -0.69, math.pi)}, "APPROACH")
        self.job({4: (0,)})
        self.go({0: (1.61, -1.6, 0)}, "CLEAR")
        self.go({0: (3.68, -1.6, 0)}, "BEDROOM")
        assert len(self.done) == 5
        self.go(
            {
                i: (5.481 - 0.2135, (2 * i - 1) * 1.023, (1 - 2 * i) * math.pi / 2)
                for i in (0, 1)
            },
            "BEDROOM",
        )
        self.go({}, "GRIP HEM", 0.85, {0: 0.901, 1: 0.901})
        self.bed = True
        self.go(
            {i: (4.15 - 0.2135, *self.xy[i, 1:]) for i in (0, 1)}, "SPREAD QUILT", 3.6
        )
        self.go({}, "SMOOTH", 0.6)
        self.bed = False
        self.go({}, "SETTLE", 0.9, {0: 1.036, 1: 1.036})
        edges = [self.d.body(f"quilt{i}_13").xpos[0] for i in (0, 1)]
        print("edges", edges, "max tracking", self.err, "time", self.d.time)
        assert max(edges) < 4.23 and abs(edges[0] - edges[1]) < 0.05
        self.go({}, "COMPLETE", 0.5)
        return self.events, self.d.time - 0.5


if __name__ == "__main__":
    parallel = "serial" not in sys.argv
    env = Move(parallel)
    events, duration = env.run()
    prefix = "parallel" if parallel else "serial"
    np.savez_compressed(
        prefix + ".npz",
        **dict(
            zip(
                ["q", "pos", "quat", "phase", "count", "time"],
                map(np.asarray, zip(*env.frames)),
            )
        ),
    )
    json.dump(
        dict(events=events, seconds=duration), open(prefix + ".json", "w"), indent=2
    )

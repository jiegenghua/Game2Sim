import json
import sys

import numpy as np

from .move import Move
from policies.plans import play


if __name__ == "__main__":
    parallel = "serial" not in sys.argv
    env = Move(record=True)
    events, duration = play(env, "parallel" if parallel else "serial")
    env.frames = [
        (np.r_[f[0], env.folded] if len(f[0]) < env.m.nq else f[0], *f[1:])
        for f in env.frames
    ]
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
        dict(
            events=events,
            seconds=duration,
            before=env.before,
            after=env.after,
            grip_error=env.cloth.gap,
        ),
        open(prefix + ".json", "w"),
        indent=2,
    )

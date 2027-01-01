from move import Move, ready, ROWS, END
from verify import verify
import numpy as np


def test(parallel):
    e = Move(parallel)
    for wrong in [{0: (0,)}, {1: (1,)}, {0: (0, 0)}, {2: (0, 1)}, {2: (0,), 3: (0,)}]:
        try:
            e.job(wrong)
        except AssertionError:
            pass
        else:
            raise RuntimeError("illegal assignment accepted")
        assert e.t == 0
    events, duration = e.run()
    for i, y in enumerate(ROWS):
        b = e.d.body("table" + str(i))
        assert np.linalg.norm(b.xpos - [END, y, 0.781]) < 0.025
        assert np.linalg.norm(b.cvel) < 0.01
        assert abs(b.xquat[0]) > 0.999
    for s in range(2):
        x = [e.d.body(f"quilt{s}_{j}").xpos[0] for j in range(14)]
        print("Quilt", s, np.round(x, 3))
        assert max(abs(np.diff(x))) < 0.146 and x[-1] < 4.23
    assert sorted(i for _, _, load in e.passages for i in load) == list(range(5))
    assert 0.002 < e.min_clearance < 0.1
    assert e.err < 0.06
    return duration


if __name__ == "__main__":
    verify()
    a, b = test(True), test(False)
    assert a < b
    print(f"Parallel {a:.3f} s, serial {b:.3f} s, saved {(b - a) / b:.1%}")

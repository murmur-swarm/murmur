"""Protocol level: the controller / timing reference falls silent at 10 s of 20 s.
Rate of new ranges between the remaining drones before and after (1 m/s, 3 seeds).
(The closed-loop version needs the member timeout, which Murmur's engine applies only
in its cycle-synchronous mode, not in the per-step mode of the host variants.)
usage: python3 experiments/ieee4z_ctrl_loss.py > results/ieee4z/ctrl_loss.txt"""
import numpy as np

from experiments.compare_protocols import make_positions
from srbaseline.ieee4z import IEEE4zMedium
from srbaseline.medium import MediumConfig

CTRL, T_FAIL, T_END = 2, 10.0, 20.0
VARIANTS = (("Murmur schedule (beacon, holdover)", dict(schedule="balanced", control="beacon")),
            ("4z one-to-many + reports", dict(schedule="o2m", control="rcm")),
            ("4z one-to-many + reports, hand-over 0.1 s", dict(schedule="o2m", control="rcm", handover_s=0.1)))

print(f"controller/reference = drone {CTRL + 1}, silent from {T_FAIL} s; pairs among the remaining drones")
print(f"{'variant':44} {'N':>3} {'pair Hz before':>15} {'after':>8} {'gap s':>7}")
for n in (6, 8, 10):
    for name, kw in VARIANTS:
        bef, aft, gaps = [], [], []
        for seed in (1, 2, 3):
            m = IEEE4zMedium(n, make_positions(n, seed, 1.0), MediumConfig(seed=seed, capture_probability=0.7),
                             sharing="shared", controller=CTRL, **kw)
            m.begin(0.0)
            pairs = n * (n - 1) / 2
            got = {"b": 0, "a": 0}
            t, last = 0.0, None
            longest = 0.0
            while t < T_END:
                t += 0.01
                if t >= T_FAIL:
                    m.silenced = {CTRL}
                for copy, r, tk in m.step_until(t):
                    if copy != r.responder - 1:          # count each range once (at its responder)
                        continue
                    if CTRL in (r.responder - 1, r.initiator - 1):
                        continue
                    if 2.0 <= tk < T_FAIL:
                        got["b"] += 1
                    elif tk >= T_FAIL:
                        got["a"] += 1
                        if last is not None:
                            longest = max(longest, tk - last)
                        last = tk
                    if tk < T_FAIL:
                        last = tk
            if last is None or last < T_END - 1.0:
                longest = max(longest, T_END - (last if last is not None else T_FAIL))
            rem = (n - 1) * (n - 2) / 2
            bef.append(got["b"] / rem / (T_FAIL - 2.0))
            aft.append(got["a"] / rem / (T_END - T_FAIL))
            gaps.append(longest)
        print(f"{name:44} {n:3d} {np.mean(bef):15.2f} {np.mean(aft):8.2f} {np.max(gaps):7.2f}")

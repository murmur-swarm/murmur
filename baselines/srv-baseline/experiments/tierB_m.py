"""Tier B2/B3 (Dec 14, 2026): which difference makes Murmur's firmware model (M) worse than its
schedule in the host engine (M_h), with and without frame loss?

M differs from M_h in three ways (paper, Section 7.5): the physical link model (L), the
cycle-synchronous update (U), and inertial data in the reports (I). Each variant below switches
some of them to M_h's setting inside Murmur's own Python engine:
  M        paper preset (link model, cycle update, inertial data in reports)
  M-I      ideal inertial sharing
  M-U      immediate (per-range) update
  M-L      no physical link model: Gaussian 5-cm range noise as in the host medium
  M-LU     L and U
  M-LUI    L, U and I
  M-LUI0   as M-LUI, without the preset's 0.5 % base frame loss (loss-0 cells only)
  M_h      Murmur's schedule in the 4z engine (campaign_4z variant murmur-host)
Runs: ring:10 and ring:12, hold 60 s, known start, 10 seeds, added frame loss 0, 5, 10 %.
Same code path as campaign_4z.run_closed (A / B experiments); M and M_h at N = 10 must reproduce
the published campaign_4z.jsonl rows exactly (runs are deterministic).

usage (from srv-baseline, MURMUR_PATH set):
  PYTHONPATH=$PWD python3 experiments/tierB_m.py OUT.jsonl [--jobs N] [--seeds 10] [--dur 60]
      [--sizes 10,12] [--losses 0,0.05,0.1] [--variants M,M-L,...]
Resumable: finished (variant, structure, loss, seed) rows are skipped.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from multiprocessing import Pool

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

LINK_OFF = dict(link_model=False, range_noise_std=0.05)
VARIANTS = {
    "M": ("murmur", {}),
    "M-I": ("murmur", dict(imu_sharing="ideal")),
    "M-U": ("murmur", dict(swarm_update_mode="immediate")),
    "M-L": ("murmur", dict(LINK_OFF)),
    "M-LU": ("murmur", dict(LINK_OFF, swarm_update_mode="immediate")),
    "M-LUI": ("murmur", dict(LINK_OFF, swarm_update_mode="immediate", imu_sharing="ideal")),
    "M-LUI0": ("murmur", dict(LINK_OFF, swarm_update_mode="immediate", imu_sharing="ideal")),
    "M_h": ("murmur-host", {}),
}


def run(j):
    from experiments import campaign_4z as C
    import srbaseline.closed_loop  # noqa: F401  (puts Murmur on sys.path)
    from simulator.experiments import campaign
    base, extra = VARIANTS[j["tierB"]]
    extra = dict(extra)
    if j["tierB"] == "M-LUI0":
        if j["loss"] > 0:
            return None
        extra["ranging_frame_loss"] = 0.0
    orig = campaign.make_case

    def make_case(*a, **kw):
        kw.update(extra)
        return orig(*a, **kw)

    campaign.make_case = make_case
    t0 = time.perf_counter()
    try:
        row = C.run_closed(dict(j, variant=base))
    except Exception as exc:
        row = dict(j, variant=base, error=f"{type(exc).__name__}: {exc}"[:300])
    finally:
        campaign.make_case = orig
    row["tierB"] = j["tierB"]
    row["tierB_overrides"] = {k: v for k, v in extra.items()}
    row["wall_s"] = round(time.perf_counter() - t0, 1)
    return row


def key(r):
    return (r["tierB"], r["structure"], float(r["loss"]), int(r["seed"]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--dur", type=float, default=60.0)
    ap.add_argument("--sizes", default="10,12")
    ap.add_argument("--losses", default="0,0.05,0.1")
    ap.add_argument("--variants", default=",".join(VARIANTS))
    a = ap.parse_args()
    done = set()
    if os.path.exists(a.out):
        for line in open(a.out):
            if line.strip():
                r = json.loads(line)
                if "error" not in r:
                    done.add(key(r))
    J = []
    for loss in (float(x) for x in a.losses.split(",")):
        for n in (int(x) for x in a.sizes.split(",")):
            for v in a.variants.split(","):
                if v == "M-LUI0" and loss > 0:
                    continue
                for s in range(1, a.seeds + 1):
                    j = dict(exp="TB", tierB=v, structure=f"ring:{n}", scenario="hold", duration=a.dur,
                             loss=loss, dropout=False, seed=s)
                    if key(j) not in done:
                        J.append(j)
    # longest first: N = 12 and Murmur's own engine are the slow ones
    J.sort(key=lambda j: -(int(j["structure"].split(":")[1]) ** 2 * (1.0 if j["tierB"] == "M_h" else 2.0)))
    print(f"{len(J)} runs to do ({len(done)} done) on {a.jobs} workers", flush=True)
    t0 = time.time()
    with Pool(a.jobs, maxtasksperchild=4) as pool, open(a.out, "a") as fh:
        for i, row in enumerate(pool.imap_unordered(run, J), 1):
            if row is None:
                continue
            fh.write(json.dumps(row, default=str) + "\n")
            fh.flush()
            el = time.time() - t0
            print(f"[{i}/{len(J)} {el / 60:.0f} min, ~{el / i * (len(J) - i) / 60:.0f} min left] "
                  f"{row['tierB']} {row['structure']} loss {row['loss']} s{row['seed']} "
                  f"conv={row.get('converged')} rms={row.get('final_rms_m')}"
                  + (f" ERROR {row['error']}" if "error" in row else ""), flush=True)


if __name__ == "__main__":
    main()

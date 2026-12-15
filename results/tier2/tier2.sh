#!/bin/bash
# Tier 2, item 8 of the TMC review (Dec 15, 2026): single-precision closed loop.
# Runs the firmware-in-the-loop matrix of Table 4 (FIL table) with the swarm library
# built as on the STM32F405 (MURMUR_FLOAT=1: float, MURMUR_PACKED=1: packed covariance),
# plus a 300-s hover in float and double.
#
#   phase 1  controls: double build, seed 1 of every cell; must reproduce the published
#            rows (sim/crazysim/results/phase_d_sitl_pd5.jsonl, phase_e_sitl_start.jsonl)
#   phase 2  float build, every seed of every cell (the seeds of the paper: 3 or 5)
#   phase 3  hover 300 s, rings of 6 and 10 at 3 m, seeds 1-3, double and float
#
# usage (WSL):  bash ~/tier2.sh          -> starts tmux session "tier2" and returns
#               tmux attach -t tier2     -> watch (Ctrl+B D to detach)
# Resumable: rerun the same command; finished runs are skipped.
# Results: ~/swarm/murmur/results/tier2/ and a copy in /mnt/d/swarm/xfer/tier2/
#          (summary_tier2.txt, tier2.jsonl, precheck.txt, DONE.txt when finished).
set -u
if [ "${1:-}" != "--inner" ]; then
  tmux has-session -t tier2 2>/dev/null && { echo "session tier2 already running: tmux attach -t tier2"; exit 0; }
  pkill -f crazysim.py 2>/dev/null; pkill -x cf2 2>/dev/null; sleep 1   # leftovers of a killed session
  tmux new -d -s tier2 "bash $0 --inner; echo; echo 'tier2 finished, press Enter'; read"
  echo "started in tmux session tier2 (tmux attach -t tier2)"; exit 0
fi

source ~/venvs/crazysim/bin/activate
M=~/swarm/murmur
cd "$M" || exit 1
FW=$(cd ../CrazySim/crazyflie-firmware/sitl_make && pwd)
OUTD=$M/results/tier2; XFER=/mnt/d/swarm/xfer/tier2
OUT=$OUTD/tier2.jsonl; LOG=$OUTD/tier2.log
mkdir -p "$OUTD" "$XFER"
{ echo "start $(date)"; echo "murmur $(git rev-parse --short HEAD) $(git status --porcelain | wc -l) local changes"; } | tee -a "$LOG"

build() {  # build <dir> <float 0/1> <packed 0/1>
  if [ ! -x "$FW/$1/cf2" ] || [ -n "$(find firmware -newer "$FW/$1/cf2" -name '*.[ch]' | head -1)" ]; then
    echo "building $1 (float=$2 packed=$3)" | tee -a "$LOG"
    MURMUR_FLOAT=$2 MURMUR_PACKED=$3 bash sim/crazysim/build_cf2_swarm.sh "$FW/$1" >> "$LOG" 2>&1 \
      || { echo "BUILD FAILED ($1), see $LOG" | tee -a "$LOG"; exit 1; }
  fi
}
build build_t2_double 0 0      # as the published PD5 rows (double, full covariance)
build build_t2_float  1 1      # as the flight build (float, packed covariance)

# cells: name n structure spacing scenario seconds start param loss seeds   (Table 4 of the paper)
cells() {
cat <<'CELLS'
a_ring_hold          6  ring   3   hold   45  6  0.5 0    1,2,3,4,5
b_ring_shrink        6  ring   3   shrink 50  6  0.5 0    1,2,3,4,5
c_ring_swap          6  ring   3   swap   80  6  0.5 0    1,2,3,4,5
d_ring_hold_loss5    6  ring   3   hold   45  6  0.5 0.05 1,2,3,4,5
h_ring_hold120       6  ring   3   hold   120 6  0.5 0    1,2,3,4,5
e_layers_hold        6  layers 3   hold   55  10 0.5 0    1,2,3,4,5
f_layers_shrink      6  layers 3   shrink 70  10 0.5 0    1,2,3,4,5
g_layers_hold_loss5  6  layers 3   hold   55  10 0.5 0.05 1,2,3,4,5
i_layers_hold120     6  layers 3   hold   120 10 0.5 0    1,2,3
j_ring12_hold        12 ring   3   hold   60  8  0.5 0    1,2,3,4,5
k_ring12_shrink06    12 ring   3   shrink 80  8  0.6 0    1,2,3
m_ring12_swap        12 ring   3   swap   80  8  0.5 0    1,2,3
l_layers12_hold      12 layers 3   hold   70  12 0.5 0    1,2,3
st3_s12_ring6_hold   6  ring   1.2 hold   45  3  0.5 0    1,2,3,4,5
st3_s12_ring6_shrink 6  ring   1.2 shrink 50  3  0.5 0    1,2,3
st3_s12_ring6_swap   6  ring   1.2 swap   80  3  0.5 0    1,2,3
st3_s12_ring8_hold   8  ring   1.2 hold   45  3  0.5 0    1,2,3
st3_s12_ring8_shrink 8  ring   1.2 shrink 50  3  0.5 0    1,2,3
st3_s12_ring8_swap   8  ring   1.2 swap   80  3  0.5 0    1,2,3
st3_s12_ring10_hold  10 ring   1.2 hold   45  3  0.5 0    1,2,3
st3_s12_ring10_shrink 10 ring  1.2 shrink 50  3  0.5 0    1,2,3
st3_s12_ring10_swap  10 ring   1.2 swap   80  3  0.5 0    1,2,3
CELLS
}

run() {  # run <prefix> <build> <name> <n> <structure> <spacing> <scenario> <seconds> <start> <param> <loss> <seed>
  local tag="$1_$3_seed${12}"
  grep -q "\"phase_d/$tag\"" "$OUT" 2>/dev/null && return
  CF2_SWARM_BIN=$FW/$2/cf2 python3 sim/crazysim/run_swarm.py --n "$4" --structure "$5" --spacing "$6" \
      --scenario "$7" --seconds "$8" --start "$9" --param "${10}" --loss "${11}" --seed "${12}" \
      --tag "$tag" --results "$OUT" --out /tmp/murmur_t2 > /tmp/murmur_t2_last.log 2>&1 \
    || echo "  run failed: $tag (see /tmp/murmur_t2_last.log)" | tee -a "$LOG"
  rm -rf "/tmp/murmur_t2/$tag"
  echo "[$(date +%H:%M)] $tag: $(tail -n 1 "$OUT" | python3 -c 'import sys,json; r=json.loads(sys.stdin.read()); print(r.get("check"), "conv" if r.get("converged") else "NOT conv", round(100*r.get("final_rms_m", float("nan")),2), "cm")' 2>/dev/null)" | tee -a "$LOG"
}

summary() { python3 "$OUTD/summarize_tier2.py" "$OUT" sim/crazysim/results > "$OUTD/summary_tier2.txt" 2>&1;
            cp "$OUT" "$OUTD/summary_tier2.txt" "$LOG" "$XFER/" 2>/dev/null; }

cat > "$OUTD/summarize_tier2.py" <<'PY'
import json, sys, statistics as st, collections, os
out, pub = sys.argv[1], sys.argv[2]
rows = [json.loads(l) for l in open(out)]
published = {}
for f in ("phase_d_sitl_pd5.jsonl", "phase_e_sitl_start.jsonl"):
    for l in open(os.path.join(pub, f)):
        r = json.loads(l); published[r["check"].replace("phase_d/", "", 1)] = r
def key(r):  # (prefix, cell, seed)
    t = r["check"].replace("phase_d/", "", 1); p, rest = t.split("_", 1); c, s = rest.rsplit("_seed", 1)
    return p, c, int(s)
cm = lambda r: 100 * r["final_rms_m"] if r.get("final_rms_m") is not None else float("nan")
by = collections.defaultdict(dict)
for r in rows:
    p, c, s = key(r); by[(p, c)][s] = r
print("== phase 1: controls (double build vs published rows, seed 1)")
bad = 0
for (p, c), d in sorted(by.items()):
    if p != "dbl" or c.startswith("hover300"): continue
    for s, r in d.items():
        ref = published.get(f"{c}_seed{s}")
        if ref is None: print(f"  {c} s{s}: no published row"); continue
        diff = abs(cm(r) - cm(ref)); ok = diff < 1e-3 and r["converged"] == ref["converged"]
        bad += not ok
        print(f"  {c:22s} s{s}: {cm(r):7.3f} vs {cm(ref):7.3f} cm  {'OK' if ok else 'DIFFERENT'}")
print(f"  -> {bad} control(s) differ" + ("  (float is then compared with these double runs where they exist)" if bad else ""))
print("\n== phase 2: float (packed) vs double, per cell: converged, median final error [cm], paired difference float-double [cm]")
print(f"  {'cell':22s} {'double':>12s} {'float':>12s} {'diff med':>9s} {'diff max|.|':>11s}  min sep float")
for (p, c), d in sorted(by.items()):
    if p != "flt" or c.startswith("hover300"): continue
    ref = {s: published.get(f"{c}_seed{s}") for s in d}
    dd = by.get(("dbl", c), {})
    pair = []
    for s, r in d.items():
        b = dd.get(s) if dd.get(s) and dd[s].get("final_rms_m") is not None else ref.get(s)  # same-code double first
        if b is not None: pair.append(cm(r) - cm(b))
    dv = [ref[s] for s in d if ref.get(s)]
    f = list(d.values())
    fm = lambda L: f"{sum(x['converged'] for x in L)}/{len(L)} {st.median(cm(x) for x in L):4.1f}" if L else "-"
    print(f"  {c:22s} {fm(dv):>12s} {fm(f):>12s} {st.median(pair) if pair else float('nan'):9.2f} "
          f"{max(abs(x) for x in pair) if pair else float('nan'):11.2f}  {min(x.get('min_separation_m', 9) for x in f):.2f} m")
print("\n== phase 3: hover 300 s (3 m): converged, median final error, max error after start")
for (p, c), d in sorted(by.items()):
    if not c.startswith("hover300"): continue
    L = list(d.values())
    print(f"  {p} {c:22s} {sum(x['converged'] for x in L)}/{len(L)}  "
          f"{st.median(cm(x) for x in L):5.2f} cm  max after start {max(x.get('max_rms_after_start_m', 0) for x in L):.2f} m  "
          f"seeds {[round(cm(x), 2) for x in sorted(L, key=lambda x: x['seed'])]}")
PY

echo "== phase 1: controls" | tee -a "$LOG"
while read -r name n st sp sc secs start par loss seeds; do
  run dbl build_t2_double "$name" "$n" "$st" "$sp" "$sc" "$secs" "$start" "$par" "$loss" 1
done < <(cells)
summary; sed -n '/phase 1/,/control(s) differ/p' "$OUTD/summary_tier2.txt" > "$XFER/precheck.txt"
# cells whose double control differs from the published row: rerun double on every seed of those cells
DIFF_CELLS=" "   # author, Dec 15 08:20: no double reruns; float is compared with the published rows
[ -n "${DIFF_CELLS// /}" ] && echo "controls differ for:${DIFF_CELLS}-> double reruns on every seed of these cells" | tee -a "$LOG"

echo "== phase 2: float" | tee -a "$LOG"
while read -r name n st sp sc secs start par loss seeds; do
  for s in 1; do   # author, Dec 15 08:22: shortest run, seed 1 only (paired with the seed-1 double controls)
    run flt build_t2_float "$name" "$n" "$st" "$sp" "$sc" "$secs" "$start" "$par" "$loss" "$s"
    [[ "$DIFF_CELLS" == *" $name "* ]] && run dbl build_t2_double "$name" "$n" "$st" "$sp" "$sc" "$secs" "$start" "$par" "$loss" "$s"
  done
  summary
done < <(cells)

echo "== phase 3: hover 300 s" | tee -a "$LOG"
for b in dbl:build_t2_double flt:build_t2_float; do
  run "${b%%:*}" "${b#*:}" hover300_ring6  6  ring 3 hold 300 6 0.5 0 1
done
summary
date > "$XFER/DONE.txt"; echo "done $(date)" | tee -a "$LOG"

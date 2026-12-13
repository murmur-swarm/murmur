#!/bin/bash
# Lockstep determinism check: replay a recorded flight twice with the same
# seed, at full speed, and require byte-identical trajectories.
#
# Usage: determinism_check.sh [n_drones=4] [seed=7]
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
N=${1:-4}; SEED=${2:-7}
OUT=${OUT_DIR:-/tmp/murmur_determinism}; mkdir -p "$OUT"
# Same recorded commands (takeoff 0.5 m, hover, land) for every drone.
python3 - "$HERE/fixtures/takeoff_hover_land_1cf.jsonl" "$OUT/cmds.jsonl" "$N" << 'PY'
import json, sys
src, dst, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
rows = [json.loads(l) for l in open(src) if l.strip()]
with open(dst, 'w') as f:
    for e in rows:
        for a in range(n):
            f.write(json.dumps({**e, 'agent': a}) + '\n')
PY
for r in 1 2; do
  RUN_DIR="$OUT/run$r" bash "$HERE/run_headless.sh" "$N" 600 --lockstep --fast \
    --sensor-noise --downwash --seed "$SEED" --replay "$OUT/cmds.jsonl" \
    --duration 14 --traj-out "$OUT/traj$r.csv" || { echo "run $r failed"; exit 1; }
done
h1=$(sha256sum "$OUT/traj1.csv" | cut -d' ' -f1); h2=$(sha256sum "$OUT/traj2.csv" | cut -d' ' -f1)
python3 - "$OUT/traj1.csv" << 'PY'
import sys, numpy as np
a = np.genfromtxt(sys.argv[1], delimiter=',', names=True)
for k in np.unique(a['agent']).astype(int):
    z = a['z'][a['agent'] == k]
    print(f"  drone {k}: max height {z.max():.3f} m, final {z[-1]:.3f} m")
PY
if [ "$h1" = "$h2" ]; then echo "PASS: identical trajectories ($h1)"; else echo "FAIL: trajectories differ"; exit 1; fi

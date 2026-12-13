#!/bin/bash
# SRv2 in CrazySim, Stage 1 campaign: hover and radial-oscillation runs, results to one JSONL.
# Runs are sequential (run_headless.sh uses fixed ports 19950+i and kills all cf2 processes).
# usage: crazysim/run_stage1.sh [seeds=3] [n=6] [seconds=40]      env: SWARM (default: parent of this repo)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
SEEDS=${1:-3}; N=${2:-6}; SEC=${3:-40}
OUT=$HERE/../results/crazysim/stage1_n${N}_s${SEEDS}_d${SEC}_$(date +%Y%m%d-%H%M).jsonl
mkdir -p "$(dirname "$OUT")"
for seed in $(seq 1 "$SEEDS"); do
  python3 "$HERE/run_srv2.py" --n "$N" --spacing 1.0 --seconds "$SEC" --seed "$seed" --results "$OUT"
  python3 "$HERE/run_srv2.py" --n "$N" --spacing 1.5 --seconds "$SEC" --seed "$seed" --osc 0.3 --osc-hz 0.5 --results "$OUT"
  python3 "$HERE/run_srv2.py" --n "$N" --spacing 1.5 --seconds "$SEC" --seed "$seed" --osc 0.3 --osc-hz 0.5 --medium ideal --results "$OUT"
done
echo "results: $OUT"

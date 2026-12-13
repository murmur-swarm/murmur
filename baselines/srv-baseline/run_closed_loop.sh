#!/bin/bash
# Closed loop (Murmur estimator + controller) fed by Murmur's protocol vs SRv2, all cores.
# Needs a Murmur checkout: MURMUR_PATH (default: the Murmur repository, ../..).
# usage: ./run_closed_loop.sh [seeds=10] [duration_s=60] [structures=ring:6,ring:10] [scenarios=hold]
#   scenarios: hold, swap (drones 1-2 exchange places at 20 s), shrink (to half size at 20 s);
#   use duration >= 100 s for swap/shrink
set -euo pipefail
cd "$(dirname "$0")"
# one math thread per job: the jobs already run in parallel, one per core; multi-threaded
# BLAS in every job oversubscribes the CPU and slows each run down by an order of magnitude
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
seeds=${1:-10}; dur=${2:-60}; structs=${3:-ring:6,ring:10}; scens=${4:-hold}
export MURMUR_PATH=${MURMUR_PATH:-$(cd ../.. && pwd)}   # the Murmur repository this folder is in
[ -d "$MURMUR_PATH/simulator" ] || { echo "Murmur not found at $MURMUR_PATH (set MURMUR_PATH to a checkout of https://github.com/murmur-swarm/murmur)"; exit 1; }
./build.sh srv2 40 ext1024 >/dev/null
python3 -c "import numpy, scipy, filterpy" 2>/dev/null || { echo "missing Python packages: sudo apt install -y python3-scipy && pip3 install --user --break-system-packages filterpy threadpoolctl"; exit 1; }
tag=$(date +%Y%m%d-%H%M)_$(echo "$structs" | tr ',:' '_-')_$(echo "$scens" | tr ',' '_')
out=results/closed_loop_${tag}_s${seeds}_d${dur}.jsonl      # unique name: never overwrites earlier results
mkdir -p results/logs
for sc in ${scens//,/ }; do for st in ${structs//,/ }; do for v in murmur srv2-local srv2-shared; do for s in $(seq 1 "$seeds"); do echo "$v $st $s $sc"; done; done; done; done |
  xargs -P "$(nproc --all)" -L 1 sh -c 'PYTHONPATH=$PWD python3 -c "
import json, sys
from experiments.closed_loop_compare import run_one
print(json.dumps(run_one(\"$0\", \"$1\", int(\"$2\"), '"$dur"', 3.0, \"$3\")))
" > "'"$out"'.tmp.$0.$1.$2.$3" 2> "results/logs/'"$(basename "$out")"'.$0.$1.$2.$3.err" || echo "FAILED $0 $1 $2 $3 (see results/logs/)"' || true
cat "$out".tmp.* > "$out"
n_ok=$(grep -c . "$out" || true); n_all=$(ls "$out".tmp.* | wc -l)
echo "$n_ok of $n_all runs produced a result"
[ "$n_ok" -lt "$n_all" ] && echo "first error:" && grep -h -m3 -E "Error|error" results/logs/"$(basename "$out")".*.err | head -3
rm -f "$out".tmp.*
echo "results: $out"
python3 experiments/summ_closed_loop.py "$out"

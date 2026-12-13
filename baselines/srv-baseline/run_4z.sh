#!/bin/bash
# IEEE 802.15.4z scheduled-ranging baseline (quick and dirty, host level), all cores.
#   protocol level: murmur, 4z-o2m-{shared,local}, 4z-pairwise-{shared,local}, srv2; static and 1 m/s
#   closed loop:    hold, 3-m ring, murmur / 4z-o2m-shared / 4z-o2m-local / 4z-pairwise-shared
# Needs a Murmur checkout for the closed loop: MURMUR_PATH (default: the Murmur repository, ../..).
# usage: ./run_4z.sh [proto_seeds=3] [proto_dur=20] [cl_seeds=5] [cl_dur=60] [structures=ring:6,ring:8] [Ns=5,10,15,20,25]
set -euo pipefail
cd "$(dirname "$0")"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
ps=${1:-3}; pd=${2:-20}; cs=${3:-5}; cd_=${4:-60}; structs=${5:-ring:6,ring:8}; ns=${6:-5,10,15,20,25}
export MURMUR_PATH=${MURMUR_PATH:-$(cd ../.. && pwd)}   # the Murmur repository this folder is in
./build.sh srv2 40 ext1024 >/dev/null
mkdir -p results/ieee4z results/logs
J=$(nproc --all)

# ---- protocol level
out=results/ieee4z/compare_4z_s${ps}_d${pd}.jsonl; rm -f "$out" "$out".tmp.*
for p in murmur 4z-o2m-shared 4z-o2m-local 4z-pairwise-shared 4z-pairwise-local srv2; do
  for n in ${ns//,/ }; do for sp in 0 1; do echo "$p $n $sp"; done; done; done |
  xargs -P "$J" -L 1 sh -c 'PYTHONPATH=$PWD python3 experiments/compare_protocols.py "$0.tmp.$1.$2.$3" '"$ps"' "$1" "$2" "$3" '"$pd" "$out"
cat "$out".tmp.* > "$out"; rm -f "$out".tmp.*
python3 experiments/summ_compare.py "$out" | tee "${out%.jsonl}.txt"

# ---- closed loop (hold)
[ -d "$MURMUR_PATH/simulator" ] || { echo "Murmur not found at $MURMUR_PATH"; exit 1; }
out=results/ieee4z/closed_loop_4z_$(echo "$structs" | tr ',:' '_-')_s${cs}_d${cd_}.jsonl; rm -f "$out" "$out".tmp.*
for st in ${structs//,/ }; do for v in murmur 4z-o2m-shared 4z-o2m-local 4z-pairwise-shared; do
  for s in $(seq 1 "$cs"); do echo "$v $st $s"; done; done; done |
  xargs -P "$J" -L 1 sh -c 'PYTHONPATH=$PWD python3 -c "
import json
from experiments.closed_loop_compare import run_one
print(json.dumps(run_one(\"$0\", \"$1\", int(\"$2\"), '"$cd_"', 3.0)))
" > "'"$out"'.tmp.$0.$1.$2" 2> "results/logs/4z.$0.$1.$2.err" || echo "FAILED $0 $1 $2"' || true
cat "$out".tmp.* > "$out"; rm -f "$out".tmp.*
python3 experiments/summ_closed_loop.py "$out" | tee "${out%.jsonl}.txt"
echo "results in results/ieee4z/"

#!/bin/bash
# Build the four protocol libraries and run the Fig. 13 reproduction on all cores.
# usage: ./run_fig13.sh [seeds=5] [capture_probability=0.7]
set -euo pipefail
cd "$(dirname "$0")"
# one math thread per job: the jobs already run in parallel, one per core; multi-threaded
# BLAS in every job oversubscribes the CPU and slows each run down by an order of magnitude
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
seeds=${1:-5}; cap=${2:-0.7}
./build.sh srv1 40 ext >/dev/null; ./build.sh srv1 40 ext1024 >/dev/null
./build.sh srv2 40 >/dev/null;     ./build.sh srv2 40 ext1024 >/dev/null
out=results/fig13_cap${cap}_s${seeds}.jsonl; rm -f "$out"
jobs=$(nproc --all)
for v in srv1 srv1big srv2 srv2big; do for n in 5 10 15 20 25; do echo "$v $n"; done; done |
  xargs -P "$jobs" -L 1 sh -c 'PYTHONPATH=$PWD python3 experiments/fig13_dense.py "$0.tmp.$1.$2" '"$seeds"' "$1" "$2" capture_probability='"$cap" "$out"
cat "$out".tmp.* > "$out"; rm -f "$out".tmp.*
python3 experiments/summ_fig13.py "$out"

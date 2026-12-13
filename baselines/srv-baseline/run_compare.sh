#!/bin/bash
# Murmur vs SRv2 in the same medium, all cores.
# usage: ./run_compare.sh [seeds=10] [duration_s=30]
set -euo pipefail
cd "$(dirname "$0")"
# one math thread per job: the jobs already run in parallel, one per core; multi-threaded
# BLAS in every job oversubscribes the CPU and slows each run down by an order of magnitude
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
seeds=${1:-10}; dur=${2:-30}
./build.sh srv2 40 ext1024 >/dev/null
out=results/compare_s${seeds}.jsonl; rm -f "$out" "$out".tmp.*
for p in murmur srv2; do for n in 5 10 15 20 25; do for sp in 0 1; do echo "$p $n $sp"; done; done; done |
  xargs -P "$(nproc --all)" -L 1 sh -c 'PYTHONPATH=$PWD python3 experiments/compare_protocols.py "$0.tmp.$1.$2.$3" '"$seeds"' "$1" "$2" "$3" '"$dur" "$out"
cat "$out".tmp.* > "$out"; rm -f "$out".tmp.*
python3 experiments/summ_compare.py "$out"

#!/bin/bash
# Murmur vs IEEE 802.15.4z, second round (experiments/campaign_4z.py), all cores, resumable.
# Uses the Murmur repository this folder is in (../..) or MURMUR_PATH.
# usage: ./run_campaign_4z.sh [jobs=all cores] [experiments=A,B,C,D,E,P] [seeds=10]
set -euo pipefail
cd "$(dirname "$0")"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export MURMUR_PATH=${MURMUR_PATH:-$(cd ../.. && pwd)}   # the Murmur repository this folder is in
[ -d "$MURMUR_PATH/simulator" ] || { echo "Murmur not found at $MURMUR_PATH"; exit 1; }
python3 -c "import numpy, scipy, filterpy" 2>/dev/null || { echo "missing Python packages: sudo apt install -y python3-scipy && pip3 install --user --break-system-packages filterpy threadpoolctl"; exit 1; }
jobs=${1:-$(nproc --all)}; only=${2:-A,B,C,D,E,P}; seeds=${3:-10}
out=results/ieee4z/campaign
mkdir -p "$out"
PYTHONPATH=$PWD python3 experiments/campaign_4z.py "$out" --jobs "$jobs" --only "$only" --seeds "$seeds"
python3 experiments/summ_campaign_4z.py "$out/campaign_4z.jsonl" | tee "$out/summary.txt"
echo "done: $out/campaign_4z.jsonl, $out/summary.txt"

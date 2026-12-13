#!/bin/bash
# Firmware-in-the-loop check of the small-swarm results (Dec 13, 2026).
# Python (run_small_swarms*.py) found: N = 4 needs the murmur at 10 cm / 0.40 Hz
# plus the gain cap (MURMUR_SPEED_REF = N - 1), N = 5 the 10-cm / 0.40-Hz murmur;
# swaps of 4-5 drones need the gradual target change (MURMUR_RAMP_S = 15).
# This runs the same in CrazySim with the real firmware, serially (fixed ports).
#
# usage (WSL, from ~/swarm/murmur):  bash sim/crazysim/run_small_swarms_fil.sh [seeds=3]
# builds the firmware into build_small (the paper's build_swarm is left alone),
# appends one JSON row per run to results/small_swarms_fil.jsonl, skips runs already there.
set -u
cd "$(dirname "$0")/../.."
SEEDS=${1:-3}
FW=../CrazySim/crazyflie-firmware
BUILD=$FW/sitl_make/build_small
OUT=results/small_swarms_fil.jsonl
LOG=small_swarms_fil.log
mkdir -p results
if [ ! -x "$BUILD/cf2" ] || [ firmware/murmur_app/murmur_app.c -nt "$BUILD/cf2" ]; then
  echo "building firmware into $BUILD" | tee -a "$LOG"
  bash sim/crazysim/build_cf2_swarm.sh "$(cd "$FW/sitl_make" && pwd)/build_small" >> "$LOG" 2>&1 || { echo "BUILD FAILED, see $LOG" | tee -a "$LOG"; exit 1; }
fi
export CF2_SWARM_BIN=$(cd "$BUILD" && pwd)/cf2

# cells: name n spacing scenario seconds extra-args
cells() {
  for sp in 3 1.2; do
    s=${sp/./p}
    echo "n4_${s}_hold_paper      4 $sp hold   60"
    echo "n4_${s}_hold_strong     4 $sp hold   60  --dither 0.10 --dither-hz 0.40 --env MURMUR_SPEED_REF=3"
    echo "n4_${s}_shrink_strong   4 $sp shrink 100 --dither 0.10 --dither-hz 0.40 --env MURMUR_SPEED_REF=3"
    echo "n4_${s}_swap_strong     4 $sp swap   100 --dither 0.10 --dither-hz 0.40 --env MURMUR_SPEED_REF=3"
    echo "n4_${s}_swap_strong_ramp 4 $sp swap  100 --dither 0.10 --dither-hz 0.40 --env MURMUR_SPEED_REF=3 --env MURMUR_RAMP_S=15"
    echo "n5_${s}_hold_paper      5 $sp hold   60"
    echo "n5_${s}_hold_strong     5 $sp hold   60  --dither 0.10 --dither-hz 0.40"
    echo "n5_${s}_shrink_strong   5 $sp shrink 100 --dither 0.10 --dither-hz 0.40"
    echo "n5_${s}_swap_strong     5 $sp swap   100 --dither 0.10 --dither-hz 0.40"
    echo "n5_${s}_swap_strong_ramp 5 $sp swap  100 --dither 0.10 --dither-hz 0.40 --env MURMUR_RAMP_S=15"
    echo "n6_${s}_swap_paper_ramp 6 $sp swap   100 --env MURMUR_RAMP_S=15"
  done
}

total=$(( $(cells | wc -l) * SEEDS )); i=0; t0=$(date +%s)
while read -r name n sp scen secs extra; do
  for seed in $(seq 1 "$SEEDS"); do
    i=$((i + 1)); tag="${name}_seed${seed}"
    if [ -f "$OUT" ] && grep -q "\"phase_d/$tag\"" "$OUT"; then continue; fi
    # shellcheck disable=SC2086
    python3 sim/crazysim/run_swarm.py --n "$n" --spacing "$sp" --scenario "$scen" --seconds "$secs" \
        --seed "$seed" --tag "$tag" --results "$OUT" --out /tmp/murmur_small $extra > /tmp/murmur_small_last.log 2>&1 \
      || echo "  run failed: $tag (see /tmp/murmur_small_last.log)" | tee -a "$LOG"
    el=$(( $(date +%s) - t0 ))
    echo "[$i/$total $((el / 60)) min] $tag: $(tail -n 1 "$OUT" | python3 -c 'import sys,json; r=json.loads(sys.stdin.read()); print("converged" if r.get("converged") else "NOT converged", r.get("final_rms_m"), "m, closest", r.get("min_separation_m"), "m")' 2>/dev/null)" | tee -a "$LOG"
  done
done < <(cells)
echo "done: $OUT" | tee -a "$LOG"

#!/bin/bash
# Run N simulated Crazyflies (real firmware) + MuJoCo CrazySim without viewer.
#
# Usage: run_headless.sh <n_drones> <timeout_s> [crazysim args...]
#   e.g. run_headless.sh 4 120 --lockstep --fast --seed 7 --duration 14
#
# Layout assumed: <swarm>/CrazySim and <swarm>/murmur side by side.
# If the crazysim args contain --lockstep, the firmware gets
# CRAZYSIM_LOCKSTEP=1 (the simulator drives its clock).
# Env: CF2_BIN (firmware binary), RUN_DIR (logs), SPAWN ("x,y x,y ...").
set -u
N=${1:-1}; DUR=${2:-30}; shift 2
SWARM=$(cd "$(dirname "$0")/../../.." && pwd)
FW=${CF2_BIN:-$SWARM/CrazySim/crazyflie-firmware/sitl_make/build/cf2}
SIM=$SWARM/CrazySim/crazyflie-firmware/tools/crazyflie-simulation/simulator_files/mujoco/crazysim.py
RUN=${RUN_DIR:-/tmp/murmur_run}
[ -x "$FW" ] || { echo "firmware not found: $FW (build CrazySim first)"; exit 1; }
LOCK=0; for a in "$@"; do [ "$a" = "--lockstep" ] && LOCK=1; done
pkill -x cf2 2>/dev/null; sleep 0.5
for ((i=0;i<N;i++)); do
  mkdir -p "$RUN/$i"
  (cd "$RUN/$i" && CRAZYSIM_LOCKSTEP=$LOCK exec "$FW" $((19950+i)) > out.log 2> err.log) &
done
if [ -n "${SPAWN:-}" ]; then POS=$SPAWN; else POS=""; for ((i=0;i<N;i++)); do POS="$POS $i,0"; done; fi
sleep 0.5
timeout "$DUR" python3 "$SIM" --model-type cf2x_L250 --port 19950 "$@" -- $POS > "$RUN/sim.log" 2>&1
rc=$?
echo "crazysim exit=$rc" >> "$RUN/sim.log"
pkill -x cf2 2>/dev/null
grep -E "finished|ERROR|Error" "$RUN/sim.log" | tail -3
exit $rc

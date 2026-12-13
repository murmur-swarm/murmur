#!/bin/bash
# Rebuild Murmur's CrazySim (MuJoCo backend) from upstream + the patches stored in
# murmur/third_party/crazysim, then build the Phase D firmware (build_cf2_swarm.sh).
#
# Layout: <swarm>/murmur (git clone of murmur-swarm/murmur) and <swarm>/CrazySim (created here).
# usage: ./setup_crazysim.sh <swarm dir>        e.g. ./setup_crazysim.sh /mnt/c/Swarm
#        (Linux file system is much faster:      ./setup_crazysim.sh ~/swarm  with murmur cloned there)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)          # this repo (extra patches), before any cd
SWARM=$(cd "${1:?usage: setup_crazysim.sh <swarm dir>}" && pwd)
M=$SWARM/murmur
P=$M/third_party/crazysim
[ -d "$P" ] || { echo "Murmur not found at $M"; exit 1; }
need() { command -v "$1" >/dev/null || { echo "missing $1: sudo apt install -y $2"; exit 1; }; }
need git git; need cmake cmake; need gcc build-essential; need python3 python3
need python python-is-python3     # the firmware build calls "python" (version.c)

cd "$SWARM"
if [ ! -d CrazySim/.git ]; then
  git clone https://github.com/gtfactslab/CrazySim.git
fi
cd CrazySim
git checkout -q "$(cat "$P/crazysim/BASE_COMMIT")"
git submodule update --init --recursive

cd crazyflie-firmware
git checkout -q -B murmur/devices "$(cat "$P/crazyflie-firmware/BASE_COMMIT")"
git am --abort 2>/dev/null || true
git -c user.name=murmur -c user.email=murmur@localhost am -q "$P"/crazyflie-firmware/*.patch
# extra fixes kept in this repo, applied only if Murmur's patch set does not have them yet
for x in "$HERE"/patches/crazyflie-firmware/*.patch; do
  [ -e "$P/crazyflie-firmware/$(basename "$x")" ] && continue
  git -c user.name=murmur -c user.email=murmur@localhost am -q "$x"
done
# (the patched firmware points tools/crazyflie-simulation at the old local tip, which is not
#  upstream: do not run "submodule update" here; check out its base commit and patch it below)

cd tools/crazyflie-simulation
git am --abort 2>/dev/null || true
git fetch -q origin "$(cat "$P/crazyflie-simulation/BASE_COMMIT")" 2>/dev/null || true
git checkout -q -B murmur/devices "$(cat "$P/crazyflie-simulation/BASE_COMMIT")"
git -c user.name=murmur -c user.email=murmur@localhost am -q "$P"/crazyflie-simulation/*.patch
cd "$SWARM"

echo "== python packages for the MuJoCo simulator"
python3 -m pip install --user --break-system-packages -q mujoco numpy scipy cflib 2>&1 | tail -2 || true

echo "== building the Phase D firmware"
bash "$M/sim/crazysim/build_cf2_swarm.sh"
echo "== lockstep self-test (1 drone, 3 s)"
( cd "$M/sim/crazysim" && CF2_BIN="$SWARM/CrazySim/crazyflie-firmware/sitl_make/build_swarm/cf2" RUN_DIR=/tmp/crazysim_selftest \
    bash run_headless.sh 1 60 --lockstep --fast --seed 1 --duration 3 2>&1 | tail -1 ) || true
echo "== done: $SWARM/CrazySim/crazyflie-firmware/sitl_make/build_swarm/cf2"

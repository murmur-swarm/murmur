#!/bin/bash
# Build the CrazySim SITL firmware with Murmur's virtual DW1000, the UWB
# ranging core (firmware/murmur_uwb) and the SITL apps (MURMUR_SITL_APP).
#
# Usage: build_cf2_uwb.sh [build_dir]
#   default build_dir: <swarm>/CrazySim/crazyflie-firmware/sitl_make/build_murmur
# Needs CrazySim on branch murmur/devices (device channel, SITL_EXTRA_DIRS).
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
M=$(cd "$HERE/../.." && pwd)
SWARM=$(cd "$M/.." && pwd)
FW=$SWARM/CrazySim/crazyflie-firmware
BUILD=${1:-$FW/sitl_make/build_murmur}
cmake -S "$FW/sitl_make" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
  -DSITL_EXTRA_DIRS="$M/firmware/sitl/common;$M/firmware/sitl/vdw1000;$M/firmware/sitl/twr_test;$M/firmware/sitl/murmur_node;$M/firmware/murmur_uwb" \
  -DSITL_EXTRA_INCLUDES="$M/BPHero_UWB_BP400_Location/BP-UWB_LIB/decadriver;$M/BPHero_UWB_BP400_Location/BP-UWB_LIB/Src"
cmake --build "$BUILD" --target cf2 -j"$(nproc)"
echo "built $BUILD/cf2"

#!/bin/bash
# Build the CrazySim SITL firmware for Phase D: everything of build_cf2_uwb.sh
# plus the swarm library (firmware/murmur_swarm) and the swarm app
# (firmware/murmur_app, MURMUR_SITL_APP=murmur_swarm). The Kalman estimator
# fuses the barometer (KALMAN_USE_BARO_UPDATE) for GNSS-denied flight.
#
# Usage: [MURMUR_FLOAT=1] build_cf2_swarm.sh [build_dir]
#   default build_dir: <swarm>/CrazySim/crazyflie-firmware/sitl_make/build_swarm
#   MURMUR_FLOAT=1: swarm library in single precision (as the STM32F405
#   build); note -fsingle-precision-constant then applies to the whole SITL
#   binary, while the Crazyflie build limits it to the swarm library.
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
M=$(cd "$HERE/../.." && pwd)
SWARM=$(cd "$M/.." && pwd)
FW=$SWARM/CrazySim/crazyflie-firmware
BUILD=${1:-$FW/sitl_make/build_swarm}
FLOATFLAGS=""
[ "${MURMUR_FLOAT:-0}" = "1" ] && FLOATFLAGS="-DMS_REAL_FLOAT -fsingle-precision-constant"
# MURMUR_PACKED=1: packed covariance, as the Crazyflie build (firmware/crazyflie PACKED_COV)
[ "${MURMUR_PACKED:-0}" = "1" ] && FLOATFLAGS="$FLOATFLAGS -DMS_PACKED_COV"
cmake -S "$FW/sitl_make" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_FLAGS="-DKALMAN_USE_BARO_UPDATE -DMS_MAX_DRONES=12 ${FLOATFLAGS}" \
  -DSITL_EXTRA_DIRS="$M/firmware/sitl/common;$M/firmware/sitl/vdw1000;$M/firmware/sitl/twr_test;$M/firmware/sitl/murmur_node;$M/firmware/sitl/murmur_swarm;$M/firmware/sitl/murmur_swarm_env;$M/firmware/murmur_uwb;$M/firmware/murmur_swarm;$M/firmware/murmur_app" \
  -DSITL_EXTRA_INCLUDES="$M/BPHero_UWB_BP400_Location/BP-UWB_LIB/decadriver;$M/BPHero_UWB_BP400_Location/BP-UWB_LIB/Src"
cmake --build "$BUILD" --target cf2 -j"$(nproc)"
echo "built $BUILD/cf2"

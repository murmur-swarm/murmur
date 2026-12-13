#!/bin/bash
# Build the CrazySim SITL firmware with SRv2 (SEU-NetSI swarm_ranging.c, SR-optimal3)
# as the only protocol on Murmur's virtual DW1000 (MURMUR_SITL_APP=srv2).
#
# Layout: <swarm>/murmur, <swarm>/CrazySim (setup_crazysim.sh), and this repo anywhere
# (default <swarm> = the parent of this repo).
# usage: crazysim/build_cf2_srv2.sh [build_dir]     env: SWARM=<swarm dir>, SRV2_RANGING_PERIOD (40)
#   default build_dir: <swarm>/CrazySim/crazyflie-firmware/sitl_make/build_srv2
#
# Upstream sources are copied to <build_dir>/srv2_upstream with the one config change
# build.sh also makes (RANGING_PERIOD #define made overridable); nothing else is edited.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$HERE/.." && pwd)
SWARM=$(cd "${SWARM:-$R/../../..}" && pwd)   # default: the parent of murmur/ (this folder is murmur/baselines/srv-baseline)
M=$SWARM/murmur
FW=$SWARM/CrazySim/crazyflie-firmware
[ -d "$M/firmware/sitl/vdw1000" ] || { echo "Murmur (branch with vdw1000 extended PHR) not found at $M"; exit 1; }
[ -d "$FW/sitl_make" ] || { echo "CrazySim not found at $FW (run setup_crazysim.sh)"; exit 1; }
grep -q DWT_PHRMODE_EXT "$M/firmware/sitl/vdw1000/vdw1000.c" || \
  echo "warning: $M/firmware/sitl/vdw1000/vdw1000.c has no extended-PHR support; 256-byte SRv2 frames will fail"
BUILD=${1:-$FW/sitl_make/build_srv2}
PERIOD=${SRV2_RANGING_PERIOD:-40}
UP=$BUILD/srv2_upstream
mkdir -p "$UP"
cp "$R"/upstream/srv2/*.h "$UP/"
sed -i -E 's|^#define RANGING_PERIOD ([0-9]+)(.*)$|#ifndef RANGING_PERIOD\n#define RANGING_PERIOD \1\2\n#endif|' "$UP/swarm_ranging.h"
# swarm_ranging.c is #included by crazysim/src/srv2_ranging_wrap.c (it must not be globbed
# into the build on its own), so it goes to a separate include-only directory
mkdir -p "$UP/inc"; cp "$R"/upstream/srv2/swarm_ranging.c "$UP/inc/"
[ -f "$M/firmware/sitl/murmur_swarm_env/murmur_swarm_env.c" ] || \
  { echo "Murmur without the app's external-source input (firmware/sitl/murmur_swarm_env) at $M"; exit 1; }
# Stage 2 links Murmur's swarm app (estimator, guidance, flight), with the same flags as
# Murmur's build_cf2_swarm.sh (MS_MAX_DRONES=12, KALMAN_USE_BARO_UPDATE)
cmake -S "$FW/sitl_make" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_FLAGS="-DRANGING_PERIOD=$PERIOD -DKALMAN_USE_BARO_UPDATE -DMS_MAX_DRONES=12" \
  -DSITL_EXTRA_DIRS="$M/firmware/sitl/vdw1000;$R/crazysim/src;$M/firmware/murmur_swarm;$M/firmware/murmur_app;$M/firmware/sitl/murmur_swarm_env" \
  -DSITL_EXTRA_INCLUDES="$R/crazysim/include;$UP;$UP/inc;$R/crazysim/src;$M/firmware/murmur_uwb;$M/firmware/murmur_swarm;$M/firmware/murmur_app;$M/firmware/sitl/murmur_swarm_env;$M/BPHero_UWB_BP400_Location/BP-UWB_LIB/decadriver;$M/BPHero_UWB_BP400_Location/BP-UWB_LIB/Src"
cmake --build "$BUILD" --target cf2 -j"$(nproc)"
echo "built $BUILD/cf2"

#!/bin/bash
# Build host libraries of SEU-NetSI swarm_ranging.c (unmodified except that the
# header's RANGING_PERIOD #define is made overridable).
# usage: ./build.sh <srv1|srv2> <ranging_period_ms> [ext]
#   ext:     enable UWB_ENABLE_PHR_EXT_MODE (256-byte frames, as SRv2 ships) for SRv1
#   ext1024: extended mode with the header's commented-out 1024-byte frame limit
set -euo pipefail
cd "$(dirname "$0")"
v=$1; p=$2; mode=${3:-}
out=build/$v-p$p${mode:+-$mode}; rm -rf $out; mkdir -p $out/src
cp upstream/$v/*.c upstream/$v/*.h $out/src/
# only change: allow -DRANGING_PERIOD to override the header constant
sed -i -E 's|^#define RANGING_PERIOD ([0-9]+)(.*)$|#ifndef RANGING_PERIOD\n#define RANGING_PERIOD \1\2\n#endif|' $out/src/swarm_ranging.h
if [ "$mode" = ext ] || [ "$mode" = ext1024 ]; then
  sed -i -E 's|^//[[:space:]]*#define UWB_ENABLE_PHR_EXT_MODE|#define UWB_ENABLE_PHR_EXT_MODE|' $out/src/adhocdeck.h
fi
if [ "$mode" = ext1024 ]; then
  sed -i -E 's|^#define UWB_FRAME_LEN_EXT 256|#define UWB_FRAME_LEN_EXT 1024|' $out/src/adhocdeck.h
fi
extra=""; [ "$v" = srv1 ] && extra="-DSHIM_SRV1"
gcc -O2 -fPIC -shared -w -std=gnu11 -DRANGING_PERIOD=$p $extra \
    -I shim -I $out/src -o $out/libswarm_ranging.so shim/host_driver.c -lm
echo $out/libswarm_ranging.so

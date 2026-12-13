#!/usr/bin/env bash
# Build the murmur_swarm golden-replay library (double, up to 12 drones).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SRC="$HERE/.."
OUT="${1:-$HERE/build}"
mkdir -p "$OUT"
FLOATDEF=""
[ "${FLOAT:-0}" = "1" ] && FLOATDEF="-DMS_REAL_FLOAT -fsingle-precision-constant"
# PACKED=1: packed symmetric covariance (the Crazyflie layout for N >= 8)
[ "${PACKED:-0}" = "1" ] && FLOATDEF="$FLOATDEF -DMS_PACKED_COV"
gcc -std=c99 -O2 -Wall -Wextra -Werror -fPIC -shared -DMS_MAX_DRONES=12 $FLOATDEF -I"$SRC" \
    "$SRC/ms_ekf.c" "$SRC/ms_cycle.c" "$SRC/ms_dither.c" "$SRC/ms_guidance.c" "$SRC/ms_swarm.c" "$HERE/ms_bridge.c" \
    -lm -o "$OUT/libmurmur_swarm.so"
# Float build must compile cleanly too (F405 candidate).
gcc -std=c99 -O2 -Wall -Wextra -Werror -Wdouble-promotion -fsingle-precision-constant -DMS_REAL_FLOAT -DMS_MAX_DRONES=6 -I"$SRC" -c \
    "$SRC/ms_ekf.c" -o "$OUT/ms_ekf_float.o"
for f in ms_cycle ms_dither ms_guidance ms_swarm; do
gcc -std=c99 -O2 -Wall -Wextra -Werror -Wdouble-promotion -fsingle-precision-constant -DMS_REAL_FLOAT -DMS_MAX_DRONES=6 -I"$SRC" -c \
    "$SRC/$f.c" -o "$OUT/${f}_float.o"
done
# Packed float build (Crazyflie N = 10) must compile cleanly too.
gcc -std=c99 -O2 -Wall -Wextra -Werror -Wdouble-promotion -fsingle-precision-constant -DMS_REAL_FLOAT -DMS_PACKED_COV -DMS_MAX_DRONES=10 -I"$SRC" -c \
    "$SRC/ms_ekf.c" -o "$OUT/ms_ekf_float_packed.o"
echo "$OUT/libmurmur_swarm.so"

/* SITL stand-in for libdw3000.h, as seen by SEU-NetSI swarm_ranging.c and
 * adhocdeck.h: the DW3000 configuration types/constants adhocdeck.h names in its
 * static initialisers, DWT_TIME_UNITS, and the two timestamp reads. In the SITL
 * build the radio is Murmur's virtual DW1000 (vdw1000.c): dwt_readtxtimestamp /
 * dwt_readrxtimestamp there have the same signature and 40-bit time base. */
#ifndef SRV2_SITL_LIBDW3000_H
#define SRV2_SITL_LIBDW3000_H
#include <stdint.h>
#include "dwTypes.h"
typedef struct { uint8_t chan, txPreambLength, rxPAC, txCode, rxCode, sfdType, dataRate, phrMode, phrRate;
                 uint16_t sfdTO; uint8_t stsMode, stsLength, pdoaMode; } dwt_config_t;
typedef struct { uint8_t PGdly; uint32_t power; uint16_t PGcount; } dwt_txconfig_t;
enum { DWT_PLEN_128 = 1, DWT_PAC8 = 0, DWT_BR_6M8 = 1, DWT_BR_850K = 0, DWT_PHRMODE_STD = 0, DWT_PHRMODE_EXT = 3,
       DWT_PHRRATE_STD = 0, DWT_STS_MODE_OFF = 0, DWT_STS_LEN_64 = 1, DWT_PDOA_M0 = 0 };
#ifndef DWT_TIME_UNITS
#define DWT_TIME_UNITS (1.0 / 499.2e6 / 128.0)
#endif
void dwt_readtxtimestamp(uint8_t *ts);
void dwt_readrxtimestamp(uint8_t *ts);
#endif

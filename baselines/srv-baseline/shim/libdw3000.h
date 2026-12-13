#ifndef SHIM_LIBDW3000_H
#define SHIM_LIBDW3000_H
/* Only what adhocdeck.h / swarm_ranging.c reference: config types, constants,
 * and the two timestamp reads (served by the host driver). */
#include <stdint.h>
#include "dwTypes.h"
typedef struct { uint8_t chan, txPreambLength, rxPAC, txCode, rxCode, sfdType, dataRate, phrMode, phrRate;
                 uint16_t sfdTO; uint8_t stsMode, stsLength, pdoaMode; } dwt_config_t;
typedef struct { uint8_t PGdly; uint32_t power; uint16_t PGcount; } dwt_txconfig_t;
enum { DWT_PLEN_128 = 1, DWT_PAC8 = 0, DWT_BR_6M8 = 1, DWT_BR_850K = 0, DWT_PHRMODE_STD = 0, DWT_PHRMODE_EXT = 3,
       DWT_PHRRATE_STD = 0, DWT_STS_MODE_OFF = 0, DWT_STS_LEN_64 = 1, DWT_PDOA_M0 = 0 };
#define DWT_TIME_UNITS (1.0 / 499.2e6 / 128.0)
void dwt_readtxtimestamp(uint8_t *ts);
void dwt_readrxtimestamp(uint8_t *ts);
#endif

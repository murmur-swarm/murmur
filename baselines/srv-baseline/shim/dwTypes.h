#ifndef SHIM_DWTYPES_H
#define SHIM_DWTYPES_H
#include <stdint.h>
/* Same layout as libdw1000/libdw3000 dwTime_t (40-bit device time in 8 bytes). */
typedef union dwTime_u {
  uint8_t raw[5];
  uint64_t full;
  struct { uint32_t low32; uint8_t high8; } __attribute__((packed));
  struct { uint8_t low8; uint32_t high32; } __attribute__((packed));
} dwTime_t;
#endif

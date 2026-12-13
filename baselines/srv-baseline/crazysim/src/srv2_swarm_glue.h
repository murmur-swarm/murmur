#ifndef SRV2_SWARM_GLUE_H
#define SRV2_SWARM_GLUE_H
#include <stdint.h>

#define SRV2_GLUE_MAX_ADDR 32
#define SRV2_GLUE_TRAILER_MAX 256

void srv2GlueInit(int meIndex, int nDrones, int shareRanges, double windowS, double closeLagS, uint32_t originMs);
int srv2GlueActive(void);
void srv2GlueOnTx(uint32_t tMs);
void srv2GlueOnRx(int peer, uint32_t tMs);
void srv2GlueOnRange(int peer, int src, int cm, uint32_t tMs);
uint16_t srv2GlueBuildTrailer(uint8_t *buf, uint16_t max);
uint16_t srv2GlueStripTrailer(const uint8_t *frame, uint16_t len);
void srv2GlueLogStats(uint32_t tMs);
#endif

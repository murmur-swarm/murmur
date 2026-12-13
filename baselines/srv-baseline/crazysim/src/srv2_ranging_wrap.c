/**
 * SRv2 on CrazySim: compiles SEU-NetSI swarm_ranging.c (SR-optimal3) unmodified
 * by including it here, which gives a logging task access to its per-neighbour
 * counters (statistic[].compute1num regular, compute2num compensatory).
 *
 * The one hook: SRv2's TX task waits vTaskDelay(RANGING_PERIOD) after each
 * message. RANGING_PERIOD stays a build constant (40 ms, as in the host
 * calibration against the paper's Fig. 13); that one delay becomes this
 * drone's own period (SRV2_PERIOD_MS, the run script draws 40-80 ms per drone,
 * as in the paper's dense test) plus 0-1 ms jitter. All other delays pass through.
 */
#include <stdio.h>
#include <stdlib.h>
#include "FreeRTOS.h"
#include "task.h"
#include "srv2_swarm_glue.h"

static uint32_t srv2PeriodMs = 60;
static uint32_t srv2JitterState = 1;

static void srv2TxDelay(const TickType_t t)
{
  if (t == (TickType_t)RANGING_PERIOD) {
    srv2JitterState = srv2JitterState * 1103515245u + 12345u;
    TickType_t extra = (srv2JitterState >> 16) % 2u;            /* 0 or 1 ms */
    vTaskDelay(M2T(srv2PeriodMs) + extra);
  } else {
    vTaskDelay(t);
  }
}

/* Task names / priority from SEU-NetSI's config.h, which the CrazySim tree does not have.
   Priority 3 as the other UWB decks (LPS_DECK_TASK_PRI), below the UWB radio task (4). */
#ifndef ADHOC_DECK_TASK_PRI
#define ADHOC_DECK_TASK_PRI 3
#endif
#define ADHOC_DECK_RANGING_TX_TASK_NAME "RANGING_TX"
#define ADHOC_DECK_RANGING_RX_TASK_NAME "RANGING_RX"

#define vTaskDelay(x) srv2TxDelay(x)
#include "swarm_ranging.c"
#undef vTaskDelay

static uint16_t last1[NEIGHBOR_ADDRESS_MAX + 1], last2[NEIGHBOR_ADDRESS_MAX + 1], lastRx[NEIGHBOR_ADDRESS_MAX + 1];
static int srv2MaxAddr = 8;
extern uint32_t srv2TxCount, srv2RxCount, srv2RxErrors;   /* srv2_adhoc.c */

static void srv2LogTask(void *arg)
{
  (void)arg;
  uint32_t nextStat = 1000u, lastTx = 0u;
  while (1) {
    vTaskDelay(1);
    uint32_t now = xTaskGetTickCount();
    /* order: own TX, then receptions, then the ranges they produced (the
       Stage-2 glue derives range instants from the TX / RX times) */
    if (srv2TxCount != lastTx) {
      lastTx = srv2TxCount;
      printf("SR TX n=%lu t_ms=%lu\n", (unsigned long)lastTx, (unsigned long)now);
      srv2GlueOnTx(now);
    }
    for (int a = 1; a <= srv2MaxAddr; a++) {
      if (statistic[a].recvnum != lastRx[a]) {
        printf("SR RX peer=%d n=%u t_ms=%lu\n", a, (unsigned)(uint16_t)(statistic[a].recvnum - lastRx[a]), (unsigned long)now);
        lastRx[a] = statistic[a].recvnum;
        srv2GlueOnRx(a, now);
      }
      if (statistic[a].compute1num != last1[a]) {
        printf("SR RNG peer=%d src=1 d_cm=%d t_ms=%lu\n", a, distanceTowards[a], (unsigned long)now);
        last1[a] = statistic[a].compute1num;
        srv2GlueOnRange(a, 1, distanceTowards[a], now);
      }
      if (statistic[a].compute2num != last2[a]) {
        printf("SR RNG peer=%d src=2 d_cm=%d t_ms=%lu\n", a, distanceTowards[a], (unsigned long)now);
        last2[a] = statistic[a].compute2num;
        srv2GlueOnRange(a, 2, distanceTowards[a], now);
      }
    }
    if (now >= nextStat) {
      nextStat = now - now % 1000u + 1000u;
      printf("SR STAT tx=%lu rx=%lu rxerr=%lu t_ms=%lu\n", (unsigned long)srv2TxCount,
             (unsigned long)srv2RxCount, (unsigned long)srv2RxErrors, (unsigned long)now);
      srv2GlueLogStats(now);
    }
    fflush(stdout);
  }
}

void srv2RangingStart(uint32_t periodMs, int maxAddr, uint32_t seed)
{
  srv2PeriodMs = periodMs;
  srv2MaxAddr = maxAddr < NEIGHBOR_ADDRESS_MAX ? maxAddr : NEIGHBOR_ADDRESS_MAX;
  srv2JitterState = seed ? seed : 1;
  rangingInit();
  xTaskCreate(srv2LogTask, "SRLOG", 4 * configMINIMAL_STACK_SIZE, NULL, 1, NULL);
}

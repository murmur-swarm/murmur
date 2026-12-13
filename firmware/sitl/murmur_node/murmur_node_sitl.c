/**
 * @file  murmur_node_sitl.c
 * @brief SITL platform of the Murmur UWB ranging core: one FreeRTOS task,
 *        the virtual DW1000 (radio IRQ + radio-time alarm) and stdout logs.
 *
 * Environment (all optional except MURMUR_N):
 *   MURMUR_N            swarm size N (addresses 1..N; address = port - 19950 + 1)
 *   MURMUR_TIMING       anchored (default) | firmware   (Table I presets)
 *   MURMUR_HOLDOVER     1 (default) | 0
 *   MURMUR_LEAD_US      wake-up lead before a delayed TX (800)
 *   MURMUR_START_MS     timing reference: first beacon after this (500)
 *   MURMUR_ANT_DLY      TX and RX antenna delay in ticks (16436)
 *
 * Radio settings as on the BP-TWR-400 boards (bphero_uwb.c): channel 2,
 * 64 MHz PRF, 512-symbol preamble, 6.8 Mb/s, non-standard SFD.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "deca_types.h"
#include "deca_device_api.h"

#include "sitl_device.h"
#include "vdw1000_sitl.h"
#include "mu_platform.h"
#include "mu_protocol.h"

extern uint16_t crtp_port;          /* main_sitl.c */

#define NOTIFY_IRQ    0x01u
#define NOTIFY_ALARM  0x02u

static TaskHandle_t muTask;
static mu_config_t cfg;

static dwt_config_t radioConfig = {
  2, DWT_PRF_64M, DWT_PLEN_512, DWT_PAC16, 9, 9, 1, DWT_BR_6M8, DWT_PHRMODE_STD,
  (512 + 1 + 8 - 16)
};

/* ------------------------------------------------------------ platform API */

void mu_plat_alarm_at(uint64_t dw_time)
{
  vdwSitlAlarmAt(dw_time);
}

void mu_plat_alarm_cancel(void)
{
  vdwSitlAlarmCancel();
}

void mu_plat_log(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vprintf(fmt, ap);
  va_end(ap);
  printf(" t_ms=%lu\n", (unsigned long)xTaskGetTickCount());
  fflush(stdout);
}

/* ------------------------------------------------------------ interrupts */

static void irqHandler(void)
{
  BaseType_t woken = pdFALSE;
  xTaskNotifyFromISR(muTask, NOTIFY_IRQ, eSetBits, &woken);
}

static void alarmHandler(void)
{
  BaseType_t woken = pdFALSE;
  xTaskNotifyFromISR(muTask, NOTIFY_ALARM, eSetBits, &woken);
}

/* ------------------------------------------------------------ task */

static long envLong(const char *name, long dflt)
{
  const char *v = getenv(name);
  return (v != NULL && v[0] != '\0') ? strtol(v, NULL, 10) : dflt;
}

static void muNodeTask(void *arg)
{
  (void)arg;
  uint16_t antDly = (uint16_t)envLong("MURMUR_ANT_DLY", 16436);

  /* The virtual DW1000 learns its clock from the first lockstep tick. */
  vTaskDelay(M2T(2));

  dwt_initialise(DWT_LOADUCODE);
  dwt_configure(&radioConfig);
  dwt_setpanid(MU_PAN_ID);
  dwt_setaddress16(cfg.my_addr);
  dwt_setrxantennadelay(antDly);
  dwt_settxantennadelay(antDly);
  dwt_enableframefilter(DWT_FF_DATA_EN);
  cfg.tx_ant_dly = antDly;

  int rc = mu_init(&cfg);
  if (rc != 0) {
    printf("murmur_node: mu_init failed (%d), not ranging\n", rc);
    fflush(stdout);
    vTaskSuspend(NULL);
  }
  mu_start();

  while (1) {
    uint32_t bits = 0;
    xTaskNotifyWait(0, 0xFFFFFFFFu, &bits, portMAX_DELAY);
    if (bits & NOTIFY_IRQ) {
      mu_on_irq();
    }
    if (bits & NOTIFY_ALARM) {
      mu_on_alarm();
    }
  }
}

void murmurNodeSitlInit(void)
{
  mu_config_defaults(&cfg);
  cfg.node_count = (uint8_t)envLong("MURMUR_N", 0);
  cfg.my_addr = (uint8_t)(crtp_port - 19950 + 1);
  const char *timing = getenv("MURMUR_TIMING");
  mu_timing_preset((timing != NULL && strcmp(timing, "firmware") == 0) ? MU_TIMING_FIRMWARE
                                                                       : MU_TIMING_ANCHORED,
                   cfg.node_count, &cfg.timing);
  cfg.holdover = (uint8_t)envLong("MURMUR_HOLDOVER", 1);
  cfg.rsl_bias_correct = (uint8_t)envLong("MURMUR_RSL_CORR", 0);   /* SITL: run_swarm sets 1 for the realistic medium */
  cfg.tx_prep_lead_us = (double)envLong("MURMUR_LEAD_US", 800);
  cfg.first_beacon_delay_us = (uint32_t)envLong("MURMUR_START_MS", 500) * 1000u;

  vdwSitlInit();
  vdwSitlSetIrqHandler(irqHandler);
  vdwSitlSetAlarmHandler(alarmHandler);
  xTaskCreate(muNodeTask, "MURMUR", 6 * configMINIMAL_STACK_SIZE, NULL, 3, &muTask);
}

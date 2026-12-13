/**
 * @file  murmur_cf2.c
 * @brief Crazyflie start-up of Murmur (hardware counterpart of
 *        firmware/sitl/murmur_node + firmware/sitl/murmur_swarm).
 *
 * Address: the low byte of the Crazyflie radio address (E7E7E7E701 -> 1),
 * must be 1..MURMUR_N; drone 1 is the timing reference. Formation: a ring
 * of MURMUR_N at MURMUR_SPACING_M, altitude MURMUR_Z_M (build-time).
 *
 * Safety: nothing flies at power-up. The ground station sets, on every
 * drone, the swarm times (log murmur.tau) of the take-off, the guidance
 * start and the landing (params murmur.takeoffAt / startAt / landAt, -1 =
 * never). The usual Crazyflie emergency stop works at any time.
 */
#include <math.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app.h"
#include "configblock.h"
#include "console.h"
#include "log.h"
#include "param.h"

#include "mu_config.h"
#include "mu_protocol.h"
#include "murmur_app.h"
#include "murmur_loco.h"

#ifndef MURMUR_N
#define MURMUR_N 6
#endif
#ifndef MURMUR_SPACING_M
#define MURMUR_SPACING_M 1.2
#endif
#ifndef MURMUR_Z_M
#define MURMUR_Z_M 0.6
#endif
#ifndef MURMUR_ANT_DLY
#define MURMUR_ANT_DLY 16436
#endif
#define NEVER 1e9

static float takeoffAt = -1.0f, startAt = -1.0f, landAt = -1.0f;
static uint8_t myAddr;
static uint8_t rslCorr = 1;

static void rslCorrChanged(void) { mu_set_rsl_bias_correct(rslCorr); }

static double asTime(float v) { return v < 0.0f ? NEVER : (double)v; }

static void scheduleChanged(void)
{
  murmurAppSetSchedule(asTime(takeoffAt), asTime(startAt), asTime(landAt));
}

static float logTau(uint32_t timestamp, void *data)
{
  (void)timestamp;
  (void)data;
  return (float)murmurAppSwarmTime();
}

static logByFunction_t tauLogger = { .aquireFloat = logTau, .data = NULL };

void appMain(void)
{
  myAddr = (uint8_t)(configblockGetRadioAddress() & 0xFFu);
  if (myAddr < 1 || myAddr > MURMUR_N) {
    consolePrintf("MURMUR: radio address low byte %u not in 1..%u, not starting\n",
                  (unsigned)myAddr, (unsigned)MURMUR_N);
    for (;;) vTaskDelay(portMAX_DELAY);
  }

  mu_config_t m;
  mu_config_defaults(&m);
  m.node_count = MURMUR_N;
  m.my_addr = myAddr;
  mu_timing_preset(MU_TIMING_ANCHORED, m.node_count, &m.timing);
  m.holdover = 1;
  m.tx_prep_lead_us = 800.0;
  m.first_beacon_delay_us = 500000u;
  m.tx_ant_dly = MURMUR_ANT_DLY;
  m.rsl_bias_correct = rslCorr;

  murmur_app_config_t c;
  murmurAppConfigDefaults(&c);
  c.n = MURMUR_N;
  c.me = myAddr - 1;
  c.d = 2;
  const double r = MURMUR_SPACING_M / (2.0 * sin(M_PI / MURMUR_N));
  for (int k = 0; k < MURMUR_N; k++) {
    c.targets[k][0] = r * cos(2.0 * M_PI * k / MURMUR_N);
    c.targets[k][1] = r * sin(2.0 * M_PI * k / MURMUR_N);
    c.targets[k][2] = 0.0;
  }
  c.z_hold = MURMUR_Z_M;
  c.takeoff_s = NEVER;
  c.start_s = NEVER;
  c.land_s = NEVER;

  murmurAppInit(&c);                 /* waits for the ranging core */
  murmurLocoStart(&m);
  consolePrintf("MURMUR: node %u of %u started\n", (unsigned)myAddr, (unsigned)MURMUR_N);
  for (;;) vTaskDelay(portMAX_DELAY);
}

PARAM_GROUP_START(murmur)
/** swarm time of the take-off [s], -1 = never */
PARAM_ADD_WITH_CALLBACK(PARAM_FLOAT, takeoffAt, &takeoffAt, scheduleChanged)
/** swarm time at which the formation guidance starts [s], -1 = never */
PARAM_ADD_WITH_CALLBACK(PARAM_FLOAT, startAt, &startAt, scheduleChanged)
/** swarm time of the landing [s], -1 = never */
PARAM_ADD_WITH_CALLBACK(PARAM_FLOAT, landAt, &landAt, scheduleChanged)
/** received-level range-bias correction (APS011): 1 = on (default), 0 = raw ranges */
PARAM_ADD_WITH_CALLBACK(PARAM_UINT8, rslCorr, &rslCorr, rslCorrChanged)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, addr, &myAddr)
PARAM_GROUP_STOP(murmur)

LOG_GROUP_START(murmur)
/** swarm time [s] (-1 before the first cycle) */
LOG_ADD_BY_FUNCTION(LOG_FLOAT, tau, &tauLogger)
LOG_GROUP_STOP(murmur)

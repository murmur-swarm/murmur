/**
 * SRv2 on CrazySim: SITL start-up (MURMUR_SITL_APP=srv2) and the flight task.
 *
 * Stage 1: SRv2 is the only protocol on the virtual radio; every drone flies
 * its formation point from its true pose (CrazySim sends the external pose,
 * as Lighthouse / mocap in the SRv2 paper's flights) and SRv2's ranges are
 * only logged. The run script scores them against the ground truth.
 *
 * This file defines sitlExtInit() itself (the build has no Murmur app, so
 * murmur/firmware/sitl/common/sitl_ext.c is not compiled in).
 *
 * swarm_ranging.c reads lighthouse.x/y/z for its message header. The SITL
 * build does not compile the lighthouse modules, and logGetFloat() asserts on
 * an unknown id, so a "lighthouse" log group (x, y, z) is defined here and
 * filled from stateEstimate by the flight task.
 *
 * Stage 2 (MURMUR_SITL_APP=srv2_swarm): SRv2 ranges feed Murmur's swarm app
 * (estimator, guidance, GNSS-denied flight; firmware/murmur_app, configured
 * from the same MURMUR_* environment as murmur_swarm) through its
 * external-source input, see srv2_swarm_glue.c. Extra variables:
 *   SRV2_SHARE           1: frames also carry the sender's new ranges (srv2-shared),
 *                        0: own ranges only (srv2-local, SRv2 as published)   (1)
 *   SRV2_WINDOW_S        estimator window [s]                                 (0.02)
 *   SRV2_CLOSE_LAG_S     windows are closed this long after their end [s]     (0.25)
 *   SRV2_T0_MS           swarm time 0 in firmware time [ms] (500, as Murmur's first cycle)
 * plus SRV2_N (defaults to MURMUR_N), SRV2_PERIODS, SRV2_SEED, SRV2_ANT_DLY.
 *
 * Environment:
 *   MURMUR_SITL_APP=srv2  start this app (anything else: plain CrazySim)
 *   SRV2_N               number of drones (address = index + 1)       (required)
 *   SRV2_PERIODS         "p0,p1,..." per-drone TX period [ms]           (60 each)
 *   SRV2_SEED            jitter seed (drone k uses seed * 7919 + k)    (1)
 *   SRV2_ANT_DLY         TX/RX antenna delay [ticks]                   (16436)
 *   SRV2_TARGETS         "x,y,z;..." formation points, drone 0 first   (none: no flight)
 *   SRV2_TAKEOFF_S       start of the take-off ramp [s since boot]     (1)
 *   SRV2_TAKEOFF_DUR_S   ramp duration [s]                             (2)
 *   SRV2_OSC_A, _HZ      radial oscillation amplitude [m] / frequency  (0, 0.5)
 *   SRV2_OSC_START_S     oscillation start [s since boot]              (6)
 *   SRV2_OSC_DPHI        phase step per drone [rad]                    (pi: neighbours in antiphase)
 *   SRV2_LAND_S          landing (ramp down, motors off) [s]           (none)
 *   SRV2_SHUTTLE_ID      drone that shuttles at constant speed radially outward from its
 *                        point and back (triangle wave; -1 = none; replaces the oscillation)
 *   SRV2_SHUTTLE_L, _V   shuttle length [m] / speed [m/s]               (2.5, 1.0)
 *                        (starts at SRV2_OSC_START_S)
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "commander.h"
#include "log.h"
#include "system.h"
#include "sitl_device.h"
#include "murmur_swarm_env.h"
#include "srv2_swarm_glue.h"

extern uint16_t crtp_port;          /* main_sitl.c */

void srv2AdhocInit(uint16_t address, uint16_t antennaDelay);
void srv2RangingStart(uint32_t periodMs, int maxAddr, uint32_t seed);

static float lhX, lhY, lhZ;

LOG_GROUP_START(lighthouse)
LOG_ADD(LOG_FLOAT, x, &lhX)
LOG_ADD(LOG_FLOAT, y, &lhY)
LOG_ADD(LOG_FLOAT, z, &lhZ)
LOG_GROUP_STOP(lighthouse)

static struct {
  int me, n, fly;
  double target[3], center[3];
  double takeoffS, takeoffDurS, oscA, oscHz, oscStartS, oscDphi, landS, shuttleL, shuttleV;
  int shuttleId;
} F;

static double envD(const char *name, double dflt)
{
  const char *v = getenv(name);
  return (v != NULL && v[0] != '\0') ? strtod(v, NULL) : dflt;
}

/* k-th comma-separated number of an env list, or dflt */
static double envListD(const char *name, int k, double dflt)
{
  const char *s = getenv(name);
  for (int i = 0; s != NULL && *s != '\0'; i++) {
    if (i == k) return strtod(s, NULL);
    s = strchr(s, ',');
    if (s != NULL) s++;
  }
  return dflt;
}

static int parseTargets(const char *s, int me, int n)
{
  int k = 0;
  F.center[0] = F.center[1] = F.center[2] = 0.0;
  while (s != NULL && *s != '\0' && k < n) {
    double p[3] = {0, 0, 0};
    if (sscanf(s, "%lf,%lf,%lf", &p[0], &p[1], &p[2]) < 2) break;
    for (int a = 0; a < 3; a++) {
      F.center[a] += p[a] / n;
      if (k == me) F.target[a] = p[a];
    }
    k++;
    s = strchr(s, ';');
    if (s != NULL) s++;
  }
  return k;
}

static void flightTask(void *arg)
{
  (void)arg;
  systemWaitStart();
  const logVarId_t idX = logGetVarId("stateEstimate", "x");
  const logVarId_t idY = logGetVarId("stateEstimate", "y");
  const logVarId_t idZ = logGetVarId("stateEstimate", "z");
  /* unit radial direction (x/y) of this drone's point from the formation centre */
  double ux = F.target[0] - F.center[0], uy = F.target[1] - F.center[1];
  const double r = sqrt(ux * ux + uy * uy);
  if (r > 1e-6) { ux /= r; uy /= r; } else { ux = 1.0; uy = 0.0; }
  int landed = 0, started = 0;
  TickType_t wake = xTaskGetTickCount();
  while (1) {
    vTaskDelayUntil(&wake, M2T(10));                /* 100 Hz */
    lhX = logGetFloat(idX);
    lhY = logGetFloat(idY);
    lhZ = logGetFloat(idZ);
    if (!F.fly) continue;
    const double t = xTaskGetTickCount() * 1e-3;
    if (t < F.takeoffS) continue;
    setpoint_t sp;
    memset(&sp, 0, sizeof(sp));
    if (landed) {
      commanderSetSetpoint(&sp, COMMANDER_PRIORITY_EXTRX);   /* zero thrust: motors off */
      continue;
    }
    if (!started) {
      started = 1;
      printf("SR EVT ev=takeoff t_ms=%lu\n", (unsigned long)xTaskGetTickCount());
    }
    double ramp = (t - F.takeoffS) / (F.takeoffDurS > 0 ? F.takeoffDurS : 1e-3);
    ramp = ramp < 0 ? 0 : (ramp > 1 ? 1 : ramp);
    if (t >= F.landS) {
      double down = 1.0 - (t - F.landS) / (F.takeoffDurS > 0 ? F.takeoffDurS : 1e-3);
      ramp = down < ramp ? down : ramp;
      if (ramp <= 0.0) {
        landed = 1;
        printf("SR EVT ev=landed t_ms=%lu\n", (unsigned long)xTaskGetTickCount());
        continue;
      }
    }
    double off = 0.0;
    if (F.shuttleId == F.me && F.shuttleV > 0.0 && F.shuttleL > 0.0 && t >= F.oscStartS) {
      /* triangle wave 0 -> L -> 0 at constant speed V */
      const double per = 2.0 * F.shuttleL / F.shuttleV;
      const double ph = fmod(t - F.oscStartS, per) * F.shuttleV;
      off = ph <= F.shuttleL ? ph : 2.0 * F.shuttleL - ph;
    } else if (F.shuttleId < 0 && F.oscA > 0.0 && t >= F.oscStartS) {
      const double ph = F.me * F.oscDphi;
      off = F.oscA * (sin(2.0 * M_PI * F.oscHz * (t - F.oscStartS) + ph) - sin(ph));
    }
    sp.mode.x = modeAbs;
    sp.mode.y = modeAbs;
    sp.mode.z = modeAbs;
    sp.mode.yaw = modeAbs;
    sp.position.x = (float)(F.target[0] + off * ux);
    sp.position.y = (float)(F.target[1] + off * uy);
    sp.position.z = (float)(F.target[2] * ramp);
    sp.attitude.yaw = 0.0f;
    commanderSetSetpoint(&sp, COMMANDER_PRIORITY_EXTRX);
  }
}

static void srv2SwarmInit(void)
{
  static murmur_app_config_t cfg;
  if (murmurSwarmSitlConfig(&cfg) != 0) return;
  F.me = cfg.me;
  F.n = (int)envD("SRV2_N", cfg.n);
  if (F.n != cfg.n) {
    printf("srv2_swarm: SRV2_N=%d but MURMUR_N=%d, app not started\n", F.n, cfg.n);
    return;
  }
  const uint16_t address = (uint16_t)(F.me + 1);
  const uint32_t period = (uint32_t)envListD("SRV2_PERIODS", F.me, 60.0);
  const uint32_t seed = (uint32_t)envD("SRV2_SEED", 1) * 7919u + (uint32_t)F.me;
  const int share = (int)envD("SRV2_SHARE", 1);
  const double window = envD("SRV2_WINDOW_S", 0.02), lag = envD("SRV2_CLOSE_LAG_S", 0.25);
  printf("SR INIT swarm me=%d addr=%u n=%d period_ms=%lu share=%d window=%.3f lag=%.3f\n",
         F.me, address, F.n, (unsigned long)period, share, window, lag);
  fflush(stdout);
  F.fly = 0;                                   /* the swarm app flies; this task only feeds lighthouse.x/y/z */
  srv2GlueInit(F.me, F.n, share, window, lag, (uint32_t)envD("SRV2_T0_MS", 500));
  srv2AdhocInit(address, (uint16_t)envD("SRV2_ANT_DLY", 16436));
  srv2RangingStart(period, F.n, seed);
  murmurAppInit(&cfg);
  xTaskCreate(flightTask, "SRFLY", 4 * configMINIMAL_STACK_SIZE, NULL, 2, NULL);
}

void sitlExtInit(void)
{
  const char *app = getenv("MURMUR_SITL_APP");
  if (app != NULL && strcmp(app, "srv2_swarm") == 0) {
    srv2SwarmInit();
    return;
  }
  if (app == NULL || strcmp(app, "srv2") != 0) {
    if (app != NULL && app[0] != '\0') printf("sitl_ext: app %s not in this build (SRv2 build)\n", app);
    return;
  }
  F.me = (int)(crtp_port - 19950);
  F.n = (int)envD("SRV2_N", 0);
  if (F.n < 1) {
    printf("srv2: SRV2_N not set, app not started\n");
    return;
  }
  const uint16_t address = (uint16_t)(F.me + 1);
  const uint32_t period = (uint32_t)envListD("SRV2_PERIODS", F.me, 60.0);
  const uint32_t seed = (uint32_t)envD("SRV2_SEED", 1) * 7919u + (uint32_t)F.me;
  F.fly = parseTargets(getenv("SRV2_TARGETS"), F.me, F.n) == F.n;
  F.takeoffS = envD("SRV2_TAKEOFF_S", 1.0);
  F.takeoffDurS = envD("SRV2_TAKEOFF_DUR_S", 2.0);
  F.oscA = envD("SRV2_OSC_A", 0.0);
  F.oscHz = envD("SRV2_OSC_HZ", 0.5);
  F.oscStartS = envD("SRV2_OSC_START_S", 6.0);
  F.oscDphi = envD("SRV2_OSC_DPHI", M_PI);
  F.landS = envD("SRV2_LAND_S", 1e9);
  F.shuttleId = (int)envD("SRV2_SHUTTLE_ID", -1);
  F.shuttleL = envD("SRV2_SHUTTLE_L", 2.5);
  F.shuttleV = envD("SRV2_SHUTTLE_V", 1.0);
  printf("SR INIT me=%d addr=%u n=%d period_ms=%lu fly=%d target=%.3f,%.3f,%.3f osc=%.3f@%.2fHz\n",
         F.me, address, F.n, (unsigned long)period, F.fly, F.target[0], F.target[1], F.target[2], F.oscA, F.oscHz);
  fflush(stdout);
  srv2AdhocInit(address, (uint16_t)envD("SRV2_ANT_DLY", 16436));
  srv2RangingStart(period, F.n, seed);
  xTaskCreate(flightTask, "SRFLY", 4 * configMINIMAL_STACK_SIZE, NULL, 2, NULL);
}

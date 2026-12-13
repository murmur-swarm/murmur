/**
 * @file  sitl_ext.c
 * @brief Out-of-tree SITL start-up hook (crazyflie-firmware calls
 *        sitlExtInit() after stabilizerInit, see sitl_device.h).  Selects the
 *        Murmur SITL app from the environment variable MURMUR_SITL_APP:
 *          murmur_node  Murmur UWB ranging core on the virtual DW1000
 *          twr_test     Phase B DS-TWR validation app
 *          murmur_swarm ranging core + swarm estimator/guidance app (Phase D)
 *        Unset: no app (plain CrazySim).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sitl_device.h"

/* Weak fallbacks: a build includes only some apps (build_cf2_uwb.sh has no
   swarm app, build_cf2_swarm.sh has all), so each app's strong definition
   replaces its stub when that app is compiled in. */
static void notBuilt(const char *app) { printf("sitl_ext: app %s not in this build\n", app); }
__attribute__((weak)) void twrTestSitlInit(void) { notBuilt("twr_test"); }
__attribute__((weak)) void murmurNodeSitlInit(void) { notBuilt("murmur_node"); }
__attribute__((weak)) void murmurSwarmSitlInit(void) { notBuilt("murmur_swarm"); }

void sitlExtInit(void)
{
  const char *app = getenv("MURMUR_SITL_APP");
  if (app == NULL || app[0] == '\0') {
    return;
  }
  if (strcmp(app, "murmur_node") == 0) {
    murmurNodeSitlInit();
  } else if (strcmp(app, "murmur_swarm") == 0) {
    murmurSwarmSitlInit();
  } else if (strcmp(app, "twr_test") == 0) {
    twrTestSitlInit();
  } else {
    printf("sitl_ext: unknown MURMUR_SITL_APP=%s\n", app);
  }
}

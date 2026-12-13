/**
 * @file  murmur_swarm_sitl.c
 * @brief SITL start-up of the Murmur swarm app (MURMUR_SITL_APP=murmur_swarm):
 *        the ranging core (murmur_node) plus the swarm estimator / guidance
 *        app (firmware/murmur_app), configured from the environment.
 *
 * Configuration: murmur_swarm_env.c (environment, besides the murmur_node variables):
 *   MURMUR_TARGETS   "x,y,z;x,y,z;..." desired formation, drone 1 first (required)
 *   MURMUR_TARGETS2  formation after the target change (optional)
 *   MURMUR_SWITCH_S  swarm time of the change [s]
 *   MURMUR_START_S   swarm time at which guidance takes over (6)
 *   MURMUR_Z         altitude setpoint [m] (0.5)
 *   MURMUR_TAKEOFF_S own take-off (level, altitude ramp 2 s) at this swarm time (1; <0: none)
 *   MURMUR_LAND_S    landing (level, ramp down, motors off) at this swarm time (none)
 *   MURMUR_D         2 (default) or 3 axes in the swarm EKF / guidance
 *   MURMUR_VZ_RATE   3-D vertical consensus rate [1/s] (0.3; 0 = own baro only)
 *   MURMUR_CLIMB     take-off climb rate limit [m/s] (0.5)
 *   MURMUR_DITHER, MURMUR_AVOID, MURMUR_TILT_FF   1/0 switches (1, 1, 1)
 *   MURMUR_DITHER_A  dither amplitude [m] (0.05)
 *   MURMUR_DITHER_HZ dither base frequency [Hz] (0.25; drone k: base + 0.02 k)
 *   MURMUR_ROT_DAMP  rigid-rotation damping gain [1/s] (0 = off)
 *   MURMUR_EST       onboard estimator 0 Kalman, 1 complementary (default; MURMUR_EST_HF=0 disables the own height filter, _HF_W its omega) (MURMUR_EST_KP/_KI Mahony 2kp/2ki from start)
 *   MURMUR_TILT_WIDEN_AT/_DEG/_TAU  widen the tilt model at start + AT [s] to DEG/TAU (AT < 0 = never)
 *   MURMUR_KI, MURMUR_KP, MURMUR_KV               gain overrides
 *   MURMUR_Q         extra white relative acceleration in the swarm EKF [m/s^2] (0)
 *   MURMUR_ROTCAP    rotation-variance cap of the swarm EKF [deg] (5; 0 = off)
 *   MURMUR_LOG_R2, MURMUR_DUMP                    diagnostics (own R2 windows; every
 *                    estimator input, for an offline replay)
 *   MURMUR_TEST_ACC="ax,ay", MURMUR_TEST_ACC_S   identification: fly this world
 *                    acceleration for S seconds after MURMUR_START_S, then zero
 *   MURMUR_TEST_DRONE  only this 0-based drone flies the test acceleration
 */
#include "murmur_app.h"
#include "murmur_swarm_env.h"

void murmurNodeSitlInit(void);

void murmurSwarmSitlInit(void)
{
    murmurNodeSitlInit();
    static murmur_app_config_t cfg;
    if (murmurSwarmSitlConfig(&cfg) != 0) return;
    murmurAppInit(&cfg);
}

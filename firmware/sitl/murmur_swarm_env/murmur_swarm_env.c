/**
 * @file  murmur_swarm_env.c
 * @brief Swarm app configuration from the environment (SITL), shared by the
 *        Murmur start-up (murmur_swarm_sitl.c) and protocol baselines that
 *        feed the same app through its external-source input.
 *
 * Environment (besides the murmur_node variables):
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "murmur_swarm_env.h"

extern uint16_t crtp_port;          /* main_sitl.c */

static int parse_points(const char *s, ms_real (*out)[3], int max)
{
    int k = 0;
    while (s != NULL && *s != '\0' && k < max) {
        double x = 0, y = 0, z = 0;
        if (sscanf(s, "%lf,%lf,%lf", &x, &y, &z) < 2) break;
        out[k][0] = x;
        out[k][1] = y;
        out[k][2] = z;
        k++;
        s = strchr(s, ';');
        if (s != NULL) s++;
    }
    return k;
}

static double envD(const char *name, double dflt)
{
    const char *v = getenv(name);
    return (v != NULL && v[0] != '\0') ? strtod(v, NULL) : dflt;
}

int murmurSwarmSitlConfig(murmur_app_config_t *cfg)
{
    murmurAppConfigDefaults(cfg);
    cfg->n = (int)envD("MURMUR_N", 0);
    cfg->me = (int)(crtp_port - 19950);
    int k = parse_points(getenv("MURMUR_TARGETS"), cfg->targets, MS_MAX_DRONES);
    if (cfg->n < 2 || k != cfg->n) {
        printf("murmur_swarm: MURMUR_TARGETS has %d points for N=%d, app not started\n", k, cfg->n);
        fflush(stdout);
        return -1;
    }
    if (parse_points(getenv("MURMUR_TARGETS2"), cfg->targets2, MS_MAX_DRONES) == cfg->n) {
        cfg->has_targets2 = 1;
        cfg->switch_s = envD("MURMUR_SWITCH_S", 20.0);
        cfg->target_ramp_s = envD("MURMUR_RAMP_S", cfg->target_ramp_s);
        cfg->target_lateral = envD("MURMUR_LATERAL", cfg->target_lateral);
    }
    cfg->start_s = envD("MURMUR_START_S", cfg->start_s);
    cfg->z_hold = envD("MURMUR_Z", cfg->z_hold);
    cfg->takeoff_s = envD("MURMUR_TAKEOFF_S", cfg->takeoff_s);
    cfg->land_s = envD("MURMUR_LAND_S", cfg->land_s);
    cfg->d = (int)envD("MURMUR_D", 2);
    cfg->vertical_consensus_rate = envD("MURMUR_VZ_RATE", cfg->vertical_consensus_rate);
    cfg->takeoff_climb_rate_mps = envD("MURMUR_CLIMB", cfg->takeoff_climb_rate_mps);
    cfg->dither_on = (int)envD("MURMUR_DITHER", 1);
    cfg->dither_amplitude_m = envD("MURMUR_DITHER_A", cfg->dither_amplitude_m);
    cfg->dither_base_hz = envD("MURMUR_DITHER_HZ", cfg->dither_base_hz);
    cfg->rotation_damping = envD("MURMUR_ROT_DAMP", cfg->rotation_damping);
    cfg->tilt_widen_at_s = envD("MURMUR_TILT_WIDEN_AT", cfg->tilt_widen_at_s);
    cfg->estimator = (int)envD("MURMUR_EST", cfg->estimator);
    cfg->comp_two_kp = envD("MURMUR_EST_KP", cfg->comp_two_kp);
    cfg->comp_two_ki = envD("MURMUR_EST_KI", cfg->comp_two_ki);
    cfg->comp_alpha_asl = envD("MURMUR_EST_ALPHA", cfg->comp_alpha_asl);
    cfg->comp_height_filter = (int)envD("MURMUR_EST_HF", cfg->comp_height_filter);
    cfg->comp_height_omega = envD("MURMUR_EST_HF_W", cfg->comp_height_omega);
    cfg->tilt_widen_deg = envD("MURMUR_TILT_WIDEN_DEG", cfg->tilt_widen_deg);
    cfg->tilt_widen_tau_s = envD("MURMUR_TILT_WIDEN_TAU", cfg->tilt_widen_tau_s);
    cfg->avoidance_on = (int)envD("MURMUR_AVOID", 1);
    /* avoidance distances (defaults 0.6 / 1.2 / 0.6 m, sized for the 450 mm
       drones); a Crazyflie-scaled set is tested with e.g. 0.3 / 0.6 / 0.3 */
    cfg->avoidance.min_distance = envD("MURMUR_AV_MIN", cfg->avoidance.min_distance);
    cfg->avoidance.safety_distance = envD("MURMUR_AV_SAFE", cfg->avoidance.safety_distance);
    cfg->avoidance.emergency_distance = envD("MURMUR_AV_EMERG", cfg->avoidance.emergency_distance);
    cfg->tilt_feedforward = envD("MURMUR_TILT_FF", 1) != 0.0 ? 2 : 0;
    cfg->log_r2 = (int)envD("MURMUR_LOG_R2", 0);
    cfg->dump_inputs = (int)envD("MURMUR_DUMP", 0);
    cfg->ekf.process_acceleration_std = envD("MURMUR_Q", cfg->ekf.process_acceleration_std);
    cfg->ekf.rotation_std_cap_deg = envD("MURMUR_ROTCAP", cfg->ekf.rotation_std_cap_deg);
    cfg->integral_gain = envD("MURMUR_KI", cfg->integral_gain);
    cfg->integral_band_factor = envD("MURMUR_KI_BAND_FACTOR", cfg->integral_band_factor);
    cfg->position_gain = envD("MURMUR_KP", cfg->position_gain);
    cfg->velocity_gain = envD("MURMUR_KV", cfg->velocity_gain);
    cfg->speed_coef = envD("MURMUR_SPEED_COEF", cfg->speed_coef);
    cfg->speed_coef_ref_neighbours = envD("MURMUR_SPEED_REF", cfg->speed_coef_ref_neighbours);
    const char *ta = getenv("MURMUR_TEST_ACC");
    if (ta != NULL && ta[0] != '\0') {
        double x = 0, y = 0;
        const int only = (int)envD("MURMUR_TEST_DRONE", -1);   /* -1: every drone */
        if (sscanf(ta, "%lf,%lf", &x, &y) == 2) {
            if (only >= 0 && only != cfg->me) {
                x = y = 0.0;                                     /* the others hover */
            }
            cfg->test_acc_on = 1;
            cfg->test_acc[0] = x;
            cfg->test_acc[1] = y;
            cfg->test_acc_duration_s = envD("MURMUR_TEST_ACC_S", 1.0);
            cfg->dither_on = 0;
        }
    }
    return 0;
}

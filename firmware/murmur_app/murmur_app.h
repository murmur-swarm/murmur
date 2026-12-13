/**
 * @file    murmur_app.h
 * @brief   Murmur swarm app for the Crazyflie: ranging protocol data ->
 *          cycle-synchronous swarm EKF copy -> formation guidance ->
 *          attitude/altitude setpoints (GNSS-denied, Phase D).
 *
 * Data flow (all copies use identical times, derived from cycle IDs and the
 * schedule only):
 *  - swarm time tau: cycle c starts at tau = c T_cyc (timing-reference clock);
 *  - a range (initiator i, responder j) of cycle c is fused at its nominal
 *    RESPONSE instant c T_cyc + mu_response_offset_us(i, j) (R2: ranges at
 *    scheduled block times; R4: one cycle behind);
 *  - R2 report extension: every REPORT carries the sender's mean world-frame
 *    acceleration (gravity removed) and mean barometric altitude over the
 *    window between its previous and its current REPORT build; copies apply
 *    it as "held from the window start" ((c-1) T_cyc + build offset of the
 *    sender), so the ranges of cycle c are predicted with the accelerations
 *    of that same window;
 *  - cycle c is closed when cycle c+1 starts (all REPORTs of c are in);
 *  - guidance at control_hz on the control copy predicted to now; the
 *    command (guidance + tilt feedforward, held, + dither feedforward) is
 *    flown as roll/pitch with the altitude held on the barometric estimate.
 */
#ifndef MURMUR_APP_H
#define MURMUR_APP_H

#include <stdint.h>

#include "ms_ekf.h"
#include "ms_guidance.h"

typedef struct
{
    int n;                               /* swarm size, addresses 1..n */
    int me;                              /* 0-based index (address - 1) */
    int d;                               /* 2 (formation at one altitude) or 3 */
    ms_real targets[MS_MAX_DRONES][3];   /* desired formation (any frame) */
    int has_targets2;                    /* target change (shrink, swap, ...) */
    ms_real targets2[MS_MAX_DRONES][3];
    ms_real switch_s;                    /* swarm time of the target change */
    /* Gradual target change (0 = jump at switch_s): over target_ramp_s the
       target shape moves from targets to targets2 (cosine profile); a drone
       whose slot changes is offset sideways by target_lateral x its
       displacement at mid-path, so that crossing drones pass side by side.
       A function of swarm time and the two layouts only: identical at every
       drone. */
    ms_real target_ramp_s, target_lateral;
    ms_real start_s;                     /* swarm time at which guidance starts */
    ms_real z_hold;                      /* altitude setpoint [m] (2-D) */
    ms_real takeoff_s;                   /* swarm time of the own take-off (< 0: none, e.g. external) */
    ms_real land_s;                      /* swarm time of the landing (level, altitude ramp down, then motors off) */
    ms_real takeoff_duration_s;          /* minimum altitude ramp, level attitude, no x/y control */
    ms_real takeoff_climb_rate_mps;      /* altitude setpoint slew limit [m/s] (take-off, target changes) */
    /* 3-D: vertical relative consensus. Each drone's own altitude setpoint is
       corrected by the integral of the mean error of its estimated relative
       heights (swarm EKF) to the desired ones; the errors are antisymmetric,
       so the swarm mean altitude is unchanged. */
    ms_real vertical_consensus_rate;     /* [1/s], 0 = off */
    /* Rigid-rotation damping: the formation law only sees distances, so a
       rotation of the whole formation is a free, undamped mode; a real
       vehicle's small net sideways forces spin it up (CrazySim long holds).
       Each drone estimates the swarm's angular velocity w about the
       centroid from its copy and adds -k w x (p_me - c). 0 = off. */
    ms_real rotation_damping;            /* k [1/s] */
    /* Tilt-model widening after start-up (spin study step 3): at start_s +
       tilt_widen_at_s the swarm EKF's Gauss-Markov tilt changes to
       tilt_widen_deg / tilt_widen_tau_s so it can follow the slow drift of
       the Crazyflie's own attitude estimate. tilt_widen_at_s < 0 = never. */
    /* Onboard estimator (spin study step 3b). 0 = Kalman (default so far:
       its unobserved horizontal velocity runs away without a position source
       and leaks into the height); 1 = complementary (Mahony attitude
       referenced to gravity, baro altitude, no x/y states): switched on the
       ground before take-off; from start_s the Mahony gain is lowered to
       comp_two_kp (time constant 2 / two_kp) so manoeuvres hardly tilt the
       attitude estimate while gyro-bias drift stays bounded. R2 then uses the
       raw accelerometer rotated by the attitude quaternion, minus gravity. */
    int estimator;
    ms_real comp_two_kp;
    ms_real comp_two_ki;
    ms_real comp_alpha_asl;              /* posEstAlt.estAlphaAsl (firmware 0.90 at 100 Hz) */
    /* Own vertical filter (complementary estimator only): z, vz, accel-z bias
       from the world vertical acceleration and the raw barometer, poles at
       -omega (triple); its height above the take-off point is fed to the
       firmware's altitude estimator as a range (TOF) measurement at 100 Hz,
       so the altitude controller flies on it instead of on raw baro. */
    int comp_height_filter;
    ms_real comp_height_omega;           /* [rad/s] */
    ms_real tilt_widen_at_s;
    ms_real tilt_widen_deg;
    ms_real tilt_widen_tau_s;
    ms_real vertical_correction_limit_m;
    ms_real kalman_baro_noise_m;         /* Kalman mNBaro set at start (> 0; firmware default 2 m) */
    ms_ekf_cfg ekf;
    /* guidance (Python names) */
    ms_real speed_coef, position_gain, velocity_gain, integral_gain;
    /* The formation law sums one term per neighbour, so its gain grows with
       N - 1; with the cycle time also growing with N, N = 12 oscillated at
       the tilt limit (CrazySim Oct 26). speed_coef is the coefficient at
       speed_coef_ref_neighbours neighbours; the app uses
       speed_coef * ref / (N - 1). 0 = no scaling. */
    ms_real speed_coef_ref_neighbours;
    ms_real relative_altitude_weight, integral_error_band_m, integral_limit;
    /* integrator band = max(integral_error_band_m, factor x largest target
       distance of this drone); 0 = fixed band */
    ms_real integral_band_factor;
    ms_real formation_max_acceleration, formation_error_saturation_m;
    ms_real control_hz;
    int avoidance_on;
    ms_avoidance avoidance;              /* braking_latency_s: 0 = T_cyc + control period */
    ms_real raw_range_max_age_s;
    int dither_on;
    ms_real dither_amplitude_m, dither_base_hz, dither_step_hz;
    ms_real lag_tau_s;                   /* dither feedforward d'' + tau d''' */
    int tilt_feedforward;                /* 0 off, 1 drone1, 2 mean */
    ms_real max_tilt_deg;
    ms_real log_period_s;
    int log_r2;                          /* log every own R2 window mean */
    int dump_inputs;                     /* log every estimator input (offline replay) */
    int test_acc_on;                     /* identification: fly test_acc instead of guidance */
    ms_real test_acc[3];
    ms_real test_acc_duration_s;         /* then hold zero acceleration */
} murmur_app_config_t;

/** Paper nominal (campaign STEP6 + NOMINAL, R2 sample semantics). */
void murmurAppConfigDefaults(murmur_app_config_t *cfg);

/** Start the app task (call after the ranging core is set up). */
void murmurAppInit(const murmur_app_config_t *cfg);

/** Hardware: (re)schedule take-off, guidance start and landing at swarm
 *  times (the ground station sets the same values on every drone). A value
 *  far in the future (e.g. 1e9) disables the step. Ignored after landing. */
void murmurAppSetSchedule(double takeoff_s, double start_s, double land_s);

/** Current swarm time [s], or -1 before the first cycle. */
double murmurAppSwarmTime(void);

/* ---- external data source (default off) ----
 * For protocol baselines (e.g. SRv2 in srv-baseline/crazysim) that feed the
 * same estimator, guidance and flight code. When set before murmurAppInit,
 * the app does not use the Murmur ranging core (no mu_* hooks are needed):
 *  - swarm time = now_s() of the source;
 *  - ranges are pushed with their measurement instants, samples with the time
 *    from which the sender's mean acceleration is held (R2 semantics);
 *  - the shared copy is closed in windows of window_s, close_lag_s after each
 *    window's end (the source's worst-case delivery delay); a range or sample
 *    older than the closed part is dropped and counted (log "MS EXT").
 * 2-D formations only (no barometer sharing). */
typedef struct
{
    double (*now_s)(void);
    double window_s;
    double close_lag_s;
} murmur_app_ext_source_t;

void murmurAppSetExternalSource(const murmur_app_ext_source_t *src);
/** A range between drones a and b (0-based) measured at instant_s. */
void murmurAppExtRange(double instant_s, int a, int b, double z_m);
/** Drone k's mean world-frame acceleration, held from t_s. */
void murmurAppExtSample(double t_s, int k, const double acc[3]);
/** This drone's mean world-frame acceleration since the previous call
 *  (resets the window); returns 0 if the window is empty. */
int murmurAppExtTakeOwnSample(double acc[3]);

#endif

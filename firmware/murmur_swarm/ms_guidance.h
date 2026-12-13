/**
 * @file    ms_guidance.h
 * @brief   Relative-pair formation guidance with collision avoidance (C port of
 *          calculate_relative_pair_acceleration and CollisionAvoidanceParams in
 *          simulator/control/relative_pair_guidance.py).
 *
 * a_i = sum_j w_ij s ((k_p sat(e_ij) + k_i I_ij) r_ij/|r_ij|
 *                     + lambda (k_p sat(e_h,ij) + k_i I_h,ij) e_z + k_v v_ij)
 *       + barrier / damping / tangential / emergency / braking terms,
 * every pair term computed once in the canonical (a, b) = sorted(i, j) frame
 * and applied with +1 at a and -1 at b. Stale pairs (lost link) keep only the
 * velocity-alignment term. The drone's own absolute velocity is used only by
 * the no-peer failsafe (-v / dt).
 */
#ifndef MS_GUIDANCE_H
#define MS_GUIDANCE_H

#include "ms_config.h"

typedef struct
{
    ms_real min_distance;
    ms_real safety_distance;
    ms_real gain;
    ms_real uncertainty_sigmas;
    ms_real emergency_distance;
    ms_real max_acceleration;
    ms_real damping;
    int     profile_linear;            /* 0 barrier, 1 linear */
    int     has_emergency_acceleration;
    ms_real emergency_acceleration;    /* used if has_emergency_acceleration, else max_acceleration */
    ms_real tangential;
    ms_real tangential_speed;
    int     share_among_neighbours;
    ms_real braking_deceleration;
    ms_real braking_latency_s;
    ms_real braking_gain;
    ms_real braking_max_acceleration;
    int     braking_priority;
    int     freeze_integral;
    ms_real max_uncertainty_margin;    /* cap on uncertainty_sigmas * sd [m]; 0 = none */
} ms_avoidance;

/** Pair estimate as the local drone sees it, canonical frame (p_b - p_a, v_b - v_a). */
typedef struct
{
    ms_real r[3];
    ms_real v[3];
    ms_real cov[9];      /* position covariance, d x d row-major */
    int     has_cov;     /* 0: no uncertainty margin (oracle states) */
} ms_pair_estimate;

typedef struct
{
    int n;
    int point_index;
    int spatial_dimension;                 /* 2 or 3 */
    ms_real dt;                            /* simulation step (no-peer failsafe) */
    ms_real speed_coef;
    ms_real position_gain;
    ms_real velocity_gain;
    ms_real integral_gain;
    ms_real relative_altitude_weight;
    ms_real control_interval_s;
    ms_real integral_error_band_m;
    ms_real integral_limit;
    ms_real formation_max_acceleration;    /* 0 = none */
    ms_real formation_error_saturation_m;  /* 0 = none */
    ms_real min_estimated_distance;        /* EKF min_range_for_update; < 0 = no check */
    const ms_real *desired_distances;      /* [n] */
    const ms_real *desired_relative_altitudes; /* [n] or NULL */
    const uint8_t *communication_enabled;  /* [n] or NULL (all) */
    const ms_real *pair_weights;           /* [n] by other drone, or NULL (1) */
    const ms_pair_estimate *pairs;         /* [n] by other drone */
    const ms_avoidance *avoidance;         /* NULL = off */
    const ms_real *raw_ranges;             /* [n] by other drone, NaN = none; NULL = none */
    const int *close_counts;               /* [n] or NULL (no sharing) */
    const uint8_t *stale;                  /* [n] by other drone, or NULL */
    ms_real (*integral_state)[2];          /* [n] by other drone or NULL; canonical frame */
    const ms_real *current_velocity;       /* [3], failsafe only */
} ms_guidance_input;

ms_real ms_avoidance_force(const ms_avoidance *p, ms_real distance);
ms_real ms_avoidance_weight(const ms_avoidance *p, ms_real distance);
ms_real ms_avoidance_allowed_closing_speed(const ms_avoidance *p, ms_real gap);
ms_real ms_avoidance_braking_push(const ms_avoidance *p, ms_real distance, ms_real margin, ms_real closing);

/** Desired acceleration (3 axes; axes >= spatial_dimension are 0). */
int ms_guidance_compute(const ms_guidance_input *in, ms_real out[3]);

#endif

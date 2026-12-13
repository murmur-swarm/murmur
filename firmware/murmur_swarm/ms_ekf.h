/**
 * @file    ms_ekf.h
 * @brief   Swarm relative-state EKF (C port of simulator/estimation/swarm_ekf.py).
 *
 * State (relative to drone 0, active axes d = 2 or 3, m = N - 1 others):
 *   x = [r_1..r_m (m d), v_1..v_m (m d), beta_1..beta_m (m d, optional),
 *        gamma_1..gamma_m (2 m, x/y Gauss-Markov tilt, optional)].
 * Every operation is deterministic, so copies fed the same data in the same
 * order stay identical. All semantics (prediction with the held relative
 * accelerations, observability-constrained updates, rotation-variance cap,
 * whitened barometer differences, tilt feedforward) follow the Python model;
 * see the docstrings there. No dynamic memory.
 */
#ifndef MS_EKF_H
#define MS_EKF_H

#include "ms_config.h"

typedef struct
{
    ms_real process_acceleration_std;
    ms_real acceleration_noise_std;
    ms_real acceleration_sample_period_s;
    ms_real measurement_range_std;
    ms_real barometer_noise_std;
    ms_real initial_position_std;
    ms_real initial_velocity_std;
    ms_real min_range_for_update;
    int     estimate_acceleration_bias;
    ms_real acceleration_bias_std;
    ms_real acceleration_bias_random_walk;
    ms_real horizontal_bias_extra_std;
    ms_real horizontal_bias_extra_random_walk;
    ms_real horizontal_bias_time_constant_s;   /* > 0: Gauss-Markov tilt states */
    int     acceleration_sample_covers_elapsed_interval;
    int     observability_constrained;
    int     observability_constrained_transition;
    ms_real rotation_std_cap_deg;              /* 0 = off */
} ms_ekf_cfg;

typedef struct
{
    ms_ekf_cfg cfg;
    int n;            /* drones */
    int d;            /* active axes */
    int m;            /* n - 1 */
    int h;            /* m * d */
    int gm;           /* Gauss-Markov states (2 m or 0) */
    int size;         /* state size */
    int bias;         /* bias states present */
    ms_real gm_tau, gm_var;
    ms_real bias_var0[3], bias_walk2[3];
    ms_real psd;      /* per-drone white-acceleration intensity */
    ms_real filter_time_s;
    ms_real acc[MS_MAX_DRONES][3];          /* held acceleration samples */
    ms_real x[MS_MAX_STATE];
#ifdef MS_PACKED_COV
    /* upper triangle, row-major: (i, j >= i) at i*size - i*(i-1)/2 + (j - i);
       use ms_ekf_cov() / ms_ekf_set_cov() outside ms_ekf.c */
    ms_real P[MS_MAX_STATE * (MS_MAX_STATE + 1) / 2];
#else
    ms_real P[MS_MAX_STATE * MS_MAX_STATE]; /* row-major size x size */
#endif
    /* OC bookkeeping */
    int     oc_pending;                     /* pre-update state stored */
    ms_real oc_pre[MS_MAX_STATE];
    int     oc_gen_valid;                   /* inside an update batch */
    ms_real oc_gen[MS_MAX_STATE];
    uint32_t rotation_cap_activations;
} ms_ekf;

/** One range of a broadcast batch: |p_b - p_a|, a < b. */
typedef struct
{
    uint8_t a, b;
    ms_real z;
} ms_range;

/** What one batch refreshed (pair flags indexed by ms_pair_index). */
typedef struct
{
    uint32_t acc_mask;
    uint32_t baro_mask;
    uint8_t  range_fused[MS_MAX_PAIRS];
    int      n_ranges_fused;
} ms_feed_result;

void ms_ekf_cfg_default(ms_ekf_cfg *cfg);

/**
 * Initialise from per-drone positions/velocities (n x 3, first d axes used;
 * velocities may be NULL). Covariance from the per-drone initial stds.
 */
int ms_ekf_init(ms_ekf *ekf, const ms_ekf_cfg *cfg, int n, int d,
                const ms_real (*positions)[3], const ms_real (*velocities)[3]);

int  ms_ekf_predict_to(ms_ekf *ekf, ms_real t);
int  ms_ekf_predict_mean_to(ms_ekf *ekf, ms_real t);
void ms_ekf_set_acceleration(ms_ekf *ekf, int k, const ms_real acc[3]);
int  ms_ekf_cap_rotation_variance(ms_ekf *ekf);
int  ms_ekf_update_range(ms_ekf *ekf, int a, int b, ms_real z, ms_real *innovation, ms_real *s);
int  ms_ekf_update_barometers(ms_ekf *ekf, uint32_t mask, const ms_real *altitudes);

/**
 * One batch: predict, hold samples (order per cfg), cap, OC generator,
 * ranges sorted by pair, barometers. @p ranges need not be sorted.
 * @p acc is indexed by drone (only drones in @p acc_mask are read).
 */
int ms_ekf_apply_broadcast(ms_ekf *ekf, ms_real t,
                           uint32_t acc_mask, const ms_real (*acc)[3],
                           int n_ranges, const ms_range *ranges,
                           uint32_t baro_mask, const ms_real *baro,
                           ms_feed_result *result);

/* Queries */
/** Covariance entry (i, j) in either storage layout. */
ms_real ms_ekf_cov(const ms_ekf *ekf, int i, int j);
/** Set covariance entries (i, j) and (j, i). */
void    ms_ekf_set_cov(ms_ekf *ekf, int i, int j, ms_real v);
void    ms_ekf_position_of(const ms_ekf *ekf, int k, ms_real out[3]);   /* p_k - p_0 */
void    ms_ekf_velocity_of(const ms_ekf *ekf, int k, ms_real out[3]);
void    ms_ekf_pair_state(const ms_ekf *ekf, int a, int b, ms_real r[3], ms_real v[3]);
/** Covariance of (p_b - p_a) (d x d, row-major into out[9]). */
void    ms_ekf_pair_position_covariance(const ms_ekf *ekf, int a, int b, ms_real out[9]);
void    ms_ekf_rotation_generator(const ms_ekf *ekf, const ms_real *x, ms_real *out);
ms_real ms_ekf_rotation_std_deg(const ms_ekf *ekf);
void    ms_ekf_tilt_of(const ms_ekf *ekf, int k, ms_real out[2]);
int     ms_ekf_retune_tilt(ms_ekf *ekf, ms_real std, ms_real tau);
/** reference: 0 = drone1 (gamma_k - gamma_0), 1 = mean over all drones. */
int     ms_ekf_tilt_feedforward(const ms_ekf *ekf, int k, int reference, ms_real out[2]);
/** Number of other drones closer than @p distance, per drone (own estimate). */
void    ms_ekf_close_counts(const ms_ekf *ekf, ms_real distance, int *counts);

#endif

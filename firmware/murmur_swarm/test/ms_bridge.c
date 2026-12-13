/**
 * @file    ms_bridge.c
 * @brief   Flat C interface of murmur_swarm for the Python golden replay
 *          (ctypes; see test/golden_replay.py). Not part of the firmware.
 */
#include <stdlib.h>
#include <string.h>

#include "ms_cycle.h"
#include "ms_dither.h"
#include "ms_ekf.h"
#include "ms_guidance.h"
#include "ms_swarm.h"

#define MSB_CFG_LEN 18

int msb_max_drones(void) { return MS_MAX_DRONES; }
int msb_real_size(void) { return (int)sizeof(ms_real); }

static void cfg_from_array(ms_ekf_cfg *c, const double *v)
{
    c->process_acceleration_std = v[0];
    c->acceleration_noise_std = v[1];
    c->acceleration_sample_period_s = v[2];
    c->measurement_range_std = v[3];
    c->barometer_noise_std = v[4];
    c->initial_position_std = v[5];
    c->initial_velocity_std = v[6];
    c->min_range_for_update = v[7];
    c->estimate_acceleration_bias = v[8] != 0.0;
    c->acceleration_bias_std = v[9];
    c->acceleration_bias_random_walk = v[10];
    c->horizontal_bias_extra_std = v[11];
    c->horizontal_bias_extra_random_walk = v[12];
    c->horizontal_bias_time_constant_s = v[13];
    c->acceleration_sample_covers_elapsed_interval = v[14] != 0.0;
    c->observability_constrained = v[15] != 0.0;
    c->observability_constrained_transition = v[16] != 0.0;
    c->rotation_std_cap_deg = v[17];
}

void *msb_ekf_new(const double *cfg, int n, int d, const double *pos, const double *vel, int *status)
{
    ms_ekf_cfg c;
    ms_real p[MS_MAX_DRONES][3], v[MS_MAX_DRONES][3];
    cfg_from_array(&c, cfg);
    if (n > MS_MAX_DRONES) { *status = MS_ERR_ARG; return NULL; }
    for (int k = 0; k < n; ++k)
        for (int a = 0; a < 3; ++a) {
            p[k][a] = pos[3 * k + a];
            v[k][a] = vel ? vel[3 * k + a] : 0.0;
        }
    ms_ekf *e = (ms_ekf *)malloc(sizeof(ms_ekf));
    *status = ms_ekf_init(e, &c, n, d, (const ms_real(*)[3])p, vel ? (const ms_real(*)[3])v : NULL);
    if (*status != MS_OK) { free(e); return NULL; }
    return e;
}

void *msb_ekf_clone(const void *e)
{
    ms_ekf *c = (ms_ekf *)malloc(sizeof(ms_ekf));
    memcpy(c, e, sizeof(ms_ekf));
    return c;
}

void msb_free(void *p) { free(p); }

int msb_ekf_apply(void *ve, double t, unsigned acc_mask, const double *acc,
                  int nr, const int *ra, const int *rb, const double *rz,
                  unsigned baro_mask, const double *baro, unsigned char *fused)
{
    ms_ekf *e = (ms_ekf *)ve;
    ms_real A[MS_MAX_DRONES][3], B[MS_MAX_DRONES];
    ms_range R[MS_MAX_PAIRS * 2];
    for (int k = 0; k < e->n; ++k) {
        for (int a = 0; a < 3; ++a) A[k][a] = acc ? acc[3 * k + a] : 0.0;
        B[k] = baro ? baro[k] : 0.0;
    }
    for (int i = 0; i < nr; ++i) { R[i].a = (uint8_t)ra[i]; R[i].b = (uint8_t)rb[i]; R[i].z = rz[i]; }
    ms_feed_result res;
    const int rc = ms_ekf_apply_broadcast(e, t, acc_mask, (const ms_real(*)[3])A, nr, R, baro_mask, B, &res);
    if (fused) memcpy(fused, res.range_fused, MS_MAX_PAIRS);
    return rc;
}

int msb_ekf_set_state(void *ve, const double *x, const double *P, double t, const double *acc)
{
    ms_ekf *e = (ms_ekf *)ve;
    for (int i = 0; i < e->size; ++i) e->x[i] = x[i];
    for (int i = 0; i < e->size; ++i)
        for (int j = i; j < e->size; ++j) ms_ekf_set_cov(e, i, j, P[i * e->size + j]);
    e->filter_time_s = t;
    for (int k = 0; k < e->n; ++k)
        for (int a = 0; a < 3; ++a) e->acc[k][a] = acc[3 * k + a];
    e->oc_pending = 0;
    e->oc_gen_valid = 0;
    return e->size;
}

int msb_ekf_predict_mean(void *e, double t) { return ms_ekf_predict_mean_to((ms_ekf *)e, t); }

void msb_ekf_set_acc(void *e, int k, const double *a)
{
    ms_real v[3] = { a[0], a[1], a[2] };
    ms_ekf_set_acceleration((ms_ekf *)e, k, v);
}

int msb_ekf_get(const void *ve, double *x, double *P, double *t)
{
    const ms_ekf *e = (const ms_ekf *)ve;
    for (int i = 0; i < e->size; ++i) x[i] = e->x[i];
    if (P)
        for (int i = 0; i < e->size; ++i)
            for (int j = 0; j < e->size; ++j) P[i * e->size + j] = ms_ekf_cov(e, i, j);
    if (t) *t = e->filter_time_s;
    return e->size;
}

int msb_ekf_cap_count(const void *e) { return (int)((const ms_ekf *)e)->rotation_cap_activations; }
double msb_ekf_rotation_std_deg(const void *e) { return ms_ekf_rotation_std_deg((const ms_ekf *)e); }

int msb_ekf_tilt_ff(const void *e, int k, int ref, double *out)
{
    ms_real o[2];
    const int rc = ms_ekf_tilt_feedforward((const ms_ekf *)e, k, ref, o);
    out[0] = o[0];
    out[1] = o[1];
    return rc;
}

void msb_ekf_pair(const void *e, int a, int b, double *r, double *v, double *cov)
{
    ms_real rr[3], vv[3], cc[9];
    ms_ekf_pair_state((const ms_ekf *)e, a, b, rr, vv);
    ms_ekf_pair_position_covariance((const ms_ekf *)e, a, b, cc);
    for (int i = 0; i < 3; ++i) { r[i] = rr[i]; v[i] = vv[i]; }
    for (int i = 0; i < 9; ++i) cov[i] = cc[i];
}

void msb_ekf_close_counts(const void *e, double dist, int *counts) { ms_ekf_close_counts((const ms_ekf *)e, dist, counts); }

/* ---- cycle estimator ---- */
void *msb_cycle_new(const void *ekf)
{
    ms_cycle_est *c = (ms_cycle_est *)malloc(sizeof(ms_cycle_est));
    ms_cycle_init(c, (const ms_ekf *)ekf);
    return c;
}

void *msb_cycle_clone(const void *c)
{
    ms_cycle_est *d = (ms_cycle_est *)malloc(sizeof(ms_cycle_est));
    memcpy(d, c, sizeof(ms_cycle_est));
    return d;
}

int msb_cycle_push(void *vc, double t, unsigned acc_mask, const double *acc, unsigned baro_mask,
                   const double *baro, int nr, const int *cycles, const double *instants,
                   const int *ra, const int *rb, const double *rz)
{
    ms_cycle_est *c = (ms_cycle_est *)vc;
    ms_real A[MS_MAX_DRONES][3], B[MS_MAX_DRONES];
    ms_cycle_range R[MS_MAX_PAIRS * 2];
    for (int k = 0; k < MS_MAX_DRONES; ++k) {
        for (int a = 0; a < 3; ++a) A[k][a] = (acc && k < c->shared.n) ? acc[3 * k + a] : 0.0;
        B[k] = (baro && k < c->shared.n) ? baro[k] : 0.0;
    }
    for (int i = 0; i < nr; ++i) {
        R[i].cycle = cycles[i];
        R[i].instant = instants[i];
        R[i].a = (uint8_t)ra[i];
        R[i].b = (uint8_t)rb[i];
        R[i].z = rz[i];
    }
    return ms_cycle_push(c, t, acc_mask, (const ms_real(*)[3])A, baro_mask, B, nr, R);
}

int msb_cycle_push_ranges(void *vc, int nr, const int *cycles, const double *instants,
                          const int *ra, const int *rb, const double *rz)
{
    ms_cycle_range R[MS_MAX_PAIRS * 2];
    if (nr > MS_MAX_PAIRS * 2) return MS_ERR_FULL;
    for (int i = 0; i < nr; ++i) {
        R[i].cycle = cycles[i];
        R[i].instant = instants[i];
        R[i].a = (uint8_t)ra[i];
        R[i].b = (uint8_t)rb[i];
        R[i].z = rz[i];
    }
    return ms_cycle_push_ranges((ms_cycle_est *)vc, nr, R);
}

/* buffered sample count, newest pushed sample time, time of buffered sample i */
int msb_cycle_info(void *vc, double *last, int i, double *ti)
{
    ms_cycle_est *c = (ms_cycle_est *)vc;
    *last = c->last_sample_time_s;
    *ti = (i >= 0 && i < c->s_count) ? c->samples[(c->s_head + i) % MS_SAMPLE_CAP].t : -1.0;
    return c->s_count;
}

int msb_cycle_close(void *c, int n, const int *idx, const double *end, unsigned char *fused)
{
    int32_t I[64];
    ms_real E[64];
    uint8_t F[MS_MAX_PAIRS];
    memset(F, 0, sizeof(F));
    for (int i = 0; i < n && i < 64; ++i) { I[i] = idx[i]; E[i] = end[i]; }
    const int rc = ms_cycle_close((ms_cycle_est *)c, n, I, E, F);
    if (fused) memcpy(fused, F, MS_MAX_PAIRS);
    return rc;
}

int msb_cycle_sync(void *c) { return ms_cycle_sync_control((ms_cycle_est *)c); }
void *msb_cycle_shared(void *c) { return &((ms_cycle_est *)c)->shared; }
void *msb_cycle_control(void *c) { return &((ms_cycle_est *)c)->control; }

/* ---- dither ---- */
void msb_dither(int n, double amp, double base, double step, int has_stop, double stop, int k, double t,
                double tau, double *out15)
{
    ms_dither dz;
    ms_real p[3], v[3], a[3], j[3], ff[3];
    ms_dither_spread(&dz, n, amp, base, step, has_stop, stop);
    ms_dither_derivatives(&dz, k, t, p, v, a, j);
    ms_dither_feedforward(&dz, k, t, tau, ff);
    for (int i = 0; i < 3; ++i) {
        out15[i] = p[i]; out15[3 + i] = v[i]; out15[6 + i] = a[i]; out15[9 + i] = j[i]; out15[12 + i] = ff[i];
    }
}

/* ---- guidance ----
 * s: [dt, speed_coef, kp, kv, ki, alt_w, ctrl_int, band, limit, fmax, esat, min_dist]
 * av (NULL = off): [dmin, ds, gain, ksig, demerg, amax, damping, linear, has_emerg, emerg,
 *                   tangential, tspeed, share, brake_dec, brake_lat, brake_gain, brake_max,
 *                   brake_prio, freeze]
 */
static int guidance_core(const double *s, int n, int me, int sd, const double *desired, const double *alt,
                         const unsigned char *comm, const double *weights, ms_pair_estimate *pe,
                         const double *av, const double *raw, const int *counts, const unsigned char *stale,
                         double *integral, const double *curvel, double *out);

/* dz: [amp, base, step, has_stop, stop, t] or NULL */
int msb_guidance_ekf(const double *s, const void *ekf, int me, const double *dz, const double *desired,
                     const double *alt, const unsigned char *comm, const double *weights, const double *av,
                     const double *raw, const int *counts, const unsigned char *stale, double *integral,
                     const double *curvel, double *out)
{
    const ms_ekf *e = (const ms_ekf *)ekf;
    ms_pair_estimate pe[MS_MAX_DRONES];
    ms_dither dither;
    if (dz) ms_dither_spread(&dither, e->n, dz[0], dz[1], dz[2], dz[3] != 0.0, dz[4]);
    ms_swarm_pair_estimates(e, me, dz ? &dither : NULL, dz ? dz[5] : 0.0, pe);
    return guidance_core(s, e->n, me, e->d, desired, alt, comm, weights, pe, av, raw, counts, stale,
                         integral, curvel, out);
}

int msb_guidance(const double *s, int n, int me, int sd, const double *desired, const double *alt,
                 const unsigned char *comm, const double *weights, const double *pr, const double *pv,
                 const double *pcov, const unsigned char *has_cov, const double *av, const double *raw,
                 const int *counts, const unsigned char *stale, double *integral, const double *curvel,
                 double *out)
{
    ms_pair_estimate pe[MS_MAX_DRONES];
    for (int k = 0; k < n; ++k) {
        for (int a = 0; a < 3; ++a) { pe[k].r[a] = pr[3 * k + a]; pe[k].v[a] = pv[3 * k + a]; }
        for (int a = 0; a < 9; ++a) pe[k].cov[a] = pcov ? pcov[9 * k + a] : 0.0;
        pe[k].has_cov = has_cov ? has_cov[k] : 0;
    }
    return guidance_core(s, n, me, sd, desired, alt, comm, weights, pe, av, raw, counts, stale, integral,
                         curvel, out);
}

static int guidance_core(const double *s, int n, int me, int sd, const double *desired, const double *alt,
                         const unsigned char *comm, const double *weights, ms_pair_estimate *pe,
                         const double *av, const double *raw, const int *counts, const unsigned char *stale,
                         double *integral, const double *curvel, double *out)
{
    ms_guidance_input in;
    ms_avoidance A;
    ms_real D[MS_MAX_DRONES], H[MS_MAX_DRONES], W[MS_MAX_DRONES], RAW[MS_MAX_DRONES], I[MS_MAX_DRONES][2], V[3];
    memset(&in, 0, sizeof(in));
    in.n = n; in.point_index = me; in.spatial_dimension = sd;
    in.dt = s[0]; in.speed_coef = s[1]; in.position_gain = s[2]; in.velocity_gain = s[3];
    in.integral_gain = s[4]; in.relative_altitude_weight = s[5]; in.control_interval_s = s[6];
    in.integral_error_band_m = s[7]; in.integral_limit = s[8]; in.formation_max_acceleration = s[9];
    in.formation_error_saturation_m = s[10]; in.min_estimated_distance = s[11];
    for (int k = 0; k < n; ++k) {
        D[k] = desired[k];
        H[k] = alt ? alt[k] : 0.0;
        W[k] = weights ? weights[k] : 1.0;
        RAW[k] = raw ? raw[k] : 0.0;
        I[k][0] = integral ? integral[2 * k] : 0.0;
        I[k][1] = integral ? integral[2 * k + 1] : 0.0;
    }
    for (int a = 0; a < 3; ++a) V[a] = curvel ? curvel[a] : 0.0;
    in.desired_distances = D;
    in.desired_relative_altitudes = alt ? H : NULL;
    in.communication_enabled = comm;
    in.pair_weights = weights ? W : NULL;
    in.pairs = pe;
    in.raw_ranges = raw ? RAW : NULL;
    in.close_counts = counts;
    in.stale = stale;
    in.integral_state = integral ? I : NULL;
    in.current_velocity = V;
    if (av) {
        A.min_distance = av[0]; A.safety_distance = av[1]; A.gain = av[2]; A.uncertainty_sigmas = av[3];
        A.emergency_distance = av[4]; A.max_acceleration = av[5]; A.damping = av[6];
        A.profile_linear = av[7] != 0.0; A.has_emergency_acceleration = av[8] != 0.0;
        A.emergency_acceleration = av[9]; A.tangential = av[10]; A.tangential_speed = av[11];
        A.share_among_neighbours = av[12] != 0.0; A.braking_deceleration = av[13];
        A.braking_latency_s = av[14]; A.braking_gain = av[15]; A.braking_max_acceleration = av[16];
        A.braking_priority = av[17] != 0.0; A.freeze_integral = av[18] != 0.0;
        A.max_uncertainty_margin = av[19];
        in.avoidance = &A;
    }
    ms_real o[3];
    const int rc = ms_guidance_compute(&in, o);
    for (int a = 0; a < 3; ++a) out[a] = o[a];
    if (integral)
        for (int k = 0; k < n; ++k) { integral[2 * k] = I[k][0]; integral[2 * k + 1] = I[k][1]; }
    return rc;
}

int msb_ekf_predict(void *e, double t) { return ms_ekf_predict_to((ms_ekf *)e, t); }
int msb_ekf_retune_tilt(void *e, double std, double tau) { return ms_ekf_retune_tilt((ms_ekf *)e, std, tau); }

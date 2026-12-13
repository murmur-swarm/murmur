/**
 * @file    ms_ekf.c
 * @brief   Swarm relative-state EKF, C port of simulator/estimation/swarm_ekf.py.
 *
 * The covariance prediction never forms F: P <- F* P F*^T + Q is computed
 * with the block structure of F (identity / dt / -B columns, decay on gamma)
 * plus the OC rank-1 change F* = F + f g^T, and Q is evaluated per entry.
 */
#include "ms_ekf.h"

#include <math.h>
#include <string.h>

#define MS_PI ((ms_real)3.14159265358979323846)

/* Scratch shared by all filters (single-threaded use). */
#ifdef MS_PACKED_COV
#define MS_COV_LEN (MS_MAX_STATE * (MS_MAX_STATE + 1) / 2)
static ms_real s_T[MS_COV_LEN] MS_SCRATCH;     /* previous P (packed) */
#else
static ms_real s_T[MS_MAX_STATE * MS_MAX_STATE] MS_SCRATCH;
#endif
static ms_real s_col[MS_MAX_STATE];
static ms_real s_tmp[MS_MAX_STATE];
static ms_real s_f[MS_MAX_STATE];
static ms_real s_g[MS_MAX_STATE];
static ms_real s_w[MS_MAX_STATE];
static ms_real s_H[MS_MAX_STATE];
static ms_real s_PHt[MS_MAX_STATE];

#ifdef MS_PACKED_COV
/* Packed symmetric storage (MS_PACKED_COV, Crazyflie N >= 8): only the upper
   triangle is stored and updated. Same mathematics as the full layout; the
   rounding differs (sums in another order, no symmetrize average). */
static inline int pk(int s, int i, int j)
{
    if (i > j) { const int t = i; i = j; j = t; }
    return i * s - (i * (i - 1)) / 2 + (j - i);
}
#define PIDX(e, i, j) pk((e)->size, (i), (j))
#define PJ0(i) (i)          /* loops over j >= i only */
#else
#define PIDX(e, i, j) ((i) * (e)->size + (j))
#define PJ0(i) 0
#endif
#define PV(e, i, j) ((e)->P[PIDX(e, i, j)])

ms_real ms_ekf_cov(const ms_ekf *e, int i, int j) { return PV(e, i, j); }

void ms_ekf_set_cov(ms_ekf *e, int i, int j, ms_real v)
{
    e->P[PIDX(e, i, j)] = v;
    e->P[PIDX(e, j, i)] = v;
}

void ms_ekf_cfg_default(ms_ekf_cfg *c)
{
    memset(c, 0, sizeof(*c));
    c->process_acceleration_std = 0.35;
    c->acceleration_noise_std = 0.02;
    c->acceleration_sample_period_s = 0.025;
    c->measurement_range_std = 0.10;
    c->barometer_noise_std = 0.08;
    c->initial_position_std = 1.0;
    c->initial_velocity_std = 0.5;
    c->min_range_for_update = 1e-6;
    c->horizontal_bias_time_constant_s = 20.0;
    c->observability_constrained_transition = 1;
}

/* ---- helpers ------------------------------------------------------------- */

static inline ms_real coupling(int di, int dj) { return di == dj ? (ms_real)2.0 : (ms_real)1.0; }

/* block: 0 pos, 1 vel, 2 beta, 3 gamma */
static inline void classify(const ms_ekf *e, int i, int *blk, int *drone, int *axis)
{
    const int h = e->h, d = e->d;
    if (i < 3 * h) {
        *blk = i / h;
        *drone = (i % h) / d;
        *axis = (i % h) % d;
    } else {
        *blk = 3;
        *drone = (i - 3 * h) / 2;
        *axis = (i - 3 * h) % 2;
    }
}

static void relative_input(const ms_ekf *e, ms_real *u)
{
    for (int k = 1; k < e->n; ++k)
        for (int a = 0; a < e->d; ++a)
            u[(k - 1) * e->d + a] = e->acc[k][a] - e->acc[0][a];
}

/* (B z)_i: beta_i plus the GM tilt of the same drone on x/y. */
static inline ms_real bz_of(const ms_ekf *e, const ms_real *v, int i)
{
    ms_real bz = v[2 * e->h + i];
    if (e->gm) {
        const int a = i % e->d;
        if (a < 2) bz += v[3 * e->h + 2 * (i / e->d) + a];
    }
    return bz;
}

/* out = F0 v (bias model). */
static void apply_f0(const ms_ekf *e, ms_real dt, ms_real phi, const ms_real *v, ms_real *out)
{
    const int h = e->h;
    const ms_real hdt2 = (ms_real)0.5 * dt * dt;
    for (int i = 0; i < h; ++i) {
        const ms_real bz = bz_of(e, v, i);
        out[i] = v[i] + dt * v[h + i] - hdt2 * bz;
        out[h + i] = v[h + i] - dt * bz;
        out[2 * h + i] = v[2 * h + i];
    }
    for (int j = 0; j < e->gm; ++j) out[3 * h + j] = phi * v[3 * h + j];
}

/* Q entry of the bias models (random walk or Gauss-Markov tilt). */
static ms_real q_entry(const ms_ekf *e, int i, int j, ms_real dt, ms_real phi)
{
    int bi, di, ai, bj, dj, aj;
    classify(e, i, &bi, &di, &ai);
    classify(e, j, &bj, &dj, &aj);
    if (ai != aj) return 0.0;
    if (bi > bj) { int t = bi; bi = bj; bj = t; }
    const ms_real c = coupling(di, dj);
    const ms_real qa = e->psd * c;
    const ms_real walk = e->bias_walk2[ai] * c;
    const ms_real qg = (e->gm && ai < 2) ? (2.0 * e->gm_var / e->gm_tau) * c : 0.0;
    const ms_real bqb = walk + qg;
    const ms_real dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt, dt5 = dt4 * dt;
    switch (bi * 4 + bj) {
    case 0:  return qa * dt3 / 3 + bqb * dt5 / 20;          /* pos-pos   */
    case 1:  return qa * dt2 / 2 + bqb * dt4 / 8;           /* pos-vel   */
    case 2:  return -walk * dt3 / 6;                        /* pos-beta  */
    case 3:  return -qg * dt3 / 6;                          /* pos-gamma */
    case 5:  return qa * dt + bqb * dt3 / 3;                /* vel-vel   */
    case 6:  return -walk * dt2 / 2;                        /* vel-beta  */
    case 7:  return -qg * dt2 / 2;                          /* vel-gamma */
    case 10: return walk * dt;                              /* beta-beta */
    case 15: return e->gm_var * (1.0 - phi * phi) * c;      /* gamma-gamma */
    default: return 0.0;
    }
}

static void symmetrize(ms_ekf *e)
{
#ifdef MS_PACKED_COV
    (void)e;
    return;
#else
    const int s = e->size;
    for (int i = 0; i < s; ++i)
        for (int j = i + 1; j < s; ++j) {
            const ms_real v = (ms_real)0.5 * (e->P[PIDX(e, i, j)] + e->P[PIDX(e, j, i)]);
            e->P[PIDX(e, i, j)] = v;
            e->P[PIDX(e, j, i)] = v;
        }
#endif
}

/* ---- construction ---------------------------------------------------------- */

int ms_ekf_init(ms_ekf *e, const ms_ekf_cfg *cfg, int n, int d,
                const ms_real (*positions)[3], const ms_real (*velocities)[3])
{
    if (!e || !cfg || !positions || n < 2 || n > MS_MAX_DRONES || (d != 2 && d != 3) || d > MS_MAX_DIM)
        return MS_ERR_ARG;
    memset(e, 0, sizeof(*e));
    e->cfg = *cfg;
    e->n = n;
    e->d = d;
    e->m = n - 1;
    e->h = e->m * d;
    e->bias = cfg->estimate_acceleration_bias ? 1 : 0;
    e->gm_tau = cfg->horizontal_bias_time_constant_s;
    if (!(e->gm_tau >= 0.0) || !isfinite(e->gm_tau)) return MS_ERR_ARG;
    const int gauss_markov = e->gm_tau > 0.0 && cfg->horizontal_bias_extra_std > 0.0;
    if (gauss_markov && !e->bias) return MS_ERR_ARG;
    if (gauss_markov && cfg->horizontal_bias_extra_random_walk != 0.0) return MS_ERR_ARG;
    if (cfg->observability_constrained && !e->bias) return MS_ERR_ARG;
    e->gm = gauss_markov ? 2 * e->m : 0;
    e->gm_var = gauss_markov ? cfg->horizontal_bias_extra_std * cfg->horizontal_bias_extra_std : 0.0;
    e->size = (e->bias ? 3 : 2) * e->h + e->gm;
    for (int a = 0; a < 3; ++a) {
        const int horizontal = (a < 2) && !gauss_markov;
        e->bias_var0[a] = cfg->acceleration_bias_std * cfg->acceleration_bias_std
            + horizontal * (cfg->horizontal_bias_extra_std * cfg->horizontal_bias_extra_std);
        e->bias_walk2[a] = cfg->acceleration_bias_random_walk * cfg->acceleration_bias_random_walk
            + horizontal * (cfg->horizontal_bias_extra_random_walk * cfg->horizontal_bias_extra_random_walk);
    }
    e->psd = 0.5 * cfg->process_acceleration_std * cfg->process_acceleration_std
        + cfg->acceleration_noise_std * cfg->acceleration_noise_std * cfg->acceleration_sample_period_s;

    const int h = e->h;
    for (int k = 1; k < n; ++k)
        for (int a = 0; a < d; ++a) {
            e->x[(k - 1) * d + a] = positions[k][a] - positions[0][a];
            e->x[h + (k - 1) * d + a] = velocities ? velocities[k][a] - velocities[0][a] : 0.0;
        }
    const ms_real pv = cfg->initial_position_std * cfg->initial_position_std;
    const ms_real vv = cfg->initial_velocity_std * cfg->initial_velocity_std;
    for (int i = 0; i < e->size; ++i)
        for (int j = 0; j < e->size; ++j) {
            int bi, di, ai, bj, dj, aj;
            classify(e, i, &bi, &di, &ai);
            classify(e, j, &bj, &dj, &aj);
            ms_real v = 0.0;
            if (bi == bj && ai == aj) {
                const ms_real c = coupling(di, dj);
                if (bi == 0) v = pv * c;
                else if (bi == 1) v = vv * c;
                else if (bi == 2) v = e->bias_var0[ai] * c;
                else v = e->gm_var * c;
            }
            e->P[PIDX(e, i, j)] = v;
        }
    return MS_OK;
}

/* ---- rotation generator ------------------------------------------------------- */

void ms_ekf_rotation_generator(const ms_ekf *e, const ms_real *x, ms_real *out)
{
    const int h = e->h, d = e->d;
    if (!x) x = e->x;
    for (int k = 0; k < e->m; ++k) {
        const int o = k * d;
        out[o] = -x[o + 1];         out[o + 1] = x[o];
        out[h + o] = -x[h + o + 1]; out[h + o + 1] = x[h + o];
        if (d == 3) { out[o + 2] = 0.0; out[h + o + 2] = 0.0; }
    }
    if (e->bias) {
        ms_real u[3 * MS_MAX_OTHERS];
        relative_input(e, u);
        for (int k = 0; k < e->m; ++k) {
            const int o = k * d;
            const ms_real w0 = u[o] - x[2 * h + o];
            const ms_real w1 = u[o + 1] - x[2 * h + o + 1];
            out[2 * h + o] = -(-w1);
            out[2 * h + o + 1] = -w0;
            if (d == 3) out[2 * h + o + 2] = -0.0;
        }
    }
    for (int k = 0; k < e->gm / 2; ++k) {
        out[3 * h + 2 * k] = -x[3 * h + 2 * k + 1];
        out[3 * h + 2 * k + 1] = x[3 * h + 2 * k];
    }
}

/* ---- prediction ------------------------------------------------------------------ */

#ifndef MS_PACKED_COV
static void predict_no_bias_cov(ms_ekf *e, ms_real dt)
{
    const int h = e->h, s = e->size, d = e->d;
    const ms_real dt2 = dt * dt, dt3 = ms_pow(dt, 3.0);
    /* new P from the old blocks; ppv row-major copy first */
    for (int i = 0; i < h; ++i)
        for (int j = 0; j < h; ++j) {
            const ms_real ppp = e->P[i * s + j], ppv = e->P[i * s + h + j];
            const ms_real pvp = e->P[(h + i) * s + j], pvv = e->P[(h + i) * s + h + j];
            const ms_real q = (i % d == j % d) ? e->psd * coupling(i / d, j / d) : 0.0;
            s_T[i * s + j] = ppp + dt * (pvp + ppv) + dt2 * pvv + q * (dt3 / 3.0);
            s_T[i * s + h + j] = ppv + dt * pvv + q * (dt2 / 2.0);
            s_T[(h + i) * s + h + j] = pvv + q * dt;
        }
    for (int i = 0; i < h; ++i)
        for (int j = 0; j < h; ++j) {
            e->P[i * s + j] = s_T[i * s + j];
            e->P[i * s + h + j] = s_T[i * s + h + j];
            e->P[(h + j) * s + i] = s_T[i * s + h + j];
            e->P[(h + i) * s + h + j] = s_T[(h + i) * s + h + j];
        }
}

static void predict_bias_cov(ms_ekf *e, ms_real dt, ms_real phi, const ms_real *x_prior)
{
    const int s = e->size;
    int rank1 = 0;
    if (e->oc_pending) {
        ms_ekf_rotation_generator(e, e->oc_pre, s_g);     /* n- */
        ms_ekf_rotation_generator(e, x_prior, s_tmp);     /* n+ */
        ms_real norm2 = 0.0;
        for (int i = 0; i < s; ++i) norm2 += s_g[i] * s_g[i];
        if (norm2 > 0.0) {
            for (int i = 0; i < s; ++i) s_col[i] = s_tmp[i] - s_g[i];
            apply_f0(e, dt, phi, s_col, s_f);
            for (int i = 0; i < s; ++i) s_f[i] /= norm2;
            rank1 = 1;
        }
        e->oc_pending = 0;
    }
    /* T = (F* P)^T: row j = F0 P[j,:] (+ w_j f) */
    for (int j = 0; j < s; ++j) apply_f0(e, dt, phi, &e->P[j * s], &s_T[j * s]);
    if (rank1) {
        for (int j = 0; j < s; ++j) {
            ms_real w = 0.0;
            for (int k = 0; k < s; ++k) w += e->P[j * s + k] * s_g[k];
            s_w[j] = w;
        }
        for (int j = 0; j < s; ++j)
            for (int k = 0; k < s; ++k) s_T[j * s + k] += s_w[j] * s_f[k];
    }
    /* P = A F*^T + Q, A = T^T */
    for (int i = 0; i < s; ++i) {
        ms_real ag = 0.0;
        for (int k = 0; k < s; ++k) {
            s_col[k] = s_T[k * s + i];
            if (rank1) ag += s_col[k] * s_g[k];
        }
        apply_f0(e, dt, phi, s_col, &e->P[i * s]);
        if (rank1)
            for (int j = 0; j < s; ++j) e->P[i * s + j] += ag * s_f[j];
    }
    for (int i = 0; i < s; ++i)
        for (int j = 0; j < s; ++j) e->P[i * s + j] += q_entry(e, i, j, dt, phi);
    symmetrize(e);
}
#else
/* Row i of F0 (bias model, or [[I, dt I], [0, I]] without bias states):
   at most 4 non-zeros. Mirrors apply_f0 / predict_no_bias_cov. */
static int f0_row(const ms_ekf *e, ms_real dt, ms_real phi, int i, int *idx, ms_real *val)
{
    const int h = e->h, d = e->d;
    const ms_real hdt2 = (ms_real)0.5 * dt * dt;
    int n = 0;
    if (i < h) {
        idx[n] = i; val[n++] = 1.0;
        idx[n] = h + i; val[n++] = dt;
        if (e->bias) {
            idx[n] = 2 * h + i; val[n++] = -hdt2;
            const int a = i % d;
            if (e->gm && a < 2) { idx[n] = 3 * h + 2 * (i / d) + a; val[n++] = -hdt2; }
        }
    } else if (i < 2 * h) {
        const int r = i - h;
        idx[n] = i; val[n++] = 1.0;
        if (e->bias) {
            idx[n] = 2 * h + r; val[n++] = -dt;
            const int a = r % d;
            if (e->gm && a < 2) { idx[n] = 3 * h + 2 * (r / d) + a; val[n++] = -dt; }
        }
    } else if (i < 3 * h) {
        idx[n] = i; val[n++] = 1.0;
    } else {
        idx[n] = i; val[n++] = phi;
    }
    return n;
}

/* P <- F* P F*^T + Q on the upper triangle, F* = F0 + f g^T (OC rank-1):
   F* P F*^T = F0 P F0^T + f u^T + u f^T + c f f^T, u = F0 (P g), c = g^T P g. */
static void predict_cov_packed(ms_ekf *e, ms_real dt, ms_real phi, const ms_real *x_prior)
{
    const int s = e->size, len = s * (s + 1) / 2;
    int rank1 = 0;
    ms_real c = 0.0;
    if (e->bias && e->oc_pending) {
        ms_ekf_rotation_generator(e, e->oc_pre, s_g);     /* n- */
        ms_ekf_rotation_generator(e, x_prior, s_tmp);     /* n+ */
        ms_real norm2 = 0.0;
        for (int i = 0; i < s; ++i) norm2 += s_g[i] * s_g[i];
        if (norm2 > 0.0) {
            for (int i = 0; i < s; ++i) s_col[i] = s_tmp[i] - s_g[i];
            apply_f0(e, dt, phi, s_col, s_f);
            for (int i = 0; i < s; ++i) s_f[i] /= norm2;
            rank1 = 1;
        }
        e->oc_pending = 0;
    }
    if (!e->bias) e->oc_pending = 0;
    memcpy(s_T, e->P, sizeof(ms_real) * (size_t)len);
#define OLD(a, b) s_T[pk(s, (a), (b))]
    if (rank1) {
        for (int j = 0; j < s; ++j) {
            ms_real w = 0.0;
            for (int k = 0; k < s; ++k) w += OLD(j, k) * s_g[k];
            s_w[j] = w;
        }
        for (int j = 0; j < s; ++j) c += s_g[j] * s_w[j];
        apply_f0(e, dt, phi, s_w, s_tmp);                 /* u = F0 w */
    }
    int ia[4], ja[4];
    ms_real va[4], vb[4];
    for (int i = 0; i < s; ++i) {
        const int ni = f0_row(e, dt, phi, i, ia, va);
        for (int j = i; j < s; ++j) {
            const int nj = f0_row(e, dt, phi, j, ja, vb);
            ms_real v = 0.0;
            for (int p = 0; p < ni; ++p) {
                ms_real r = 0.0;
                for (int q = 0; q < nj; ++q) r += OLD(ia[p], ja[q]) * vb[q];
                v += va[p] * r;
            }
            if (rank1) v += s_f[i] * s_tmp[j] + s_tmp[i] * s_f[j] + c * s_f[i] * s_f[j];
            if (e->bias) {
                v += q_entry(e, i, j, dt, phi);
            } else if (i % e->d == j % e->d) {            /* = predict_no_bias_cov */
                const int bi = i / e->h, bj = j / e->h;
                const ms_real q = e->psd * coupling((i % e->h) / e->d, (j % e->h) / e->d);
                const ms_real dt2 = dt * dt, dt3 = ms_pow(dt, 3.0);
                v += (bi == 0 && bj == 0) ? q * (dt3 / 3.0) : (bi == 1 && bj == 1) ? q * dt : q * (dt2 / 2.0);
            }
            e->P[pk(s, i, j)] = v;
        }
    }
#undef OLD
}
#endif

static void propagate_state(ms_ekf *e, ms_real dt, ms_real phi)
{
    const int h = e->h;
    ms_real u[3 * MS_MAX_OTHERS];
    relative_input(e, u);
    for (int i = 0; i < h; ++i) {
        const ms_real acc = e->bias ? u[i] - bz_of(e, e->x, i) : u[i];
        const ms_real pos = e->x[i], vel = e->x[h + i];
        e->x[i] = pos + dt * vel + 0.5 * dt * dt * acc;
        e->x[h + i] = vel + dt * acc;
    }
    for (int j = 0; j < e->gm; ++j) e->x[3 * h + j] = phi * e->x[3 * h + j];
}

int ms_ekf_predict_to(ms_ekf *e, ms_real t)
{
    if (!isfinite(t)) return MS_ERR_ARG;
    const ms_real dt = t - e->filter_time_s;
    if (dt < 0.0) return MS_ERR_TIME;
    if (dt == 0.0) return MS_OK;
    const ms_real phi = e->gm ? ms_exp(-dt / e->gm_tau) : 1.0;
#ifdef MS_PACKED_COV
    {
        ms_real x_prior[MS_MAX_STATE];
        memcpy(x_prior, e->x, sizeof(ms_real) * (size_t)e->size);
        propagate_state(e, dt, phi);
        predict_cov_packed(e, dt, phi, x_prior);
    }
#else
    if (!e->bias) {
        propagate_state(e, dt, phi);
        predict_no_bias_cov(e, dt);
    } else {
        ms_real x_prior[MS_MAX_STATE];
        memcpy(x_prior, e->x, sizeof(ms_real) * (size_t)e->size);
        propagate_state(e, dt, phi);
        predict_bias_cov(e, dt, phi, x_prior);
    }
#endif
    e->filter_time_s = t;
    return MS_OK;
}

int ms_ekf_predict_mean_to(ms_ekf *e, ms_real t)
{
    const ms_real dt = t - e->filter_time_s;
    if (dt < 0.0) return MS_ERR_TIME;
    if (dt == 0.0) return MS_OK;
    const ms_real phi = e->gm ? ms_exp(-dt / e->gm_tau) : 1.0;
    propagate_state(e, dt, phi);
    e->filter_time_s = t;
    return MS_OK;
}

void ms_ekf_set_acceleration(ms_ekf *e, int k, const ms_real acc[3])
{
    for (int a = 0; a < e->d; ++a) e->acc[k][a] = acc[a];
}

/* ---- updates ----------------------------------------------------------------------- */

static void scalar_update(ms_ekf *e, const ms_real *H, ms_real innovation, ms_real variance, ms_real *S_out)
{
    const int s = e->size;
    ms_real S = 0.0;
    for (int i = 0; i < s; ++i) {
        ms_real v = 0.0;
        for (int k = 0; k < s; ++k) v += PV(e, i, k) * H[k];
        s_PHt[i] = v;
    }
    for (int i = 0; i < s; ++i) S += H[i] * s_PHt[i];
    S += variance;
    for (int i = 0; i < s; ++i) e->x[i] = e->x[i] + (s_PHt[i] / S) * innovation;
    for (int i = 0; i < s; ++i)
        for (int j = PJ0(i); j < s; ++j) PV(e, i, j) -= s_PHt[i] * s_PHt[j] / S;
    symmetrize(e);
    if (S_out) *S_out = S;
}

void ms_ekf_position_of(const ms_ekf *e, int k, ms_real out[3])
{
    for (int a = 0; a < 3; ++a) out[a] = 0.0;
    if (k == 0) return;
    for (int a = 0; a < e->d; ++a) out[a] = e->x[(k - 1) * e->d + a];
}

void ms_ekf_velocity_of(const ms_ekf *e, int k, ms_real out[3])
{
    for (int a = 0; a < 3; ++a) out[a] = 0.0;
    if (k == 0) return;
    for (int a = 0; a < e->d; ++a) out[a] = e->x[e->h + (k - 1) * e->d + a];
}

void ms_ekf_pair_state(const ms_ekf *e, int a, int b, ms_real r[3], ms_real v[3])
{
    ms_real pa[3], pb[3], va[3], vb[3];
    ms_ekf_position_of(e, a, pa);
    ms_ekf_position_of(e, b, pb);
    ms_ekf_velocity_of(e, a, va);
    ms_ekf_velocity_of(e, b, vb);
    for (int i = 0; i < 3; ++i) { r[i] = pb[i] - pa[i]; v[i] = vb[i] - va[i]; }
}

void ms_ekf_pair_position_covariance(const ms_ekf *e, int a, int b, ms_real out[9])
{
    const int d = e->d;
    for (int i = 0; i < 9; ++i) out[i] = 0.0;
    const int ks[2] = { b, a };
    const ms_real sg[2] = { 1.0, -1.0 };
    for (int p = 0; p < 2; ++p)
        for (int q = 0; q < 2; ++q) {
            if (ks[p] == 0 || ks[q] == 0) continue;
            const int oi = (ks[p] - 1) * d, oj = (ks[q] - 1) * d;
            for (int i = 0; i < d; ++i)
                for (int j = 0; j < d; ++j)
                    out[i * d + j] += sg[p] * sg[q] * PV(e, oi + i, oj + j);
        }
}

int ms_ekf_update_range(ms_ekf *e, int a, int b, ms_real z, ms_real *innovation, ms_real *S)
{
    if (a < 0 || b < 0 || a >= e->n || b >= e->n || a == b) return MS_ERR_ARG;
    if (!isfinite(z)) return 1;  /* skipped */
    ms_real pa[3], pb[3], r[3];
    ms_ekf_position_of(e, a, pa);
    ms_ekf_position_of(e, b, pb);
    ms_real d2 = 0.0;
    for (int i = 0; i < e->d; ++i) { r[i] = pb[i] - pa[i]; d2 += r[i] * r[i]; }
    const ms_real dist = ms_sqrt(d2);
    if (dist <= e->cfg.min_range_for_update) return 1;
    const int s = e->size;
    for (int i = 0; i < s; ++i) s_H[i] = 0.0;
    for (int i = 0; i < e->d; ++i) {
        const ms_real u = r[i] / dist;
        if (b != 0) s_H[(b - 1) * e->d + i] += u;
        if (a != 0) s_H[(a - 1) * e->d + i] -= u;
    }
    if (e->oc_gen_valid) {
        ms_real hn = 0.0, nn = 0.0;
        for (int i = 0; i < s; ++i) { hn += s_H[i] * e->oc_gen[i]; nn += e->oc_gen[i] * e->oc_gen[i]; }
        const ms_real c = hn / nn;
        for (int i = 0; i < s; ++i) s_H[i] = s_H[i] - c * e->oc_gen[i];
    }
    const ms_real innov = z - dist;
    scalar_update(e, s_H, innov, e->cfg.measurement_range_std * e->cfg.measurement_range_std, S);
    if (innovation) *innovation = innov;
    return MS_OK;
}

int ms_ekf_update_barometers(ms_ekf *e, uint32_t mask, const ms_real *alt)
{
    if (e->d != 3 || !alt) return 0;
    int drones[MS_MAX_DRONES], cnt = 0;
    for (int k = 0; k < e->n; ++k)
        if ((mask >> k) & 1u && isfinite(alt[k])) drones[cnt++] = k;
    if (cnt < 2) return 0;
    const int ref = drones[0], m = cnt - 1, s = e->size;
    ms_real sd = e->cfg.barometer_noise_std > 1e-4 ? e->cfg.barometer_noise_std : 1e-4;
    const ms_real sigma2 = sd * sd;
    ms_real L[MS_MAX_OTHERS][MS_MAX_OTHERS];
    /* Cholesky of sigma2 (I + 1 1^T) */
    for (int i = 0; i < m; ++i)
        for (int j = 0; j <= i; ++j) {
            ms_real v = sigma2 * ((i == j) ? 2.0 : 1.0);
            for (int k = 0; k < j; ++k) v -= L[i][k] * L[j][k];
            if (i == j) {
                if (v <= 0.0) return MS_ERR_NUMERIC;
                L[i][i] = ms_sqrt(v);
            } else {
                L[i][j] = v / L[j][j];
            }
        }
    static ms_real Hw[MS_MAX_OTHERS][MS_MAX_STATE];
    ms_real yw[MS_MAX_OTHERS];
    for (int row = 0; row < m; ++row) {
        const int k = drones[row + 1];
        ms_real y = alt[k] - alt[ref];
        for (int i = 0; i < s; ++i) s_tmp[i] = 0.0;
        s_tmp[(k - 1) * e->d + 2] += 1.0;
        if (ref != 0) s_tmp[(ref - 1) * e->d + 2] -= 1.0;
        for (int j = 0; j < row; ++j) {
            y -= L[row][j] * yw[j];
            for (int i = 0; i < s; ++i) s_tmp[i] -= L[row][j] * Hw[j][i];
        }
        yw[row] = y / L[row][row];
        for (int i = 0; i < s; ++i) Hw[row][i] = s_tmp[i] / L[row][row];
    }
    for (int row = 0; row < m; ++row) {
        ms_real hx = 0.0;
        for (int i = 0; i < s; ++i) hx += Hw[row][i] * e->x[i];
        scalar_update(e, Hw[row], yw[row] - hx, 1.0, 0);
    }
    return m;
}

/* ---- rotation cap -------------------------------------------------------------------- */

static int rotation_angle_row(const ms_ekf *e, ms_real *H)
{
    ms_real n[MS_MAX_STATE];
    ms_ekf_rotation_generator(e, e->x, n);
    ms_real norm2 = 0.0;
    for (int i = 0; i < e->h; ++i) norm2 += n[i] * n[i];
    if (norm2 <= 0.0) return 0;
    for (int i = 0; i < e->size; ++i) H[i] = i < e->h ? n[i] / norm2 : 0.0;
    return 1;
}

ms_real ms_ekf_rotation_std_deg(const ms_ekf *e)
{
    ms_real H[MS_MAX_STATE];
    if (!rotation_angle_row(e, H)) return NAN;
    ms_real v = 0.0;
    for (int i = 0; i < e->h; ++i)
        for (int j = 0; j < e->h; ++j) v += H[i] * PV(e, i, j) * H[j];
    return ms_sqrt(v > 0.0 ? v : 0.0) * 180.0 / MS_PI;
}

int ms_ekf_cap_rotation_variance(ms_ekf *e)
{
    const ms_real cap = e->cfg.rotation_std_cap_deg * (MS_PI / 180.0);
    if (cap <= 0.0) return 0;
    if (!rotation_angle_row(e, s_H)) return 0;
    const int s = e->size;
    for (int i = 0; i < s; ++i) {
        ms_real v = 0.0;
        for (int k = 0; k < e->h; ++k) v += PV(e, i, k) * s_H[k];
        s_PHt[i] = v;
    }
    ms_real sv = 0.0;
    for (int i = 0; i < s; ++i) sv += s_H[i] * s_PHt[i];
    const ms_real cap2 = cap * cap;
    if (sv <= cap2 * (1.0 + 1e-6)) return 0;
    const ms_real R = sv * cap2 / (sv - cap2);
    for (int i = 0; i < s; ++i)
        for (int j = PJ0(i); j < s; ++j) PV(e, i, j) -= s_PHt[i] * s_PHt[j] / (sv + R);
    symmetrize(e);
    e->rotation_cap_activations++;
    return 1;
}

/* ---- batch ------------------------------------------------------------------------------ */

int ms_ekf_apply_broadcast(ms_ekf *e, ms_real t,
                           uint32_t acc_mask, const ms_real (*acc)[3],
                           int n_ranges, const ms_range *ranges,
                           uint32_t baro_mask, const ms_real *baro,
                           ms_feed_result *res)
{
    int rc;
    ms_feed_result local;
    if (!res) res = &local;
    memset(res, 0, sizeof(*res));
    res->acc_mask = acc_mask;
    if (e->cfg.acceleration_sample_covers_elapsed_interval) {
        for (int k = 0; k < e->n; ++k)
            if ((acc_mask >> k) & 1u) ms_ekf_set_acceleration(e, k, acc[k]);
        if ((rc = ms_ekf_predict_to(e, t)) != MS_OK) return rc;
    } else {
        if ((rc = ms_ekf_predict_to(e, t)) != MS_OK) return rc;
        for (int k = 0; k < e->n; ++k)
            if ((acc_mask >> k) & 1u) ms_ekf_set_acceleration(e, k, acc[k]);
    }
    ms_ekf_cap_rotation_variance(e);
    ms_real x_before[MS_MAX_STATE];
    memcpy(x_before, e->x, sizeof(ms_real) * (size_t)e->size);
    e->oc_gen_valid = 0;
    if (e->cfg.observability_constrained) {
        ms_ekf_rotation_generator(e, e->x, e->oc_gen);
        ms_real nn = 0.0;
        for (int i = 0; i < e->size; ++i) nn += e->oc_gen[i] * e->oc_gen[i];
        e->oc_gen_valid = nn > 0.0;
    }
    /* ranges in pair order */
    int order[MS_MAX_PAIRS * 2];
    if (n_ranges > MS_MAX_PAIRS * 2) n_ranges = MS_MAX_PAIRS * 2;
    for (int i = 0; i < n_ranges; ++i) {
        int j = i;
        const int key = ranges[i].a * MS_MAX_DRONES + ranges[i].b;
        while (j > 0 && ranges[order[j - 1]].a * MS_MAX_DRONES + ranges[order[j - 1]].b > key) {
            order[j] = order[j - 1];
            --j;
        }
        order[j] = i;
    }
    int fused = 0;
    for (int i = 0; i < n_ranges; ++i) {
        const ms_range *r = &ranges[order[i]];
        rc = ms_ekf_update_range(e, r->a, r->b, r->z, 0, 0);
        if (rc < 0) { e->oc_gen_valid = 0; return rc; }
        if (rc == MS_OK) {
            res->range_fused[ms_pair_index(r->a, r->b, e->n)] = 1;
            ++fused;
        }
    }
    res->n_ranges_fused = fused;
    rc = ms_ekf_update_barometers(e, baro_mask, baro);
    e->oc_gen_valid = 0;
    if (rc < 0) return rc;
    if (rc > 0) res->baro_mask = baro_mask;
    if (e->cfg.observability_constrained && e->cfg.observability_constrained_transition
        && (fused || rc > 0) && !e->oc_pending) {
        memcpy(e->oc_pre, x_before, sizeof(ms_real) * (size_t)e->size);
        e->oc_pending = 1;
    }
    return MS_OK;
}

/* ---- tilt / diagnostics --------------------------------------------------------------- */

/* Change the Gauss-Markov tilt model in flight (std [m/s^2], tau [s]); a larger
   std adds the variance difference to the tilt states (coupling (I + 11') x I2),
   a smaller one leaves P. = SwarmEKF.retune_tilt. */
int ms_ekf_retune_tilt(ms_ekf *e, ms_real std, ms_real tau)
{
    if (!e->gm || !(std > 0.0) || !(tau > 0.0) || !isfinite(std) || !isfinite(tau)) return MS_ERR_ARG;
    const ms_real new_var = std * std;
    if (new_var > e->gm_var) {
        const ms_real dv = new_var - e->gm_var;
        const int o = 3 * e->h;
        for (int i = 0; i < e->gm; ++i)
            for (int j = PJ0(i); j < e->gm; ++j)
                if ((i & 1) == (j & 1))
                    e->P[PIDX(e, o + i, o + j)] += dv * coupling(i >> 1, j >> 1);
    }
    e->gm_var = new_var;
    e->gm_tau = tau;
    e->cfg.horizontal_bias_extra_std = std;
    e->cfg.horizontal_bias_time_constant_s = tau;
    return MS_OK;
}

void ms_ekf_tilt_of(const ms_ekf *e, int k, ms_real out[2])
{
    out[0] = out[1] = 0.0;
    if (k == 0 || !e->gm) return;
    const int o = 3 * e->h + 2 * (k - 1);
    out[0] = e->x[o];
    out[1] = e->x[o + 1];
}

int ms_ekf_tilt_feedforward(const ms_ekf *e, int k, int reference, ms_real out[2])
{
    if (!e->gm) return MS_ERR_ARG;
    ms_ekf_tilt_of(e, k, out);
    if (reference == 0) return MS_OK;
    if (reference != 1) return MS_ERR_ARG;
    ms_real sx = 0.0, sy = 0.0;
    for (int j = 0; j < e->m; ++j) {
        sx += e->x[3 * e->h + 2 * j];
        sy += e->x[3 * e->h + 2 * j + 1];
    }
    out[0] -= sx / e->n;
    out[1] -= sy / e->n;
    return MS_OK;
}

void ms_ekf_close_counts(const ms_ekf *e, ms_real distance, int *counts)
{
    ms_real p[MS_MAX_DRONES][3];
    for (int k = 0; k < e->n; ++k) ms_ekf_position_of(e, k, p[k]);
    for (int i = 0; i < e->n; ++i) {
        counts[i] = 0;
        for (int j = 0; j < e->n; ++j) {
            if (i == j) continue;
            ms_real d2 = 0.0;
            for (int a = 0; a < e->d; ++a) d2 += (p[i][a] - p[j][a]) * (p[i][a] - p[j][a]);
            if (ms_sqrt(d2) < distance) counts[i]++;
        }
    }
}

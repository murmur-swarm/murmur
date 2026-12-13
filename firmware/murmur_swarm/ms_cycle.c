/**
 * @file    ms_cycle.c
 * @brief   Cycle-synchronous swarm EKF copy, see ms_cycle.h.
 */
#include "ms_cycle.h"

#include <math.h>
#include <string.h>

ms_real ms_pairwise_sum(const ms_real *a, int n)
{
    if (n < 8) {
        ms_real res = 0.0;
        for (int i = 0; i < n; ++i) res += a[i];
        return res;
    }
    if (n <= 128) {
        ms_real r[8];
        int i;
        for (i = 0; i < 8; ++i) r[i] = a[i];
        for (i = 8; i < n - (n % 8); i += 8)
            for (int j = 0; j < 8; ++j) r[j] += a[i + j];
        ms_real res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
        for (; i < n; ++i) res += a[i];
        return res;
    }
    int n2 = n / 2;
    n2 -= n2 % 8;
    return ms_pairwise_sum(a, n2) + ms_pairwise_sum(a + n2, n - n2);
}

void ms_cycle_init(ms_cycle_est *c, const ms_ekf *initial)
{
    /* @p initial may be &c->shared (initialised in place: no second
     * full-size filter needed on the MCU) */
    if (initial != &c->shared) c->shared = *initial;
    c->control = c->shared;
    c->s_head = c->s_count = 0;
    c->n_ranges = 0;
    c->fused_cycles = c->fused_ranges = 0;
    c->control_time_s = initial->filter_time_s;
    c->last_sample_time_s = -INFINITY;
    c->time_resolution_s = 0.004;
}

#define SAMPLE_AT(c, i) (&(c)->samples[((c)->s_head + (i)) % MS_SAMPLE_CAP])

static void put_entries(ms_sample *s, uint32_t acc_mask, const ms_real (*acc)[3],
                        uint32_t baro_mask, const ms_real *baro)
{
    for (int k = 0; k < MS_MAX_DRONES; ++k) {
        if (acc && ((acc_mask >> k) & 1u)) {
            memcpy(s->acc[k], acc[k], sizeof(s->acc[k]));
            s->acc_mask |= 1u << k;
        }
        if (baro && ((baro_mask >> k) & 1u)) {
            s->baro[k] = baro[k];
            s->baro_mask |= 1u << k;
        }
    }
}

int ms_cycle_push_ranges(ms_cycle_est *c, int n_ranges, const ms_cycle_range *ranges)
{
    if (n_ranges < 0 || c->n_ranges + n_ranges > MS_CYCLE_RANGE_CAP) return MS_ERR_FULL;
    for (int i = 0; i < n_ranges; ++i) c->ranges[c->n_ranges++] = ranges[i];
    return MS_OK;
}

int ms_cycle_push(ms_cycle_est *c, ms_real t,
                  uint32_t acc_mask, const ms_real (*acc)[3],
                  uint32_t baro_mask, const ms_real *baro,
                  int n_ranges, const ms_cycle_range *ranges)
{
    if (c->n_ranges + n_ranges > MS_CYCLE_RANGE_CAP) return MS_ERR_FULL;
    if (!acc) acc_mask = 0;
    if (!baro) baro_mask = 0;
    if (c->s_count == 0 || t > SAMPLE_AT(c, c->s_count - 1)->t) {
        /* in order (the usual case) */
        if (c->s_count >= MS_SAMPLE_CAP) return MS_ERR_FULL;
        ms_sample *s = SAMPLE_AT(c, c->s_count);
        memset(s, 0, sizeof(*s));
        s->t = t;
        put_entries(s, acc_mask, acc, baro_mask, baro);
        c->s_count++;
    } else {
        int index = c->s_count;
        while (index > 0 && SAMPLE_AT(c, index - 1)->t > t) --index;
        if (index > 0 && SAMPLE_AT(c, index - 1)->t == t) {
            put_entries(SAMPLE_AT(c, index - 1), acc_mask, acc, baro_mask, baro);
        } else {
            if (c->s_count >= MS_SAMPLE_CAP) return MS_ERR_FULL;
            for (int i = c->s_count; i > index; --i) *SAMPLE_AT(c, i) = *SAMPLE_AT(c, i - 1);
            ms_sample *s = SAMPLE_AT(c, index);
            memset(s, 0, sizeof(*s));
            s->t = t;
            put_entries(s, acc_mask, acc, baro_mask, baro);
            c->s_count++;
        }
    }
    if (t > c->last_sample_time_s) c->last_sample_time_s = t;
    return ms_cycle_push_ranges(c, n_ranges, ranges);
}

static int advance_shared(ms_cycle_est *c, ms_real until)
{
    while (c->s_count && c->samples[c->s_head].t <= until) {
        const ms_sample *s = &c->samples[c->s_head];
        c->s_head = (c->s_head + 1) % MS_SAMPLE_CAP;
        c->s_count--;
        if (s->t < c->shared.filter_time_s) continue;
        const int rc = ms_ekf_apply_broadcast(&c->shared, s->t, s->acc_mask, s->acc,
                                              0, 0, s->baro_mask, s->baro, 0);
        if (rc != MS_OK) return rc;
    }
    return MS_OK;
}

static int range_less(const ms_cycle_range *x, const ms_cycle_range *y)
{
    if (x->instant != y->instant) return x->instant < y->instant;
    if (x->a != y->a) return x->a < y->a;
    if (x->b != y->b) return x->b < y->b;
    return x->z < y->z;
}

static int fuse_group(ms_cycle_est *c, const ms_cycle_range *g, int n, uint8_t *fused)
{
    /* static: large, and the estimator is used from one task at a time */
    static ms_real inst[MS_CYCLE_RANGE_CAP] MS_SCRATCH;
    static ms_range rs[MS_CYCLE_RANGE_CAP] MS_SCRATCH;
    int nr = 0;
    for (int i = 0; i < n; ++i) {
        inst[i] = g[i].instant;
        int j;
        for (j = 0; j < nr; ++j)
            if (rs[j].a == g[i].a && rs[j].b == g[i].b) break;
        if (j == nr) { rs[nr].a = g[i].a; rs[nr].b = g[i].b; ++nr; }
        rs[j].z = g[i].z;     /* later entry wins, like a dict */
    }
    const ms_real instant = ms_pairwise_sum(inst, n) / n;
    int rc = advance_shared(c, instant);
    if (rc != MS_OK) return rc;
    ms_feed_result res;
    rc = ms_ekf_apply_broadcast(&c->shared, instant, 0, 0, nr, rs, 0, 0, &res);
    if (rc != MS_OK) return rc;
    if (fused)
        for (int p = 0; p < MS_MAX_PAIRS; ++p) fused[p] |= res.range_fused[p];
    return MS_OK;
}

int ms_cycle_close(ms_cycle_est *c, int n_closed, const int32_t *index, const ms_real *end_s,
                   uint8_t fused[MS_MAX_PAIRS])
{
    int order[64];
    if (n_closed > 64) return MS_ERR_ARG;
    for (int i = 0; i < n_closed; ++i) {
        int j = i;
        while (j > 0 && (index[order[j - 1]] > index[i]
                         || (index[order[j - 1]] == index[i] && end_s[order[j - 1]] > end_s[i]))) {
            order[j] = order[j - 1];
            --j;
        }
        order[j] = i;
    }
    static ms_cycle_range batch[MS_CYCLE_RANGE_CAP] MS_SCRATCH;
    for (int oi = 0; oi < n_closed; ++oi) {
        const int32_t idx = index[order[oi]];
        int nb = 0, keep = 0;
        for (int i = 0; i < c->n_ranges; ++i) {
            if (c->ranges[i].cycle == idx) batch[nb++] = c->ranges[i];
            else c->ranges[keep++] = c->ranges[i];
        }
        c->n_ranges = keep;
        for (int i = 1; i < nb; ++i) {
            const ms_cycle_range v = batch[i];
            int j = i;
            while (j > 0 && range_less(&v, &batch[j - 1])) { batch[j] = batch[j - 1]; --j; }
            batch[j] = v;
        }
        int start = 0;
        for (int i = 0; i <= nb; ++i) {
            if (i == nb || (i > start && batch[i].instant - batch[start].instant > c->time_resolution_s)) {
                if (i > start) {
                    const int rc = fuse_group(c, &batch[start], i - start, fused);
                    if (rc != MS_OK) return rc;
                }
                start = i;
            }
        }
        const int rc = advance_shared(c, end_s[order[oi]]);
        if (rc != MS_OK) return rc;
        c->fused_cycles++;
        c->fused_ranges += (uint32_t)nb;
    }
    if (n_closed) {
        c->control = c->shared;
        c->control_time_s = c->shared.filter_time_s;
    }
    return MS_OK;
}

int ms_cycle_sync_control(ms_cycle_est *c)
{
    ms_ekf *ctl = &c->control;
    for (int i = 0; i < c->s_count; ++i) {
        const ms_sample *s = SAMPLE_AT(c, i);
        if (s->t <= c->control_time_s) continue;
        int rc;
        if (ctl->cfg.acceleration_sample_covers_elapsed_interval) {
            for (int k = 0; k < ctl->n; ++k)
                if ((s->acc_mask >> k) & 1u) ms_ekf_set_acceleration(ctl, k, s->acc[k]);
            rc = ms_ekf_predict_mean_to(ctl, s->t);
        } else {
            rc = ms_ekf_predict_mean_to(ctl, s->t);
            for (int k = 0; k < ctl->n; ++k)
                if ((s->acc_mask >> k) & 1u) ms_ekf_set_acceleration(ctl, k, s->acc[k]);
        }
        if (rc != MS_OK) return rc;
        c->control_time_s = s->t;
    }
    return MS_OK;
}

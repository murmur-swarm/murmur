/**
 * @file    ms_guidance.c
 * @brief   Relative-pair guidance, see ms_guidance.h.
 */
#include "ms_guidance.h"

#include <math.h>

#define GUIDANCE_EPS 1e-9

static ms_real clip(ms_real v, ms_real lo, ms_real hi) { return v < lo ? lo : (v > hi ? hi : v); }

ms_real ms_avoidance_weight(const ms_avoidance *p, ms_real distance)
{
    const ms_real span = p->safety_distance - p->min_distance;
    return clip((p->safety_distance - distance) / span, 0.0, 1.0);
}

ms_real ms_avoidance_force(const ms_avoidance *p, ms_real distance)
{
    const ms_real dmin = p->min_distance, ds = p->safety_distance;
    if (distance >= ds) return 0.0;
    if (p->profile_linear) return p->max_acceleration * ms_avoidance_weight(p, distance);
    if (distance <= dmin) return p->max_acceleration;
    const ms_real dd = distance - dmin;
    const ms_real value = p->gain * (ds - distance) * (ds + distance - 2.0 * dmin) / (dd * dd);
    return value < p->max_acceleration ? value : p->max_acceleration;
}

ms_real ms_avoidance_allowed_closing_speed(const ms_avoidance *p, ms_real gap)
{
    const ms_real a = p->braking_deceleration;
    if (a <= 0.0) return INFINITY;
    const ms_real reach = a * p->braking_latency_s;
    return -reach + ms_sqrt(reach * reach + 2.0 * a * (gap > 0.0 ? gap : 0.0));
}

ms_real ms_avoidance_braking_push(const ms_avoidance *p, ms_real distance, ms_real margin, ms_real closing)
{
    if (p->braking_deceleration <= 0.0 || closing <= 0.0) return 0.0;
    const ms_real excess = closing - ms_avoidance_allowed_closing_speed(p, distance - margin - p->min_distance);
    if (excess <= 0.0) return 0.0;
    const ms_real push = 0.5 * p->braking_gain * excess;
    return push < p->braking_max_acceleration ? push : p->braking_max_acceleration;
}

static ms_real emergency_push(const ms_avoidance *p)
{
    return p->has_emergency_acceleration ? p->emergency_acceleration : p->max_acceleration;
}

static ms_real avoidance_margin(const ms_guidance_input *in, const ms_avoidance *p,
                                const ms_pair_estimate *pe, const ms_real *dir)
{
    if (p->uncertainty_sigmas <= 0.0 || !pe->has_cov) return p->uncertainty_sigmas <= 0.0 ? 0.0
                                                              : p->uncertainty_sigmas * 0.0;
    const int d = in->spatial_dimension;
    ms_real var = 0.0;
    for (int i = 0; i < d; ++i) {
        ms_real row = 0.0;
        for (int j = 0; j < d; ++j) row += pe->cov[i * d + j] * dir[j];
        var += dir[i] * row;
    }
    const ms_real sd = (var > 0.0 && isfinite(var)) ? ms_sqrt(var) : 0.0;
    const ms_real margin = p->uncertainty_sigmas * sd;
    return (p->max_uncertainty_margin > 0.0 && margin > p->max_uncertainty_margin) ? p->max_uncertainty_margin : margin;
}

static int valid_gain(ms_real g) { return isfinite(g) && g >= 0.0; }

int ms_guidance_compute(const ms_guidance_input *in, ms_real out[3])
{
    out[0] = out[1] = out[2] = 0.0;
    const int n = in->n, me = in->point_index, sd = in->spatial_dimension;
    if (n < 2 || n > MS_MAX_DRONES || me < 0 || me >= n || (sd != 2 && sd != 3)) return MS_ERR_ARG;
    if (!isfinite(in->speed_coef)) return MS_ERR_ARG;
    if (!isfinite(in->relative_altitude_weight) || in->relative_altitude_weight < 0.0) return MS_ERR_ARG;

    /* active peers */
    int others[MS_MAX_DRONES], n_active = 0;
    const int me_on = in->communication_enabled ? in->communication_enabled[me] != 0 : 1;
    if (me_on)
        for (int j = 0; j < n; ++j)
            if (j != me && (!in->communication_enabled || in->communication_enabled[j])) others[n_active++] = j;
    if (!n_active) {
        if (!isfinite(in->dt) || in->dt <= 0.0 || !in->current_velocity) return MS_ERR_ARG;
        for (int i = 0; i < 3; ++i) out[i] = -in->current_velocity[i] / in->dt;
        return MS_OK;
    }
    if (!valid_gain(in->position_gain) || !valid_gain(in->velocity_gain) || !valid_gain(in->integral_gain))
        return MS_ERR_ARG;
    if (!isfinite(in->dt) || in->dt <= 0.0) return MS_ERR_ARG;
    if (in->desired_relative_altitudes)
        for (int j = 0; j < n; ++j)
            if (!isfinite(in->desired_relative_altitudes[j])) return MS_ERR_ARG;
    const ms_real ki = in->integral_gain;
    ms_real (*istate)[2] = ki > 0.0 ? in->integral_state : 0;
    if (istate) {
        if (!isfinite(in->control_interval_s) || in->control_interval_s <= 0.0) return MS_ERR_ARG;
        if (!isfinite(in->integral_error_band_m) || in->integral_error_band_m <= 0.0) return MS_ERR_ARG;
        if (!isfinite(in->integral_limit) || in->integral_limit < 0.0) return MS_ERR_ARG;
    }
    /* pair validation (as _iter_guidance_pairs) */
    for (int q = 0; q < n_active; ++q) {
        const int j = others[q];
        if (!isfinite(in->desired_distances[j])) return MS_ERR_ARG;
        const ms_real w = in->pair_weights ? in->pair_weights[j] : 1.0;
        if (!isfinite(w) || w <= 0.0 || w > 1.0) return MS_ERR_ARG;
        const ms_pair_estimate *pe = &in->pairs[j];
        ms_real d2 = 0.0;
        for (int i = 0; i < sd; ++i) {
            if (!isfinite(pe->r[i]) || !isfinite(pe->v[i])) return MS_ERR_PAIR_DATA;
            d2 += pe->r[i] * pe->r[i];
        }
        const ms_real dh = ms_sqrt(d2);
        if (in->min_estimated_distance >= 0.0 && dh <= in->min_estimated_distance) return MS_ERR_PAIR_DATA;
    }

    const ms_avoidance *av = in->avoidance;
    ms_real spatial[3] = { 0, 0, 0 }, formation[3] = { 0, 0, 0 };
    ms_real conflicts[MS_MAX_DRONES][3];
    int n_conf = 0;
    for (int q = 0; q < n_active; ++q) {
        const int j = others[q];
        const int a = me < j ? me : j, b = me < j ? j : me;
        const ms_real orient = (a == me) ? 1.0 : -1.0;
        const ms_pair_estimate *pe = &in->pairs[j];
        const ms_real weight = in->pair_weights ? in->pair_weights[j] : 1.0;
        const ms_real alt_target = (sd == 2 || !in->desired_relative_altitudes)
            ? 0.0 : orient * in->desired_relative_altitudes[j];
        ms_real d2 = 0.0;
        for (int i = 0; i < sd; ++i) d2 += pe->r[i] * pe->r[i];
        const ms_real distance = ms_sqrt(d2);
        if (!isfinite(distance) || distance <= GUIDANCE_EPS) return MS_ERR_PAIR_DATA;
        const ms_real range_error = distance - in->desired_distances[j];
        const ms_real height_error = sd == 3 ? pe->r[2] - alt_target : 0.0;
        ms_real dir[3] = { 0, 0, 0 };
        for (int i = 0; i < sd; ++i) dir[i] = pe->r[i] / distance;
        const int stale = in->stale ? in->stale[j] != 0 : 0;
        const ms_real margin = av ? avoidance_margin(in, av, pe, dir) : 0.0;
        const int inside = av && (distance - margin < av->safety_distance);
        ms_real ri = 0.0, hi = 0.0;
        if (istate && !stale) {
            const ms_real bound = in->integral_limit / ki;
            if (!(inside && av->freeze_integral)) {
                const ms_real errs[2] = { range_error, height_error };
                for (int ax = 0; ax < 2; ++ax)
                    if (ms_fabs(errs[ax]) <= in->integral_error_band_m)
                        istate[j][ax] = clip(istate[j][ax] + errs[ax] * in->control_interval_s, -bound, bound);
            }
            ri = istate[j][0];
            hi = istate[j][1];
        }
        (void)b;
        const ms_real ows = orient * weight * in->speed_coef;
        if (stale) {
            const ms_real c = ows * in->velocity_gain;
            for (int i = 0; i < sd; ++i) formation[i] += c * pe->v[i];
        } else {
            const ms_real emax = in->formation_error_saturation_m;
            const ms_real rt = emax <= 0.0 ? range_error : clip(range_error, -emax, emax);
            ms_real term[3];
            const ms_real radial = in->position_gain * rt + ki * ri;
            for (int i = 0; i < sd; ++i) term[i] = radial * (pe->r[i] / distance) + in->velocity_gain * pe->v[i];
            if (sd == 3) {
                const ms_real ht = emax <= 0.0 ? height_error : clip(height_error, -emax, emax);
                term[2] += in->relative_altitude_weight * (in->position_gain * ht + ki * hi);
            }
            for (int i = 0; i < sd; ++i) formation[i] += ows * term[i];
        }
        if (av && av->braking_deceleration > 0.0) {
            ms_real vr = 0.0;
            for (int i = 0; i < sd; ++i) vr += pe->v[i] * dir[i];
            const ms_real push = ms_avoidance_braking_push(av, distance, margin, -vr);
            if (push > 0.0) {
                for (int i = 0; i < sd; ++i) spatial[i] -= orient * push * dir[i];
                for (int i = 0; i < 3; ++i) conflicts[n_conf][i] = orient * dir[i];
                ++n_conf;
            }
        }
        if (inside) {
            ms_real share = 1.0;
            if (av->share_among_neighbours && in->close_counts) {
                ms_real m = 1.0;
                if ((ms_real)in->close_counts[a] > m) m = (ms_real)in->close_counts[a];
                if ((ms_real)in->close_counts[b] > m) m = (ms_real)in->close_counts[b];
                share = 1.0 / m;
            }
            ms_real force = share * ms_avoidance_force(av, distance - margin);
            if (in->raw_ranges) {
                const ms_real raw = in->raw_ranges[j];
                if (isfinite(raw) && raw < av->emergency_distance) {
                    const ms_real ep = emergency_push(av);
                    if (ep > force) force = ep;
                }
            }
            for (int i = 0; i < sd; ++i) spatial[i] -= orient * force * dir[i];
            ms_real closing = 0.0;
            for (int i = 0; i < sd; ++i) closing += pe->v[i] * dir[i];
            if (av->damping > 0.0) {
                const ms_real c = orient * share * av->damping * ms_avoidance_weight(av, distance - margin) * closing;
                for (int i = 0; i < sd; ++i) spatial[i] += c * dir[i];
            }
            if (av->tangential > 0.0 && closing < 0.0) {
                ms_real nrm[3] = { 0, 0, 0 };
                nrm[0] = -dir[1];
                nrm[1] = dir[0];
                ms_real len = 0.0;
                for (int i = 0; i < sd; ++i) len += nrm[i] * nrm[i];
                len = ms_sqrt(len);
                if (len > 1e-6) {
                    ms_real scale = -closing / av->tangential_speed;
                    if (scale > 1.0) scale = 1.0;
                    const ms_real c = orient * share * av->tangential * ms_avoidance_weight(av, distance - margin) * scale;
                    for (int i = 0; i < sd; ++i) spatial[i] += c * nrm[i] / len;
                }
            }
        } else if (av && in->raw_ranges) {
            const ms_real raw = in->raw_ranges[j];
            if (isfinite(raw) && raw < av->emergency_distance) {
                const ms_real ep = emergency_push(av);
                for (int i = 0; i < sd; ++i) spatial[i] -= orient * ep * dir[i];
            }
        }
    }
    const ms_real limit = in->formation_max_acceleration;
    if (limit > 0.0) {
        ms_real nn = 0.0;
        for (int i = 0; i < sd; ++i) nn += formation[i] * formation[i];
        nn = ms_sqrt(nn);
        if (nn > limit)
            for (int i = 0; i < sd; ++i) formation[i] = formation[i] * (limit / nn);
    }
    if (n_conf && av && av->braking_priority)
        for (int rep = 0; rep < 2; ++rep)
            for (int c = 0; c < n_conf; ++c) {
                ms_real inward = 0.0;
                for (int i = 0; i < sd; ++i) inward += formation[i] * conflicts[c][i];
                if (inward > 0.0)
                    for (int i = 0; i < sd; ++i) formation[i] = formation[i] - inward * conflicts[c][i];
            }
    for (int i = 0; i < sd; ++i) out[i] = spatial[i] + formation[i];
    return MS_OK;
}

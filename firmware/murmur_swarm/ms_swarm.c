/**
 * @file    ms_swarm.c
 * @brief   See ms_swarm.h.
 */
#include "ms_swarm.h"

void ms_swarm_pair_estimates(const ms_ekf *ekf, int me, const ms_dither *dither, ms_real t,
                             ms_pair_estimate out[MS_MAX_DRONES])
{
    for (int j = 0; j < ekf->n; ++j) {
        ms_pair_estimate *pe = &out[j];
        for (int i = 0; i < 3; ++i) pe->r[i] = pe->v[i] = 0.0;
        for (int i = 0; i < 9; ++i) pe->cov[i] = 0.0;
        pe->has_cov = 0;
        if (j == me) continue;
        const int a = me < j ? me : j, b = me < j ? j : me;
        ms_ekf_pair_state(ekf, a, b, pe->r, pe->v);
        if (dither) {
            ms_real dr[3], dv[3];
            ms_dither_relative(dither, a, b, t, dr, dv);
            for (int i = 0; i < ekf->d; ++i) {
                pe->r[i] = pe->r[i] - dr[i];
                pe->v[i] = pe->v[i] - dv[i];
            }
        }
        ms_ekf_pair_position_covariance(ekf, a, b, pe->cov);
        pe->has_cov = 1;
    }
}

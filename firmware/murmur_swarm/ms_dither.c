/**
 * @file    ms_dither.c
 * @brief   Formation dither, see ms_dither.h.
 */
#include "ms_dither.h"

#include <math.h>

#define MS_PI 3.14159265358979323846

void ms_dither_spread(ms_dither *dz, int n, ms_real amplitude_m, ms_real base_hz, ms_real step_hz,
                      int has_stop, ms_real stop_time_s)
{
    const int nn = n > 1 ? n : 1;
    dz->amplitude_m = amplitude_m;
    for (int k = 0; k < MS_MAX_DRONES; ++k) {
        dz->frequency_hz[k] = base_hz + step_hz * (ms_real)k;
        dz->phase_rad[k] = 2.0 * MS_PI * (ms_real)k / nn;
    }
    dz->has_stop = has_stop;
    dz->stop_time_s = stop_time_s;
}

void ms_dither_derivatives(const ms_dither *dz, int k, ms_real t,
                           ms_real pos[3], ms_real vel[3], ms_real acc[3], ms_real jerk[3])
{
    for (int i = 0; i < 3; ++i) pos[i] = vel[i] = acc[i] = jerk[i] = 0.0;
    if (dz->has_stop && t >= dz->stop_time_s) return;
    const ms_real a = dz->amplitude_m;
    const ms_real w = 2.0 * MS_PI * dz->frequency_hz[k];
    const ms_real phi = dz->phase_rad[k];
    const ms_real c = ms_cos(w * t + phi), s = ms_sin(w * t + phi);
    pos[0] = a * (c - ms_cos(phi));
    pos[1] = a * (s - ms_sin(phi));
    vel[0] = a * w * -s;
    vel[1] = a * w * c;
    acc[0] = -a * w * w * c;
    acc[1] = -a * w * w * s;
    const ms_real w3 = ms_pow(w, 3.0);
    jerk[0] = a * w3 * s;
    jerk[1] = a * w3 * -c;
}

void ms_dither_feedforward(const ms_dither *dz, int k, ms_real t, ms_real lag_tau_s, ms_real out[3])
{
    ms_real p[3], v[3], a[3], j[3];
    ms_dither_derivatives(dz, k, t, p, v, a, j);
    for (int i = 0; i < 3; ++i) out[i] = a[i] + lag_tau_s * j[i];
}

void ms_dither_relative(const ms_dither *dz, int a, int b, ms_real t, ms_real r[3], ms_real v[3])
{
    ms_real pa[3], va[3], pb[3], vb[3], x[3], y[3];
    ms_dither_derivatives(dz, a, t, pa, va, x, y);
    ms_dither_derivatives(dz, b, t, pb, vb, x, y);
    for (int i = 0; i < 3; ++i) { r[i] = pb[i] - pa[i]; v[i] = vb[i] - va[i]; }
}

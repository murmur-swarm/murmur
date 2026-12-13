/**
 * @file    ms_dither.h
 * @brief   Known per-drone formation dither (C port of simulator/control/dither.py).
 *
 * d_k(t) = A [cos(w_k t + phi_k) - cos phi_k, sin(w_k t + phi_k) - sin phi_k, 0],
 * w_k = 2 pi (f0 + k df), phi_k = 2 pi k / N. Feedforward a = d'' + tau d'''.
 */
#ifndef MS_DITHER_H
#define MS_DITHER_H

#include "ms_config.h"

typedef struct
{
    ms_real amplitude_m;
    ms_real frequency_hz[MS_MAX_DRONES];
    ms_real phase_rad[MS_MAX_DRONES];
    int     has_stop;
    ms_real stop_time_s;
} ms_dither;

void ms_dither_spread(ms_dither *dz, int n, ms_real amplitude_m, ms_real base_hz, ms_real step_hz,
                      int has_stop, ms_real stop_time_s);
void ms_dither_derivatives(const ms_dither *dz, int k, ms_real t,
                           ms_real pos[3], ms_real vel[3], ms_real acc[3], ms_real jerk[3]);
void ms_dither_feedforward(const ms_dither *dz, int k, ms_real t, ms_real lag_tau_s, ms_real out[3]);
/** (d_b - d_a, d_b' - d_a'), all 3 axes (z is 0). */
void ms_dither_relative(const ms_dither *dz, int a, int b, ms_real t, ms_real r[3], ms_real v[3]);

#endif

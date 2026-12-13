/**
 * @file    ms_config.h
 * @brief   Build-time configuration of the Murmur swarm library (murmur_swarm).
 *
 * ms_real is double by default (SITL, golden replay against the Python
 * reference). Define MS_REAL_FLOAT for single precision (STM32F405 build, to
 * be evaluated). MS_MAX_DRONES bounds every static array; the state size of
 * the swarm EKF is at most 3 * (N-1) * 3 + 2 * (N-1).
 */
#ifndef MS_CONFIG_H
#define MS_CONFIG_H

#include <stdint.h>

#include <math.h>

#ifdef MS_REAL_FLOAT
typedef float ms_real;
/* single-precision math: the double versions are software-emulated on the
 * Cortex-M4F even for float arguments */
#define ms_sqrt sqrtf
#define ms_exp  expf
#define ms_fabs fabsf
#define ms_sin  sinf
#define ms_cos  cosf
#define ms_pow  powf
#else
typedef double ms_real;
#define ms_sqrt sqrt
#define ms_exp  exp
#define ms_fabs fabs
#define ms_sin  sin
#define ms_cos  cos
#define ms_pow  pow
#endif

#ifndef MS_MAX_DRONES
#define MS_MAX_DRONES 6
#endif

/* Largest spatial dimension the static arrays are sized for (3, or 2 for a
 * 2-D-only build: STM32F405 RAM). */
#ifndef MS_MAX_DIM
#define MS_MAX_DIM 3
#endif

#define MS_MAX_OTHERS   (MS_MAX_DRONES - 1)
#define MS_MAX_PAIRS    ((MS_MAX_DRONES * (MS_MAX_DRONES - 1)) / 2)
#define MS_MAX_STATE    (3 * MS_MAX_OTHERS * MS_MAX_DIM + 2 * MS_MAX_OTHERS)

/* Placement of the large scratch buffers (no persistent state, CPU access
 * only). The Crazyflie build sets MS_SCRATCH_CCM=1 to put them in the
 * STM32F405's 64 kB core-coupled RAM, which frees main RAM for N = 8. */
#if defined(MS_SCRATCH_CCM) && MS_SCRATCH_CCM
#define MS_SCRATCH __attribute__((section(".ccmbss")))
#else
#define MS_SCRATCH
#endif

/* Status codes shared by all modules. */
#define MS_OK                 0
#define MS_ERR_ARG           -1   /* invalid argument / configuration          */
#define MS_ERR_TIME          -2   /* time went backwards                        */
#define MS_ERR_FULL          -3   /* static buffer full                         */
#define MS_ERR_PAIR_DATA     -4   /* unusable pair estimate (guidance)          */
#define MS_ERR_NUMERIC       -5   /* non-positive definite / non-finite         */

/* Canonical pair index of (a, b), a < b < n: row-major upper triangle. */
static inline int ms_pair_index(int a, int b, int n)
{
    return a * n - (a * (a + 1)) / 2 + (b - a - 1);
}

#endif

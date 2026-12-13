/**
 * @file    ms_cycle.h
 * @brief   Cycle-synchronous swarm EKF copy (C port of
 *          simulator/estimation/cycle_swarm_estimator.py, review item R4).
 *
 * shared: lags one protocol cycle; IMU/baro samples are buffered and applied
 * only when a cycle closes; the cycle's ranges are fused at their response
 * instants (grouped within time_resolution_s at the mean instant), each after
 * the samples that precede it. control: copy of shared after each close,
 * advanced state-only with the newer samples (guidance reads it).
 */
#ifndef MS_CYCLE_H
#define MS_CYCLE_H

#include "ms_ekf.h"

#ifndef MS_SAMPLE_CAP
#define MS_SAMPLE_CAP 128
#endif
#ifndef MS_CYCLE_RANGE_CAP
#define MS_CYCLE_RANGE_CAP (MS_MAX_PAIRS * 8)
#endif

typedef struct
{
    ms_real  t;
    uint32_t acc_mask;
    ms_real  acc[MS_MAX_DRONES][3];
    uint32_t baro_mask;
    ms_real  baro[MS_MAX_DRONES];
} ms_sample;

typedef struct
{
    int32_t cycle;
    ms_real instant;      /* response instant of the range */
    uint8_t a, b;         /* a < b */
    ms_real z;
} ms_cycle_range;

typedef struct
{
    ms_ekf shared;
    ms_ekf control;
    ms_sample samples[MS_SAMPLE_CAP];   /* ring buffer: not yet in shared */
    int s_head, s_count;
    ms_cycle_range ranges[MS_CYCLE_RANGE_CAP];
    int n_ranges;
    ms_real control_time_s;
    ms_real last_sample_time_s;         /* newest sample time pushed (-inf at start) */
    ms_real time_resolution_s;          /* default 0.004 */
    uint32_t fused_cycles, fused_ranges;
} ms_cycle_est;

/** Start from a filter (copied into shared and control; may be &c->shared). */
void ms_cycle_init(ms_cycle_est *c, const ms_ekf *initial);

/** Buffer one step's samples and the ranges of open cycles that reached this copy.
 *
 * Samples normally arrive in time order and are appended. With per-cycle state
 * reports (R2) they arrive out of order: the buffer is kept sorted and a sample
 * with the same time as a buffered one is merged into it (its entries replace
 * the buffered ones), so that the barometers of one cycle form one batch of
 * differences. Mirrors CycleSwarmEstimator.push. */
int ms_cycle_push(ms_cycle_est *c, ms_real t,
                  uint32_t acc_mask, const ms_real (*acc)[3],
                  uint32_t baro_mask, const ms_real *baro,
                  int n_ranges, const ms_cycle_range *ranges);

/** Buffer ranges only, no sample (Python push(time_s=None, ...)). */
int ms_cycle_push_ranges(ms_cycle_est *c, int n_ranges, const ms_cycle_range *ranges);

/** Fuse closed cycles (index, end time); fused pair flags are OR-ed into @p fused. */
int ms_cycle_close(ms_cycle_est *c, int n_closed, const int32_t *index, const ms_real *end_s,
                   uint8_t fused[MS_MAX_PAIRS]);

/** Advance control (state only) with every buffered sample newer than it. */
int ms_cycle_sync_control(ms_cycle_est *c);

/** numpy's pairwise sum (np.mean of a short list is bit-identical with this / n). */
ms_real ms_pairwise_sum(const ms_real *a, int n);

#endif

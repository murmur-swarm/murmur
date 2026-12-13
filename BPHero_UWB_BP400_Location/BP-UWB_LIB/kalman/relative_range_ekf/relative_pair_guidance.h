/**
 * @file    relative_pair_guidance.h
 * @brief   Stateless relative-pair guidance for embedded targets.
 * @details Consumes ready relative-range EKF estimate snapshots and produces
 *          one three-dimensional desired-acceleration command.  This module
 *          does not own EKFs, communication state, or dynamic memory.
 */
#ifndef _RELATIVE_PAIR_GUIDANCE_H
#define _RELATIVE_PAIR_GUIDANCE_H

#include <stdint.h>

#include "relative_range_ekf.h"

/** @brief Motion-vector dimension of the acceleration command. */
#define RELATIVE_PAIR_GUIDANCE_MOTION_DIM  3u

/**
 * @brief Result codes returned by the stateless guidance core.
 */
typedef enum
{
    RELATIVE_PAIR_GUIDANCE_STATUS_OK = 0,
    RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT = 1,
    RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA = 2,
    RELATIVE_PAIR_GUIDANCE_STATUS_UNUSABLE_DIRECTION = 3,
    RELATIVE_PAIR_GUIDANCE_STATUS_NOT_READY = 4
} RelativePairGuidanceStatus_t;

/**
 * @brief One peer input consumed by the guidance core.
 * @details The EKF estimate retains its canonical `(i, j)` orientation.
 *          Set @ref direction_sign to `+1` when that orientation points from
 *          the local node to the peer and to `-1` when it points toward the
 *          local node.  Inactive entries are ignored completely.
 */
typedef struct
{
    uint8_t active;
    int8_t direction_sign;
    float desired_distance;
    float desired_relative_altitude;
    float weight;
    RelativeRangeEKFEstimate_t estimate;
} RelativePairGuidancePairInput_t;

/**
 * @brief Compute one desired-acceleration command from active peer estimates.
 * @param pairs  Caller-owned peer array.  May be NULL when @p pair_count is 0.
 * @param pair_count  Number of entries in @p pairs.
 * @param control_dt  Positive controller period in seconds.
 * @param speed_coef  Finite coefficient applied to summed absolute errors.
 * @param relative_altitude_weight  Finite non-negative weight for the
 *        relative-altitude error.  It is ignored by 2D estimates.
 * @param current_velocity  Current local-node velocity `[x, y, z]`.
 * @param desired_acceleration  Destination acceleration `[x, y, z]`.
 * @return Guidance status code.
 * @details With no active peers, returns the acceleration that requests zero
 *          velocity.  On failure, the destination is deterministically zeroed.
 */
extern RelativePairGuidanceStatus_t RelativePairGuidance_Compute(
    const RelativePairGuidancePairInput_t *pairs,
    uint16_t pair_count,
    float control_dt,
    float speed_coef,
    float relative_altitude_weight,
    const float current_velocity[RELATIVE_PAIR_GUIDANCE_MOTION_DIM],
    float desired_acceleration[RELATIVE_PAIR_GUIDANCE_MOTION_DIM]);

#endif

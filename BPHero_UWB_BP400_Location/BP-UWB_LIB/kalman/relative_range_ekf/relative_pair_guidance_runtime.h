/**
 * @file    relative_pair_guidance_runtime.h
 * @brief   Caller-owned peer readiness around stateless pair guidance.
 * @details Tracks only controller consumption state.  EKF ownership,
 *          prediction, update, and communication remain application concerns.
 */
#ifndef _RELATIVE_PAIR_GUIDANCE_RUNTIME_H
#define _RELATIVE_PAIR_GUIDANCE_RUNTIME_H

#include <stdint.h>

#include "relative_pair_guidance.h"

/** @brief Published estimate follows a fresh acceleration prediction. */
#define RELATIVE_PAIR_GUIDANCE_MEASUREMENT_ACCELERATION  ((uint8_t)0x01u)
/** @brief Published estimate follows a fresh range update. */
#define RELATIVE_PAIR_GUIDANCE_MEASUREMENT_RANGE         ((uint8_t)0x02u)
#define RELATIVE_PAIR_GUIDANCE_MEASUREMENT_BAROMETER     ((uint8_t)0x04u)
#define RELATIVE_PAIR_GUIDANCE_MEASUREMENT_ALL           ((uint8_t)0x07u)

/**
 * @brief Lightweight per-local-node guidance runtime.
 * @details Every array is allocated by the caller and has @ref peer_count
 *          entries, normally one entry per possible peer (`node_count - 1`).
 */
typedef struct
{
    uint16_t peer_count;
    uint8_t spatial_dimension;
    RelativePairGuidancePairInput_t *peers;
    uint8_t *acceleration_ready;
    uint8_t *range_ready;
    uint8_t *barometer_ready;
} RelativePairGuidanceRuntime_t;

/**
 * @brief Initialise a runtime and clear all caller-owned peer storage.
 */
extern RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_Init(
    RelativePairGuidanceRuntime_t *runtime,
    RelativePairGuidancePairInput_t *peers,
    uint8_t *acceleration_ready,
    uint8_t *range_ready,
    uint8_t *barometer_ready,
    uint8_t spatial_dimension,
    uint16_t peer_count);

/**
 * @brief Configure one peer's canonical orientation and current target range.
 */
extern RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_ConfigurePeer(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    int8_t direction_sign,
    float desired_distance,
    float desired_relative_altitude);

/**
 * @brief Update one peer's target range without changing its orientation.
 * @details Readiness and the latest estimate are preserved.
 */
extern RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_SetDesiredDistance(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    float desired_distance);

/**
 * @brief Update one peer's canonical target relative altitude.
 * @details Readiness, orientation, activity, target range, and estimate are
 *          preserved.
 */
extern RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_SetDesiredRelativeAltitude(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    float desired_relative_altitude);

/**
 * @brief Set one peer's contribution weight in the range (0, 1].
 * @details Readiness, activity, target range, and estimate are preserved.
 */
extern RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_SetPeerWeight(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    float weight);

/**
 * @brief Enable or disable one peer.
 * @details A state transition clears all readiness flags for that peer.
 */
extern RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_SetPeerActive(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    uint8_t active);

/**
 * @brief Publish the latest estimate and mark its measurement kinds fresh.
 * @param measurement_flags  Bitwise combination of the measurement constants.
 */
extern RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_PublishEstimate(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    const RelativeRangeEKFEstimate_t *estimate,
    uint8_t measurement_flags);

/**
 * @brief Clear selected readiness kinds for one peer.
 * @param measurement_flags  Nonzero bitwise combination of the measurement
 *                           constants.
 * @details Peer configuration, active state, and the latest estimate are
 *          preserved.
 */
extern RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_ClearPeerReadiness(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    uint8_t measurement_flags);

/**
 * @brief Clear all readiness kinds for every peer.
 * @details Peer configuration, active states, and estimates are preserved.
 */
extern RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_ClearAllReadiness(
    RelativePairGuidanceRuntime_t *runtime);

/**
 * @brief Return 1 when every active peer has all mode-required measurements.
 */
extern uint8_t RelativePairGuidanceRuntime_IsReady(
    const RelativePairGuidanceRuntime_t *runtime);

/**
 * @brief Compute guidance and consume active-peer readiness on success.
 */
extern RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_Compute(
    RelativePairGuidanceRuntime_t *runtime,
    float control_dt,
    float speed_coef,
    float relative_altitude_weight,
    const float current_velocity[RELATIVE_PAIR_GUIDANCE_MOTION_DIM],
    float desired_acceleration[RELATIVE_PAIR_GUIDANCE_MOTION_DIM]);

#endif

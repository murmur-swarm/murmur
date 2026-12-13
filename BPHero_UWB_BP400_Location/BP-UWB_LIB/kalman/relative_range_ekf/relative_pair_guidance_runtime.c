/**
 * @file    relative_pair_guidance_runtime.c
 * @brief   Caller-owned readiness orchestration for relative-pair guidance.
 */
#include "relative_pair_guidance_runtime.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static uint8_t rpgr_runtime_is_valid(
    const RelativePairGuidanceRuntime_t *runtime);
static uint8_t rpgr_peer_index_is_valid(
    const RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index);

RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_Init(
    RelativePairGuidanceRuntime_t *runtime,
    RelativePairGuidancePairInput_t *peers,
    uint8_t *acceleration_ready,
    uint8_t *range_ready,
    uint8_t *barometer_ready,
    uint8_t spatial_dimension,
    uint16_t peer_count)
{
    if (runtime == NULL)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (spatial_dimension != RELATIVE_RANGE_EKF_DIMENSION_2D
        && spatial_dimension != RELATIVE_RANGE_EKF_DIMENSION_3D)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (peer_count != 0u
        && (peers == NULL || acceleration_ready == NULL || range_ready == NULL
            || barometer_ready == NULL))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;

    runtime->peer_count = peer_count;
    runtime->spatial_dimension = spatial_dimension;
    runtime->peers = peers;
    runtime->acceleration_ready = acceleration_ready;
    runtime->range_ready = range_ready;
    runtime->barometer_ready = barometer_ready;

    if (peer_count != 0u)
    {
        memset(peers, 0,
               sizeof(RelativePairGuidancePairInput_t) * peer_count);
        memset(acceleration_ready, 0, sizeof(uint8_t) * peer_count);
        memset(range_ready, 0, sizeof(uint8_t) * peer_count);
        memset(barometer_ready, 0, sizeof(uint8_t) * peer_count);
    }

    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_ConfigurePeer(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    int8_t direction_sign,
    float desired_distance,
    float desired_relative_altitude)
{
    if (!rpgr_peer_index_is_valid(runtime, peer_index))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if ((direction_sign != 1 && direction_sign != -1)
        || !isfinite(desired_distance)
        || !isfinite(desired_relative_altitude))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;

    runtime->peers[peer_index].direction_sign = direction_sign;
    runtime->peers[peer_index].desired_distance = desired_distance;
    runtime->peers[peer_index].desired_relative_altitude =
        desired_relative_altitude;
    runtime->peers[peer_index].weight = 1.0f;
    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_SetDesiredRelativeAltitude(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    float desired_relative_altitude)
{
    if (!rpgr_peer_index_is_valid(runtime, peer_index))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (!isfinite(desired_relative_altitude))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;

    runtime->peers[peer_index].desired_relative_altitude =
        desired_relative_altitude;
    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_SetDesiredDistance(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    float desired_distance)
{
    if (!rpgr_peer_index_is_valid(runtime, peer_index))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (!isfinite(desired_distance))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;

    runtime->peers[peer_index].desired_distance = desired_distance;
    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_SetPeerWeight(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    float weight)
{
    if (!rpgr_peer_index_is_valid(runtime, peer_index))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (!isfinite(weight) || weight <= 0.0f || weight > 1.0f)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;

    runtime->peers[peer_index].weight = weight;
    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_SetPeerActive(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    uint8_t active)
{
    uint8_t normalized_active;

    if (!rpgr_peer_index_is_valid(runtime, peer_index))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;

    normalized_active = active ? 1u : 0u;
    if (runtime->peers[peer_index].active != normalized_active)
    {
        runtime->peers[peer_index].active = normalized_active;
        runtime->acceleration_ready[peer_index] = 0u;
        runtime->range_ready[peer_index] = 0u;
        runtime->barometer_ready[peer_index] = 0u;
    }

    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_PublishEstimate(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    const RelativeRangeEKFEstimate_t *estimate,
    uint8_t measurement_flags)
{
    if (!rpgr_peer_index_is_valid(runtime, peer_index) || estimate == NULL)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (measurement_flags == 0u
        || (measurement_flags & (uint8_t)~RELATIVE_PAIR_GUIDANCE_MEASUREMENT_ALL) != 0u)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (estimate->spatial_dimension != runtime->spatial_dimension)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;
    if (runtime->spatial_dimension == RELATIVE_RANGE_EKF_DIMENSION_2D
        && (measurement_flags & RELATIVE_PAIR_GUIDANCE_MEASUREMENT_BAROMETER) != 0u)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;

    runtime->peers[peer_index].estimate = *estimate;
    if ((measurement_flags
         & RELATIVE_PAIR_GUIDANCE_MEASUREMENT_ACCELERATION) != 0u)
        runtime->acceleration_ready[peer_index] = 1u;
    if ((measurement_flags & RELATIVE_PAIR_GUIDANCE_MEASUREMENT_RANGE) != 0u)
        runtime->range_ready[peer_index] = 1u;
    if ((measurement_flags & RELATIVE_PAIR_GUIDANCE_MEASUREMENT_BAROMETER) != 0u)
        runtime->barometer_ready[peer_index] = 1u;

    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_ClearPeerReadiness(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    uint8_t measurement_flags)
{
    if (!rpgr_peer_index_is_valid(runtime, peer_index))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (measurement_flags == 0u
        || (measurement_flags & (uint8_t)~RELATIVE_PAIR_GUIDANCE_MEASUREMENT_ALL) != 0u)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;

    if ((measurement_flags
         & RELATIVE_PAIR_GUIDANCE_MEASUREMENT_ACCELERATION) != 0u)
        runtime->acceleration_ready[peer_index] = 0u;
    if ((measurement_flags & RELATIVE_PAIR_GUIDANCE_MEASUREMENT_RANGE) != 0u)
        runtime->range_ready[peer_index] = 0u;
    if ((measurement_flags & RELATIVE_PAIR_GUIDANCE_MEASUREMENT_BAROMETER) != 0u)
        runtime->barometer_ready[peer_index] = 0u;

    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

RelativePairGuidanceStatus_t
RelativePairGuidanceRuntime_ClearAllReadiness(
    RelativePairGuidanceRuntime_t *runtime)
{
    if (!rpgr_runtime_is_valid(runtime))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;

    if (runtime->peer_count != 0u)
    {
        memset(runtime->acceleration_ready, 0,
               sizeof(uint8_t) * runtime->peer_count);
        memset(runtime->range_ready, 0,
               sizeof(uint8_t) * runtime->peer_count);
        memset(runtime->barometer_ready, 0,
               sizeof(uint8_t) * runtime->peer_count);
    }

    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

uint8_t RelativePairGuidanceRuntime_IsReady(
    const RelativePairGuidanceRuntime_t *runtime)
{
    uint16_t peer_index;

    if (!rpgr_runtime_is_valid(runtime))
        return 0u;

    for (peer_index = 0u; peer_index < runtime->peer_count; peer_index++)
    {
        if (runtime->peers[peer_index].active
            && (!runtime->acceleration_ready[peer_index]
                || !runtime->range_ready[peer_index]
                || (runtime->spatial_dimension == RELATIVE_RANGE_EKF_DIMENSION_3D
                    && !runtime->barometer_ready[peer_index])))
            return 0u;
    }

    return 1u;
}

RelativePairGuidanceStatus_t RelativePairGuidanceRuntime_Compute(
    RelativePairGuidanceRuntime_t *runtime,
    float control_dt,
    float speed_coef,
    float relative_altitude_weight,
    const float current_velocity[RELATIVE_PAIR_GUIDANCE_MOTION_DIM],
    float desired_acceleration[RELATIVE_PAIR_GUIDANCE_MOTION_DIM])
{
    RelativePairGuidanceStatus_t status;
    uint16_t peer_index;

    if (!rpgr_runtime_is_valid(runtime)
        || current_velocity == NULL
        || desired_acceleration == NULL)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    if (!RelativePairGuidanceRuntime_IsReady(runtime))
        return RELATIVE_PAIR_GUIDANCE_STATUS_NOT_READY;

    status = RelativePairGuidance_Compute(
        runtime->peers,
        runtime->peer_count,
        control_dt,
        speed_coef,
        relative_altitude_weight,
        current_velocity,
        desired_acceleration);
    if (status != RELATIVE_PAIR_GUIDANCE_STATUS_OK)
        return status;

    for (peer_index = 0u; peer_index < runtime->peer_count; peer_index++)
    {
        if (runtime->peers[peer_index].active)
        {
            runtime->acceleration_ready[peer_index] = 0u;
            runtime->range_ready[peer_index] = 0u;
            runtime->barometer_ready[peer_index] = 0u;
        }
    }

    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

static uint8_t rpgr_runtime_is_valid(
    const RelativePairGuidanceRuntime_t *runtime)
{
    if (runtime == NULL)
        return 0u;
    if (runtime->peer_count == 0u)
        return 1u;
    return (uint8_t)(runtime->peers != NULL
                  && runtime->acceleration_ready != NULL
                  && runtime->range_ready != NULL
                  && runtime->barometer_ready != NULL
                  && (runtime->spatial_dimension == RELATIVE_RANGE_EKF_DIMENSION_2D
                      || runtime->spatial_dimension == RELATIVE_RANGE_EKF_DIMENSION_3D));
}

static uint8_t rpgr_peer_index_is_valid(
    const RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index)
{
    return (uint8_t)(rpgr_runtime_is_valid(runtime)
                  && peer_index < runtime->peer_count);
}

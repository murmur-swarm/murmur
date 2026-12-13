/**
 * @file    relative_pair_guidance.c
 * @brief   Legacy per-pair guidance ABI, implemented by the Murmur swarm
 *          guidance law (firmware/murmur_swarm/ms_guidance.c).
 * @details Since Phase D (Oct 2026) this ABI no longer runs the old
 *          velocity-tracking law: it validates the legacy inputs as before and
 *          evaluates the relative-state formation law of the Python simulator
 *          with unit position/velocity gains, no integral action and no
 *          collision avoidance (the ABI carries none of those parameters).
 *          The local drone's own velocity is used only without active peers.
 */
#include "relative_pair_guidance.h"

#include <math.h>
#include <stddef.h>

#include "ms_guidance.h"


static void rpg_zero(float vector[RELATIVE_PAIR_GUIDANCE_MOTION_DIM])
{
    uint8_t axis;
    for (axis = 0u; axis < RELATIVE_PAIR_GUIDANCE_MOTION_DIM; axis++)
        vector[axis] = 0.0f;
}

static uint8_t rpg_motion_finite(const float vector[RELATIVE_PAIR_GUIDANCE_MOTION_DIM])
{
    uint8_t axis;
    for (axis = 0u; axis < RELATIVE_PAIR_GUIDANCE_MOTION_DIM; axis++)
        if (!isfinite(vector[axis]))
            return 0u;
    return 1u;
}

static uint8_t rpg_estimate_valid(const RelativeRangeEKFEstimate_t *estimate)
{
    uint8_t axis;
    if (estimate == NULL
        || (estimate->spatial_dimension != RELATIVE_RANGE_EKF_DIMENSION_2D
            && estimate->spatial_dimension != RELATIVE_RANGE_EKF_DIMENSION_3D)
        || !isfinite(estimate->estimated_distance))
        return 0u;
    for (axis = 0u; axis < estimate->spatial_dimension; axis++)
        if (!isfinite(estimate->relative_position[axis])
            || !isfinite(estimate->relative_velocity[axis]))
            return 0u;
    return 1u;
}

RelativePairGuidanceStatus_t RelativePairGuidance_Compute(
    const RelativePairGuidancePairInput_t *pairs,
    uint16_t pair_count,
    float control_dt,
    float speed_coef,
    float relative_altitude_weight,
    const float current_velocity[RELATIVE_PAIR_GUIDANCE_MOTION_DIM],
    float desired_acceleration[RELATIVE_PAIR_GUIDANCE_MOTION_DIM])
{
    ms_pair_estimate estimates[MS_MAX_DRONES];
    ms_real desired[MS_MAX_DRONES], altitude[MS_MAX_DRONES], weights[MS_MAX_DRONES];
    ms_real velocity[3], out[3];
    const RelativePairGuidancePairInput_t *active[MS_MAX_DRONES];
    ms_guidance_input in;
    uint16_t pair_index;
    uint16_t active_count = 0u;
    uint16_t behind = 0u;
    uint8_t spatial_dimension = 0u;
    uint8_t axis;
    int me, next_low, next_high, k;

    if (desired_acceleration == NULL)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    rpg_zero(desired_acceleration);
    if (current_velocity == NULL || (pairs == NULL && pair_count != 0u)
        || !isfinite(control_dt) || control_dt <= 0.0f
        || !isfinite(speed_coef)
        || !isfinite(relative_altitude_weight)
        || relative_altitude_weight < 0.0f
        || !rpg_motion_finite(current_velocity))
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;

    for (pair_index = 0u; pair_index < pair_count; pair_index++)
    {
        const RelativePairGuidancePairInput_t *pair = &pairs[pair_index];
        const RelativeRangeEKFEstimate_t *estimate = &pair->estimate;
        if (!pair->active)
            continue;
        if (pair->direction_sign != 1 && pair->direction_sign != -1)
            return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;
        if (!isfinite(pair->desired_distance)
            || !isfinite(pair->desired_relative_altitude)
            || !isfinite(pair->weight)
            || pair->weight <= 0.0f
            || pair->weight > 1.0f
            || !rpg_estimate_valid(estimate)
            || estimate->estimated_distance <= 0.0f)
            return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;
        if (spatial_dimension == 0u)
            spatial_dimension = estimate->spatial_dimension;
        else if (spatial_dimension != estimate->spatial_dimension)
            return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;
        if (active_count + 1u >= MS_MAX_DRONES)
            return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
        active[active_count++] = pair;
        if (pair->direction_sign < 0)
            behind++;
    }

    for (axis = 0u; axis < 3u; axis++)
        velocity[axis] = current_velocity[axis];
    if (active_count == 0u)
    {
        for (axis = 0u; axis < RELATIVE_PAIR_GUIDANCE_MOTION_DIM; axis++)
            desired_acceleration[axis] = -current_velocity[axis] / control_dt;
        return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
    }

    /* Virtual swarm: peers with sign -1 (local drone is the canonical b)
       get indices below the local index, the others above it. */
    me = (int)behind;
    next_low = 0;
    next_high = me + 1;
    for (k = 0; k <= (int)active_count; k++)
    {
        desired[k] = 0.0;
        altitude[k] = 0.0;
        weights[k] = 1.0;
    }
    for (pair_index = 0u; pair_index < active_count; pair_index++)
    {
        const RelativePairGuidancePairInput_t *pair = active[pair_index];
        const int j = pair->direction_sign < 0 ? next_low++ : next_high++;
        ms_pair_estimate *pe = &estimates[j];
        for (axis = 0u; axis < 3u; axis++)
        {
            pe->r[axis] = axis < spatial_dimension ? pair->estimate.relative_position[axis] : 0.0;
            pe->v[axis] = axis < spatial_dimension ? pair->estimate.relative_velocity[axis] : 0.0;
        }
        pe->has_cov = 0;
        desired[j] = pair->desired_distance;
        /* the ABI carries the canonical target h*_b - h*_a */
        altitude[j] = (ms_real)pair->direction_sign * pair->desired_relative_altitude;
        weights[j] = pair->weight;
    }

    in.n = (int)active_count + 1;
    in.point_index = me;
    in.spatial_dimension = spatial_dimension;
    in.dt = control_dt;
    in.speed_coef = speed_coef;
    in.position_gain = 1.0;
    in.velocity_gain = 1.0;
    in.integral_gain = 0.0;
    in.relative_altitude_weight = relative_altitude_weight;
    in.control_interval_s = control_dt;
    in.integral_error_band_m = 1.0;
    in.integral_limit = 1.0;
    in.formation_max_acceleration = 0.0;
    in.formation_error_saturation_m = 0.0;
    in.min_estimated_distance = -1.0;
    in.desired_distances = desired;
    in.desired_relative_altitudes = altitude;
    in.communication_enabled = NULL;
    in.pair_weights = weights;
    in.pairs = estimates;
    in.avoidance = NULL;
    in.raw_ranges = NULL;
    in.close_counts = NULL;
    in.stale = NULL;
    in.integral_state = NULL;
    in.current_velocity = velocity;

    switch (ms_guidance_compute(&in, out))
    {
    case MS_OK:
        break;
    case MS_ERR_PAIR_DATA:
        return RELATIVE_PAIR_GUIDANCE_STATUS_UNUSABLE_DIRECTION;
    default:
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    }
    for (axis = 0u; axis < RELATIVE_PAIR_GUIDANCE_MOTION_DIM; axis++)
        desired_acceleration[axis] = (float)out[axis];
    if (!rpg_motion_finite(desired_acceleration))
    {
        rpg_zero(desired_acceleration);
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_PAIR_DATA;
    }
    return RELATIVE_PAIR_GUIDANCE_STATUS_OK;
}

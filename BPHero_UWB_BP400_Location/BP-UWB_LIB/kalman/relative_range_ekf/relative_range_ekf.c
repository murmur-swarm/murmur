#include "relative_range_ekf.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static uint8_t rr_dimension_valid(uint8_t dimension)
{
    return (uint8_t)(dimension == RELATIVE_RANGE_EKF_DIMENSION_2D
                  || dimension == RELATIVE_RANGE_EKF_DIMENSION_3D);
}

static uint8_t rr_state_dim(const RelativeRangeEKF_t *filter)
{
    return (uint8_t)(2u * filter->cfg.spatial_dimension);
}

static float rr_range(const RelativeRangeEKF_t *filter)
{
    float squared = 0.0f;
    uint8_t axis;
    for (axis = 0u; axis < filter->cfg.spatial_dimension; axis++)
        squared += filter->x[axis] * filter->x[axis];
    return sqrtf(squared);
}

static void rr_matrix_multiply(const float *a, const float *b, float *out, uint8_t n)
{
    uint8_t row;
    uint8_t column;
    uint8_t inner;
    for (row = 0u; row < n; row++)
        for (column = 0u; column < n; column++)
        {
            float value = 0.0f;
            for (inner = 0u; inner < n; inner++)
                value += a[row * n + inner] * b[inner * n + column];
            out[row * n + column] = value;
        }
}

static void rr_matrix_transpose(const float *matrix, float *out, uint8_t n)
{
    uint8_t row;
    uint8_t column;
    for (row = 0u; row < n; row++)
        for (column = 0u; column < n; column++)
            out[column * n + row] = matrix[row * n + column];
}

static RelativeRangeEKFStatus_t rr_propagate_to(RelativeRangeEKF_t *filter,
                                                 float timestamp)
{
    float F[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float Q[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float Ft[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float FP[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float propagated[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float next_state[RELATIVE_RANGE_EKF_MAX_STATE_DIM] = {0.0f};
    float dt;
    float dt2;
    float dt3;
    float q;
    uint8_t dimension;
    uint8_t n;
    uint8_t axis;
    uint8_t row;
    uint8_t column;

    if (filter == NULL || !rr_dimension_valid(filter->cfg.spatial_dimension))
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    if (!isfinite(timestamp))
        return RELATIVE_RANGE_EKF_STATUS_INVALID_TIMESTAMP;
    if (timestamp < filter->filter_time)
        return RELATIVE_RANGE_EKF_STATUS_PREDICT_TIMESTAMP_DECREASING;
    dt = timestamp - filter->filter_time;
    if (dt == 0.0f)
        return RELATIVE_RANGE_EKF_STATUS_OK;

    dimension = filter->cfg.spatial_dimension;
    n = rr_state_dim(filter);
    dt2 = dt * dt;
    dt3 = dt2 * dt;
    q = filter->cfg.process_accel_std * filter->cfg.process_accel_std;
    for (row = 0u; row < n; row++)
        F[row * n + row] = 1.0f;
    for (axis = 0u; axis < dimension; axis++)
        F[axis * n + dimension + axis] = dt;
    for (axis = 0u; axis < dimension; axis++)
    {
        uint8_t position = axis;
        uint8_t velocity = (uint8_t)(dimension + axis);
        Q[position * n + position] = q * dt3 / 3.0f;
        Q[position * n + velocity] = q * dt2 / 2.0f;
        Q[velocity * n + position] = q * dt2 / 2.0f;
        Q[velocity * n + velocity] = q * dt;
    }
    for (row = 0u; row < n; row++)
    {
        float value = 0.0f;
        for (column = 0u; column < n; column++)
            value += F[row * n + column] * filter->x[column];
        next_state[row] = value;
    }
    for (axis = 0u; axis < dimension; axis++)
    {
        next_state[axis] += 0.5f * dt2 * filter->active_relative_acceleration[axis];
        next_state[dimension + axis] += dt * filter->active_relative_acceleration[axis];
    }
    rr_matrix_transpose(F, Ft, n);
    rr_matrix_multiply(F, filter->P, FP, n);
    rr_matrix_multiply(FP, Ft, propagated, n);
    for (row = 0u; row < n; row++)
    {
        filter->x[row] = next_state[row];
        for (column = 0u; column < n; column++)
            filter->P[row * n + column] = propagated[row * n + column]
                                             + Q[row * n + column];
    }
    filter->filter_time = timestamp;
    filter->ready = 1u;
    return RELATIVE_RANGE_EKF_STATUS_OK;
}

static RelativeRangeEKFStatus_t rr_scalar_update(RelativeRangeEKF_t *filter,
                                                  float measured,
                                                  float expected,
                                                  const float *H,
                                                  float measurement_variance)
{
    float PHt[RELATIVE_RANGE_EKF_MAX_STATE_DIM] = {0.0f};
    float K[RELATIVE_RANGE_EKF_MAX_STATE_DIM] = {0.0f};
    float A[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float At[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float AP[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float posterior[RELATIVE_RANGE_EKF_MAX_COV_DIM] = {0.0f};
    float innovation;
    float S = measurement_variance;
    uint8_t n = rr_state_dim(filter);
    uint8_t row;
    uint8_t column;
    for (row = 0u; row < n; row++)
    {
        for (column = 0u; column < n; column++)
            PHt[row] += filter->P[row * n + column] * H[column];
        S += H[row] * PHt[row];
    }
    if (!isfinite(S) || S <= 0.0f)
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    innovation = measured - expected;
    for (row = 0u; row < n; row++)
    {
        K[row] = PHt[row] / S;
        filter->x[row] += K[row] * innovation;
    }
    for (row = 0u; row < n; row++)
        for (column = 0u; column < n; column++)
            A[row * n + column] = (row == column ? 1.0f : 0.0f)
                                      - K[row] * H[column];
    rr_matrix_transpose(A, At, n);
    rr_matrix_multiply(A, filter->P, AP, n);
    rr_matrix_multiply(AP, At, posterior, n);
    for (row = 0u; row < n; row++)
        for (column = 0u; column < n; column++)
            filter->P[row * n + column] = posterior[row * n + column]
                + K[row] * measurement_variance * K[column];
    filter->ready = 1u;
    return RELATIVE_RANGE_EKF_STATUS_OK;
}

void RelativeRangeEKF_ConfigDefault(RelativeRangeEKFConfig_t *cfg)
{
    if (cfg == NULL)
        return;
    cfg->process_accel_std = 0.35f;
    cfg->measurement_range_std = 0.10f;
    cfg->measurement_relative_altitude_std = 0.16f;
    cfg->initial_position_std = 1.0f;
    cfg->initial_velocity_std = 0.5f;
    cfg->min_range_for_update = 1.0e-6f;
    cfg->spatial_dimension = RELATIVE_RANGE_EKF_DIMENSION_2D;
}

RelativeRangeEKFStatus_t RelativeRangeEKF_Init(
    RelativeRangeEKF_t *filter,
    const float initial_relative_position[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM],
    const float *initial_relative_velocity,
    const RelativeRangeEKFConfig_t *cfg)
{
    RelativeRangeEKFConfig_t defaults;
    uint8_t dimension;
    uint8_t n;
    uint8_t axis;
    if (filter == NULL)
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    memset(filter, 0, sizeof(*filter));
    if (initial_relative_position == NULL)
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    if (cfg == NULL)
    {
        RelativeRangeEKF_ConfigDefault(&defaults);
        cfg = &defaults;
    }
    if (!rr_dimension_valid(cfg->spatial_dimension))
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    filter->cfg = *cfg;
    dimension = cfg->spatial_dimension;
    n = (uint8_t)(2u * dimension);
    for (axis = 0u; axis < dimension; axis++)
    {
        filter->x[axis] = initial_relative_position[axis];
        filter->x[dimension + axis] = initial_relative_velocity == NULL
                                           ? 0.0f
                                           : initial_relative_velocity[axis];
        filter->P[axis * n + axis] = cfg->initial_position_std * cfg->initial_position_std;
        filter->P[(dimension + axis) * n + dimension + axis] =
            cfg->initial_velocity_std * cfg->initial_velocity_std;
    }
    return RELATIVE_RANGE_EKF_STATUS_OK;
}

RelativeRangeEKFStatus_t RelativeRangeEKF_PredictTo(RelativeRangeEKF_t *filter,
                                                     float timestamp)
{
    RelativeRangeEKFStatus_t status = rr_propagate_to(filter, timestamp);
    if (status == RELATIVE_RANGE_EKF_STATUS_OK)
    {
        filter->last_predict = timestamp;
        filter->has_last_predict = 1u;
    }
    return status;
}

RelativeRangeEKFStatus_t RelativeRangeEKF_Predict(
    RelativeRangeEKF_t *filter,
    float timestamp,
    const float control_relative_acceleration[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM])
{
    RelativeRangeEKFStatus_t status = RelativeRangeEKF_PredictTo(filter, timestamp);
    uint8_t axis;
    if (status != RELATIVE_RANGE_EKF_STATUS_OK)
        return status;
    if (control_relative_acceleration != NULL)
        for (axis = 0u; axis < filter->cfg.spatial_dimension; axis++)
            filter->active_relative_acceleration[axis] = control_relative_acceleration[axis];
    filter->ready = 1u;
    return RELATIVE_RANGE_EKF_STATUS_OK;
}

RelativeRangeEKFStatus_t RelativeRangeEKF_Update(RelativeRangeEKF_t *filter,
                                                  float measured_distance,
                                                  uint8_t has_timestamp,
                                                  float timestamp)
{
    float H[RELATIVE_RANGE_EKF_MAX_STATE_DIM] = {0.0f};
    float expected;
    float variance;
    RelativeRangeEKFStatus_t status;
    uint8_t axis;
    if (filter == NULL || !rr_dimension_valid(filter->cfg.spatial_dimension))
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    if (has_timestamp)
    {
        if (!isfinite(timestamp))
            return RELATIVE_RANGE_EKF_STATUS_INVALID_TIMESTAMP;
        if (timestamp < filter->filter_time)
            return RELATIVE_RANGE_EKF_STATUS_UPDATE_TIMESTAMP_DECREASING;
        status = RelativeRangeEKF_PredictTo(filter, timestamp);
        if (status != RELATIVE_RANGE_EKF_STATUS_OK)
            return status;
    }
    filter->ready = 1u;
    if (!isfinite(measured_distance))
        return RELATIVE_RANGE_EKF_STATUS_SKIPPED_NONFINITE_MEASUREMENT;
    expected = rr_range(filter);
    if (expected <= filter->cfg.min_range_for_update)
        return RELATIVE_RANGE_EKF_STATUS_SKIPPED_SINGULAR_RANGE;
    for (axis = 0u; axis < filter->cfg.spatial_dimension; axis++)
        H[axis] = filter->x[axis] / expected;
    variance = filter->cfg.measurement_range_std * filter->cfg.measurement_range_std;
    status = rr_scalar_update(filter, measured_distance, expected, H, variance);
    if (status == RELATIVE_RANGE_EKF_STATUS_OK && has_timestamp)
    {
        filter->last_update = timestamp;
        filter->has_last_update = 1u;
    }
    return status;
}

RelativeRangeEKFStatus_t RelativeRangeEKF_UpdateRelativeAltitude(
    RelativeRangeEKF_t *filter,
    float measured_relative_altitude,
    uint8_t has_timestamp,
    float timestamp)
{
    float H[RELATIVE_RANGE_EKF_MAX_STATE_DIM] = {0.0f};
    float variance;
    RelativeRangeEKFStatus_t status;
    if (filter == NULL || filter->cfg.spatial_dimension != RELATIVE_RANGE_EKF_DIMENSION_3D)
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    if (has_timestamp)
    {
        if (!isfinite(timestamp))
            return RELATIVE_RANGE_EKF_STATUS_INVALID_TIMESTAMP;
        if (timestamp < filter->filter_time)
            return RELATIVE_RANGE_EKF_STATUS_UPDATE_TIMESTAMP_DECREASING;
        status = RelativeRangeEKF_PredictTo(filter, timestamp);
        if (status != RELATIVE_RANGE_EKF_STATUS_OK)
            return status;
    }
    if (!isfinite(measured_relative_altitude))
        return RELATIVE_RANGE_EKF_STATUS_SKIPPED_NONFINITE_MEASUREMENT;
    H[2] = 1.0f;
    variance = filter->cfg.measurement_relative_altitude_std
               * filter->cfg.measurement_relative_altitude_std;
    status = rr_scalar_update(filter, measured_relative_altitude, filter->x[2], H, variance);
    if (status == RELATIVE_RANGE_EKF_STATUS_OK && has_timestamp)
    {
        filter->last_update = timestamp;
        filter->has_last_update = 1u;
    }
    return status;
}

RelativeRangeEKFStatus_t RelativeRangeEKF_Step(
    RelativeRangeEKF_t *filter,
    float timestamp,
    const float control_relative_acceleration[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM],
    float measured_distance)
{
    RelativeRangeEKFStatus_t status = RelativeRangeEKF_Predict(
        filter, timestamp, control_relative_acceleration);
    if (status != RELATIVE_RANGE_EKF_STATUS_OK)
        return status;
    return RelativeRangeEKF_Update(filter, measured_distance, 1u, timestamp);
}

RelativeRangeEKFStatus_t RelativeRangeEKF_GetEstimate(
    const RelativeRangeEKF_t *filter,
    RelativeRangeEKFEstimate_t *estimate)
{
    uint8_t axis;
    if (estimate == NULL)
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    memset(estimate, 0, sizeof(*estimate));
    if (filter == NULL || !rr_dimension_valid(filter->cfg.spatial_dimension))
        return RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT;
    estimate->spatial_dimension = filter->cfg.spatial_dimension;
    for (axis = 0u; axis < filter->cfg.spatial_dimension; axis++)
    {
        estimate->relative_position[axis] = filter->x[axis];
        estimate->relative_velocity[axis] = filter->x[filter->cfg.spatial_dimension + axis];
    }
    estimate->estimated_distance = rr_range(filter);
    return RELATIVE_RANGE_EKF_STATUS_OK;
}

/**
 * @file    relative_range_ekf.h
 * @brief   Public API for the dimension-aware relative-range EKF.
 * @details Additive EKF module used by the embedded relative-pair guidance
 *          flow. Tracks one canonical pair `(i, j)` in two or three axes.
 */
#ifndef _RELATIVE_RANGE_EKF_H
#define _RELATIVE_RANGE_EKF_H

#include <stdint.h>

#define RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM  3u
#define RELATIVE_RANGE_EKF_MAX_STATE_DIM    6u
#define RELATIVE_RANGE_EKF_MAX_COV_DIM      36u
#define RELATIVE_RANGE_EKF_DIMENSION_2D     2u
#define RELATIVE_RANGE_EKF_DIMENSION_3D     3u

/**
 * @brief  Result codes returned by EKF predict/update helpers.
 * @details Distinguishes successful steps from skipped updates, invalid
 *          arguments, and monotonic timestamp failures so higher layers can
 *          preserve Python-equivalent control flow in embedded C.
 */
typedef enum
{
    RELATIVE_RANGE_EKF_STATUS_OK = 0,
    RELATIVE_RANGE_EKF_STATUS_SKIPPED_NONFINITE_MEASUREMENT = 1,
    RELATIVE_RANGE_EKF_STATUS_SKIPPED_SINGULAR_RANGE = 2,
    RELATIVE_RANGE_EKF_STATUS_INVALID_TIMESTAMP = 3,
    RELATIVE_RANGE_EKF_STATUS_PREDICT_TIMESTAMP_DECREASING = 4,
    RELATIVE_RANGE_EKF_STATUS_UPDATE_TIMESTAMP_DECREASING = 5,
    RELATIVE_RANGE_EKF_STATUS_INVALID_ARGUMENT = 6
} RelativeRangeEKFStatus_t;

/**
 * @brief  Tuning parameters for one relative-range EKF instance.
 * @details Mirrors the Python-side RelativeRangeEKFConfig values in `float`
 *          form for embedded use.
 */
typedef struct
{
    float process_accel_std;
    float measurement_range_std;
    float measurement_relative_altitude_std;
    float initial_position_std;
    float initial_velocity_std;
    float min_range_for_update;
    uint8_t spatial_dimension;
} RelativeRangeEKFConfig_t;

/**
 * @brief  Snapshot of the current EKF estimate for one canonical pair.
 * @details The relative position and velocity are always expressed as
 *          `p_j - p_i` and `v_j - v_i` for the pair `(i, j)`.
 */
typedef struct
{
    float relative_position[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM];
    float relative_velocity[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM];
    float estimated_distance;
    uint8_t spatial_dimension;
} RelativeRangeEKFEstimate_t;

/**
 * @brief  Runtime state of one embedded relative-range EKF.
 * @details Owns the state vector, covariance, timestamp bookkeeping and a
 *          private copy of the EKF tuning config.
 */
typedef struct
{
    float x[RELATIVE_RANGE_EKF_MAX_STATE_DIM];
    float P[RELATIVE_RANGE_EKF_MAX_COV_DIM];
    float active_relative_acceleration[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM];
    float filter_time;
    uint8_t ready;
    uint8_t has_last_predict;
    uint8_t has_last_update;
    float last_predict;
    float last_update;
    RelativeRangeEKFConfig_t cfg;
} RelativeRangeEKF_t;

/**
 * @brief  Fill a config struct with the module defaults.
 * @param  cfg  Destination config structure.
 */
extern void RelativeRangeEKF_ConfigDefault(RelativeRangeEKFConfig_t *cfg);

/**
 * @brief  Initialise one relative-range EKF from a precomputed pair state.
 * @param  filter  EKF instance to initialise.
 * @param  initial_relative_position  Initial relative position.
 * @param  initial_relative_velocity  Optional initial relative velocity.
 *                                       Pass NULL to start with zero velocity.
 * @param  cfg  Optional tuning config.  Pass NULL to use defaults.
 */
extern RelativeRangeEKFStatus_t RelativeRangeEKF_Init(
    RelativeRangeEKF_t *filter,
    const float initial_relative_position[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM],
    const float *initial_relative_velocity,
    const RelativeRangeEKFConfig_t *cfg);

/**
 * @brief  Propagate the EKF to an absolute timestamp using held acceleration.
 * @param  filter  EKF instance to advance.
 * @param  timestamp  Absolute target time in seconds.
 * @return EKF status code.
 */
extern RelativeRangeEKFStatus_t RelativeRangeEKF_PredictTo(
    RelativeRangeEKF_t *filter,
    float timestamp);

/**
 * @brief  Run the EKF predict step for one pair.
 * @param  filter  EKF instance to advance.
 * @param  timestamp  Absolute time of the predict step in seconds.
 * @param  control_relative_acceleration  Relative acceleration input.
 * @return EKF status code.
 */
extern RelativeRangeEKFStatus_t RelativeRangeEKF_Predict(
    RelativeRangeEKF_t *filter,
    float timestamp,
    const float control_relative_acceleration[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM]);

/**
 * @brief  Run the EKF update step from one scalar range measurement.
 * @param  filter  EKF instance to update.
 * @param  measured_distance  Measured pairwise distance.
 * @param  has_timestamp  1 if @p timestamp is valid, 0 to skip timestamp checks.
 * @param  timestamp  Absolute measurement time in seconds when present.
 * @return EKF status code.
 */
extern RelativeRangeEKFStatus_t RelativeRangeEKF_Update(
    RelativeRangeEKF_t *filter,
    float measured_distance,
    uint8_t has_timestamp,
    float timestamp);

/**
 * @brief Run the EKF update step from one relative-altitude measurement.
 * @details Only valid for a three-dimensional filter. A successful timestamped
 *          update records @p last_update just like a range update.
 */
extern RelativeRangeEKFStatus_t RelativeRangeEKF_UpdateRelativeAltitude(
    RelativeRangeEKF_t *filter,
    float measured_relative_altitude,
    uint8_t has_timestamp,
    float timestamp);

/**
 * @brief  Convenience helper that runs predict followed by update.
 * @param  filter  EKF instance to advance.
 * @param  timestamp  Shared absolute timestamp for both operations.
 * @param  control_relative_acceleration  Relative acceleration input.
 * @param  measured_distance  Scalar range measurement.
 * @return EKF status code from the predict/update sequence.
 */
extern RelativeRangeEKFStatus_t RelativeRangeEKF_Step(
    RelativeRangeEKF_t *filter,
    float timestamp,
    const float control_relative_acceleration[RELATIVE_RANGE_EKF_MAX_SPATIAL_DIM],
    float measured_distance);

/**
 * @brief  Export the current EKF estimate into a plain snapshot struct.
 * @param  filter  Source EKF instance.
 * @param  estimate  Destination estimate snapshot.
 */
extern RelativeRangeEKFStatus_t RelativeRangeEKF_GetEstimate(
    const RelativeRangeEKF_t *filter,
    RelativeRangeEKFEstimate_t *estimate);

#endif

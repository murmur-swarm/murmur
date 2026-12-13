#include <stddef.h>
#include <stdint.h>

#include "relative_pair_guidance.h"
#include "relative_pair_guidance_runtime.h"
#include "relative_range_ekf.h"

#if defined(_WIN32)
#define MURMUR_NATIVE_EXPORT __declspec(dllexport)
#else
#define MURMUR_NATIVE_EXPORT __attribute__((visibility("default")))
#endif

#define MURMUR_RELATIVE_RANGE_EKF_ABI_VERSION 4u
#define MURMUR_RELATIVE_PAIR_GUIDANCE_ABI_VERSION 4u

MURMUR_NATIVE_EXPORT uint32_t MurmurRelativeRangeEKF_ABIVersion(void)
{
    return MURMUR_RELATIVE_RANGE_EKF_ABI_VERSION;
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativeRangeEKF_SizeOfConfig(void)
{
    return sizeof(RelativeRangeEKFConfig_t);
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativeRangeEKF_SizeOfEstimate(void)
{
    return sizeof(RelativeRangeEKFEstimate_t);
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativeRangeEKF_SizeOfFilter(void)
{
    return sizeof(RelativeRangeEKF_t);
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativeRangeEKF_ConfigFieldOffset(uint32_t field_index)
{
    switch (field_index)
    {
        case 0u: return offsetof(RelativeRangeEKFConfig_t, process_accel_std);
        case 1u: return offsetof(RelativeRangeEKFConfig_t, measurement_range_std);
        case 2u: return offsetof(RelativeRangeEKFConfig_t, measurement_relative_altitude_std);
        case 3u: return offsetof(RelativeRangeEKFConfig_t, initial_position_std);
        case 4u: return offsetof(RelativeRangeEKFConfig_t, initial_velocity_std);
        case 5u: return offsetof(RelativeRangeEKFConfig_t, min_range_for_update);
        case 6u: return offsetof(RelativeRangeEKFConfig_t, spatial_dimension);
        default: return SIZE_MAX;
    }
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativeRangeEKF_EstimateFieldOffset(uint32_t field_index)
{
    switch (field_index)
    {
        case 0u: return offsetof(RelativeRangeEKFEstimate_t, relative_position);
        case 1u: return offsetof(RelativeRangeEKFEstimate_t, relative_velocity);
        case 2u: return offsetof(RelativeRangeEKFEstimate_t, estimated_distance);
        case 3u: return offsetof(RelativeRangeEKFEstimate_t, spatial_dimension);
        default: return SIZE_MAX;
    }
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativeRangeEKF_FilterFieldOffset(uint32_t field_index)
{
    switch (field_index)
    {
        case 0u: return offsetof(RelativeRangeEKF_t, x);
        case 1u: return offsetof(RelativeRangeEKF_t, P);
        case 2u: return offsetof(RelativeRangeEKF_t, active_relative_acceleration);
        case 3u: return offsetof(RelativeRangeEKF_t, filter_time);
        case 4u: return offsetof(RelativeRangeEKF_t, ready);
        case 5u: return offsetof(RelativeRangeEKF_t, has_last_predict);
        case 6u: return offsetof(RelativeRangeEKF_t, has_last_update);
        case 7u: return offsetof(RelativeRangeEKF_t, last_predict);
        case 8u: return offsetof(RelativeRangeEKF_t, last_update);
        case 9u: return offsetof(RelativeRangeEKF_t, cfg);
        default: return SIZE_MAX;
    }
}

MURMUR_NATIVE_EXPORT uint32_t MurmurRelativePairGuidance_ABIVersion(void)
{
    return MURMUR_RELATIVE_PAIR_GUIDANCE_ABI_VERSION;
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativePairGuidance_SizeOfPairInput(void)
{
    return sizeof(RelativePairGuidancePairInput_t);
}

MURMUR_NATIVE_EXPORT size_t MurmurRelativePairGuidance_SizeOfRuntime(void)
{
    return sizeof(RelativePairGuidanceRuntime_t);
}

MURMUR_NATIVE_EXPORT RelativePairGuidanceStatus_t
MurmurRelativePairGuidanceRuntime_PublishFilterEstimate(
    RelativePairGuidanceRuntime_t *runtime,
    uint16_t peer_index,
    const RelativeRangeEKF_t *filter,
    uint8_t measurement_flags)
{
    RelativeRangeEKFEstimate_t estimate;

    if (filter == NULL)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;

    if (RelativeRangeEKF_GetEstimate(filter, &estimate)
        != RELATIVE_RANGE_EKF_STATUS_OK)
        return RELATIVE_PAIR_GUIDANCE_STATUS_INVALID_ARGUMENT;
    return RelativePairGuidanceRuntime_PublishEstimate(
        runtime,
        peer_index,
        &estimate,
        measurement_flags);
}
